/* SPDX-License-Identifier: MIT */

#include <errno.h>
#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>

#include <zmk/ble.h>
#include <zmk/ptp_usb_probe.h>
#if IS_ENABLED(CONFIG_ZMK_PTP_BLE)
#include <zmk/ptp_ble.h>
#endif
#include <zmk/split/bluetooth/ptp.h>
#include <zmk/split/bluetooth/ptp_central.h>

#include "ptp_stream.h"

LOG_MODULE_REGISTER(ptp_central, LOG_LEVEL_INF);

#define INPUT_PTP_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(zmk_input_ptp)
#define PTP_PROFILE_ID ((uint8_t)DT_PROP(INPUT_PTP_NODE, profile_id))
#define PTP_X_MAX DT_PROP(INPUT_PTP_NODE, x_max)
#define PTP_Y_MAX DT_PROP(INPUT_PTP_NODE, y_max)

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(zmk_input_ptp) == 1);
BUILD_ASSERT(PTP_PROFILE_ID >= 0 && PTP_PROFILE_ID <= 255);
BUILD_ASSERT(PTP_X_MAX > 0 && PTP_X_MAX <= UINT16_MAX);
BUILD_ASSERT(PTP_Y_MAX > 0 && PTP_Y_MAX <= UINT16_MAX);
BUILD_ASSERT(PTP_FRAME_BYTES == ZMK_SPLIT_BT_PTP_FRAME_LEN);

#define PTP_STATUS_PERIOD_MS 5000

enum ptp_session_state {
    PTP_SESSION_IDLE = 0,
    PTP_SESSION_DISCOVERING,
    PTP_SESSION_MTU,
    PTP_SESSION_SUBSCRIBING,
    PTP_SESSION_SUBSCRIBED,
    PTP_SESSION_ACTIVE,
};

struct ptp_session {
    struct bt_conn *conn;
    enum ptp_session_state state;
    uint16_t snapshot_handle;
    uint16_t command_handle;
    struct ptp_stream stream;
    uint16_t mtu;
    bool writing;
    uint32_t retry_ms;
    uint8_t setup_retries;
    uint8_t prev_frame_state, prev_mask;
    uint32_t duplicates, overflows;
    uint32_t rx_frames;
    uint32_t rx_bad_len;
    uint32_t rx_decode_err;
    uint32_t rx_stale_token;
    uint32_t seq_gaps;
    uint32_t stale_events;
    uint32_t start_errs;
    struct bt_gatt_exchange_params exchange_params;
    struct bt_gatt_discover_params ccc_disc;
    struct bt_gatt_subscribe_params sub;
    struct bt_gatt_write_params write_params;
    uint8_t cmd[ZMK_SPLIT_BT_PTP_COMMAND_LEN];
};

/* One physical PTP source per sink. Discovery and disconnect run in the
 * Bluetooth callbacks. Protect the stream against the timer and restart work.
 * Never call the Bluetooth stack while holding stream_lock. */
static struct ptp_session session;
static struct k_spinlock stream_lock;
static struct k_timer ptp_status_timer;
static void start_work_fn(struct k_work *work);
static void deadline_fn(struct k_timer *timer);
static K_WORK_DELAYABLE_DEFINE(start_work, start_work_fn);
static void setup_retry_fn(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(setup_work, setup_retry_fn);
static K_TIMER_DEFINE(deadline, deadline_fn, NULL);

static void cancel_output(void) {
#if IS_ENABLED(CONFIG_ZMK_PTP_USB_PROBE)
    zmk_ptp_usb_probe_split_end();
#endif
#if IS_ENABLED(CONFIG_ZMK_PTP_BLE)
    zmk_ptp_ble_cancel();
#endif
}

static void restart_locked(struct ptp_session *s) {
    s->stream = (struct ptp_stream){0};
    k_timer_stop(&deadline);
    cancel_output();
    if (s->state >= PTP_SESSION_SUBSCRIBED) {
        k_work_reschedule(&start_work, K_NO_WAIT);
    }
}

void zmk_split_bt_ptp_central_resync(void) {
    k_spinlock_key_t key = k_spin_lock(&stream_lock);
    if (session.state >= PTP_SESSION_SUBSCRIBED) {
        restart_locked(&session);
    }
    k_spin_unlock(&stream_lock, key);
}

static void deadline_fn(struct k_timer *timer) {
    k_spinlock_key_t key = k_spin_lock(&stream_lock);
    uint32_t now = k_uptime_get_32();
    if (ptp_stream_expired(&session.stream, now)) {
        LOG_WRN("[PTP] live timeout after %u ms", now - session.stream.last_rx);
        session.stale_events++;
        restart_locked(&session);
    } else if (session.stream.live) {
        k_timer_start(&deadline, K_MSEC(PTP_LIVE_TIMEOUT_MS - (now - session.stream.last_rx)),
                      K_NO_WAIT);
    }
    k_spin_unlock(&stream_lock, key);
}

static void session_reset(struct bt_conn *conn) {
    k_spinlock_key_t key = k_spin_lock(&stream_lock);
    if (session.conn == conn) {
        LOG_INF("[PTP] session end rx %u gaps %u stale %u errs %u", session.rx_frames,
                session.seq_gaps, session.stale_events, session.start_errs);
        k_work_cancel_delayable(&start_work);
        k_work_cancel_delayable(&setup_work);
        k_timer_stop(&deadline);
        cancel_output();
        memset(&session, 0, sizeof(session));
    }
    k_spin_unlock(&stream_lock, key);
}

static void retry_setup(struct ptp_session *s) {
    if (s->conn && s->setup_retries < 5) {
        k_work_reschedule(&setup_work, K_MSEC(100U << s->setup_retries));
        s->setup_retries++;
    }
}

static uint8_t ptp_snapshot_notify_cb(struct bt_conn *conn, struct bt_gatt_subscribe_params *params,
                                      const void *data, uint16_t length) {
    if (!data) {
        if (session.conn == conn && session.state == PTP_SESSION_SUBSCRIBING) {
            /* Includes an asynchronous CCC discovery or write failure.
             * The disconnect callback cancels any retry for a dead link. */
            retry_setup(&session);
        } else {
            session_reset(conn);
        }
        return BT_GATT_ITER_STOP;
    }

    struct ptp_session *s = &session;
    k_spinlock_key_t key = k_spin_lock(&stream_lock);
    if (conn != s->conn || params != &s->sub || !s->stream.token) {
        goto done;
    }
    struct ptp_frame frame;
    if (length != PTP_FRAME_BYTES) {
        s->rx_bad_len++;
        restart_locked(s);
        goto done;
    }
    /* Ignore even malformed notifications from a retired session. */
    if (sys_get_le32((const uint8_t *)data + 4) != s->stream.token) {
        s->rx_stale_token++;
        goto done;
    }
    if (ptp_frame_decode(data, PTP_PROFILE_ID, &frame)) {
        s->rx_decode_err++;
        restart_locked(s);
        goto done;
    }

    uint32_t now = k_uptime_get_32();
    enum ptp_result result = ptp_stream_receive(&s->stream, &frame, now, PTP_X_MAX, PTP_Y_MAX);
    switch (result) {
    case PTP_LATE:
        s->duplicates++;
        goto done;
    case PTP_OLD_TOKEN:
        s->rx_stale_token++;
        goto done;
    case PTP_GAP:
        s->seq_gaps++;
        LOG_WRN("[PTP] sequence discontinuity %u -> %u", s->stream.seq, frame.seq);
        restart_locked(s);
        goto done;
    case PTP_EXPIRED:
        s->stale_events++;
        restart_locked(s);
        goto done;
    case PTP_INVALID:
        s->rx_decode_err++;
        restart_locked(s);
        goto done;
    default:
        break;
    }
    s->rx_frames++;
    if (frame.state != s->prev_frame_state || frame.active != s->prev_mask) {
        LOG_INF("[PTP] state %u -> %u active %u conf %u", s->prev_frame_state, frame.state,
                frame.active, frame.confidence);
        s->prev_frame_state = frame.state;
        s->prev_mask = frame.active;
    }
    if (s->stream.live) {
        k_timer_start(&deadline, K_MSEC(PTP_LIVE_TIMEOUT_MS), K_NO_WAIT);
    } else {
        k_timer_stop(&deadline);
    }
    if (result == PTP_WAIT_CLEAR) {
        cancel_output();
        /* Do not postpone this retry for each held-finger sample. */
        k_work_schedule(&start_work, K_MSEC(s->retry_ms));
        goto done;
    }
    if (frame.state == PTP_FRAME_STATE_CLEAR) {
        s->retry_ms = 250;
        k_work_cancel_delayable(&start_work);
    }
#if IS_ENABLED(CONFIG_ZMK_PTP_USB_PROBE)
    if (zmk_ptp_usb_probe_submit_frame(&frame)) {
        s->overflows++;
        restart_locked(s);
        goto done;
    }
#endif
#if IS_ENABLED(CONFIG_ZMK_PTP_BLE)
    if (zmk_ptp_ble_submit(&frame)) {
        s->overflows++;
        restart_locked(s);
    }
#endif
done:
    k_spin_unlock(&stream_lock, key);
    return BT_GATT_ITER_CONTINUE;
}

static void start_complete(struct bt_conn *conn, int err) {
    struct ptp_session *s = &session;
    k_spinlock_key_t key = k_spin_lock(&stream_lock);
    if (conn == s->conn && s->writing) {
        s->writing = false;
        if (err) {
            s->start_errs++;
            s->stream = (struct ptp_stream){0};
            k_timer_stop(&deadline);
            cancel_output();
            LOG_WRN("[PTP] START failed (%d)", err);
        } else {
            s->state = PTP_SESSION_ACTIVE;
        }
        if (!err && s->stream.token) {
            LOG_INF("[PTP] session active token %u profile %u surface %ux%u", s->stream.token,
                    PTP_PROFILE_ID, PTP_X_MAX, PTP_Y_MAX);
        }
        if (!s->stream.armed) {
            k_work_reschedule(&start_work, K_MSEC(s->retry_ms));
            s->retry_ms = MIN(2000U, s->retry_ms * 2);
        }
    }
    k_spin_unlock(&stream_lock, key);
}

static void ptp_start_done_cb(struct bt_conn *conn, uint8_t err,
                              struct bt_gatt_write_params *params) {
    start_complete(conn, err);
}

static void start_work_fn(struct k_work *work) {
    struct ptp_session *s = &session;
    uint32_t token = sys_rand32_get();
    k_spinlock_key_t key = k_spin_lock(&stream_lock);
    if (!s->conn || s->state < PTP_SESSION_SUBSCRIBED || s->writing || s->stream.armed) {
        k_spin_unlock(&stream_lock, key);
        return;
    }
    struct bt_conn *conn = bt_conn_ref(s->conn);
    s->writing = true;
    if (!token || token == sys_get_le32(&s->cmd[2])) {
        token = sys_get_le32(&s->cmd[2]) == UINT32_MAX ? 1 : sys_get_le32(&s->cmd[2]) + 1;
    }
    /* The notification with seq 0 may precede the ATT write response. */
    s->stream = (struct ptp_stream){.token = token};
    s->prev_frame_state = UINT8_MAX;
    s->cmd[0] = PTP_FRAME_VERSION;
    s->cmd[1] = PTP_PROFILE_ID;
    sys_put_le32(token, &s->cmd[2]);
    s->write_params = (struct bt_gatt_write_params){
        .func = ptp_start_done_cb, .handle = s->command_handle,
        .data = s->cmd, .length = sizeof(s->cmd),
    };
    k_spin_unlock(&stream_lock, key);
    int err = bt_gatt_write(conn, &s->write_params);
    if (err) {
        start_complete(conn, err);
    }
    bt_conn_unref(conn);
}

static void ptp_subscribe_done_cb(struct bt_conn *conn, uint8_t err,
                                  struct bt_gatt_subscribe_params *params) {
    struct ptp_session *s = CONTAINER_OF(params, struct ptp_session, sub);
    if (s->conn != conn) {
        return;
    }

    if (err) {
        LOG_WRN("[PTP] subscribe failed (att %u)", err);
        return;
    }

    s->setup_retries = 0;
    s->retry_ms = 250;
    s->state = PTP_SESSION_SUBSCRIBED;
    LOG_INF("[PTP] subscribed");
    k_work_reschedule(&start_work, K_NO_WAIT);
}

static void ptp_subscribe(struct ptp_session *s, struct bt_conn *conn) {
    if (s->conn != conn) {
        return;
    }
    s->sub.notify = ptp_snapshot_notify_cb;
    s->sub.subscribe = ptp_subscribe_done_cb;
    s->sub.value_handle = s->snapshot_handle;
    s->sub.end_handle = s->command_handle - 1;
    s->sub.disc_params = &s->ccc_disc;
    s->sub.value = BT_GATT_CCC_NOTIFY;
    /* The parameters are owned by this connection only. Rediscover and
     * rewrite the CCC on reconnect, including when bonded. */
    atomic_set_bit(s->sub.flags, BT_GATT_SUBSCRIBE_FLAG_VOLATILE);
#if IS_ENABLED(CONFIG_BT_SMP)
    s->sub.min_security = BT_SECURITY_L2;
#endif

    s->state = PTP_SESSION_SUBSCRIBING;

    int err = bt_gatt_subscribe(conn, &s->sub);
    if (err && err != -EALREADY) {
        LOG_WRN("[PTP] subscribe queue failed (%d)", err);
        if (err == -EAGAIN || err == -ENOMEM) {
            s->ccc_disc = (struct bt_gatt_discover_params){0};
            retry_setup(s);
        }
    }
}

static void ptp_mtu_done_cb(struct bt_conn *conn, uint8_t err,
                            struct bt_gatt_exchange_params *params) {
    struct ptp_session *s = CONTAINER_OF(params, struct ptp_session, exchange_params);
    if (s->conn != conn) {
        return;
    }

    if (err) {
        LOG_WRN("[PTP] MTU exchange failed (att %u)", err);
        return;
    }

    s->mtu = bt_gatt_get_mtu(conn);
    LOG_INF("[PTP] MTU %u", s->mtu);

    if (s->mtu < PTP_FRAME_BYTES + 3) {
        LOG_WRN("[PTP] MTU too small for %u-byte frames", PTP_FRAME_BYTES);
        return;
    }

    ptp_subscribe(s, conn);
}

static void ptp_session_kick(struct ptp_session *s, struct bt_conn *conn) {
    if (s->conn != conn || s->state != PTP_SESSION_DISCOVERING) {
        return;
    }
    if (s->snapshot_handle == 0 || s->command_handle == 0) {
        return;
    }

    s->exchange_params.func = ptp_mtu_done_cb;
    int err = bt_gatt_exchange_mtu(conn, &s->exchange_params);
    if (err == -EALREADY) {
        s->mtu = bt_gatt_get_mtu(conn);
        LOG_INF("[PTP] MTU %u (already exchanged)", s->mtu);
        if (s->mtu >= PTP_FRAME_BYTES + 3) {
            ptp_subscribe(s, conn);
        }
    } else if (err) {
        s->start_errs++;
        LOG_WRN("[PTP] MTU exchange queue failed (%d)", err);
        if (err == -EBUSY || err == -EAGAIN || err == -ENOMEM) {
            retry_setup(s);
        }
    } else {
        s->state = PTP_SESSION_MTU;
    }
}

static void setup_retry_fn(struct k_work *work) {
    k_spinlock_key_t key = k_spin_lock(&stream_lock);
    struct bt_conn *conn = session.conn ? bt_conn_ref(session.conn) : NULL;
    k_spin_unlock(&stream_lock, key);
    if (conn) {
        if (session.conn == conn && session.state == PTP_SESSION_SUBSCRIBING) {
            ptp_subscribe(&session, conn);
        } else if (session.conn == conn) {
            ptp_session_kick(&session, conn);
        }
        bt_conn_unref(conn);
    }
}

static void handle_found(struct bt_conn *conn, uint16_t handle, bool snapshot) {
    if (session.conn && session.conn != conn) {
        return;
    }
    if (!session.conn) {
        session.conn = conn;
        session.state = PTP_SESSION_DISCOVERING;
    }
    if (snapshot) {
        session.snapshot_handle = handle;
    } else {
        session.command_handle = handle;
    }
    ptp_session_kick(&session, conn);
}

void zmk_split_bt_ptp_central_snapshot_found(struct bt_conn *conn, uint16_t value_handle) {
    handle_found(conn, value_handle, true);
}

void zmk_split_bt_ptp_central_command_found(struct bt_conn *conn, uint16_t value_handle) {
    handle_found(conn, value_handle, false);
}

void zmk_split_bt_ptp_central_disconnected(struct bt_conn *conn) {
    session_reset(conn);
}

static void ptp_status_timer_fn(struct k_timer *timer) {
    struct ptp_session *s = &session;
    k_spinlock_key_t key = k_spin_lock(&stream_lock);
    if (s->conn) {
        uint32_t age = s->stream.started ? k_uptime_get_32() - s->stream.last_rx : 0;
        LOG_INF("[PTP] sess state %d tok %u rx %u badlen %u decerr %u staletok %u gaps %u "
                "stale %u errs %u mtu %u age %u late %u overflow %u armed %u",
                s->state, s->stream.token, s->rx_frames, s->rx_bad_len, s->rx_decode_err,
                s->rx_stale_token, s->seq_gaps, s->stale_events, s->start_errs, s->mtu,
                age, s->duplicates, s->overflows, s->stream.armed);
    }
    k_spin_unlock(&stream_lock, key);
}

static int ptp_central_init(void) {
    k_timer_init(&ptp_status_timer, ptp_status_timer_fn, NULL);
    k_timer_start(&ptp_status_timer, K_MSEC(PTP_STATUS_PERIOD_MS), K_MSEC(PTP_STATUS_PERIOD_MS));

    return 0;
}

SYS_INIT(ptp_central_init, APPLICATION, CONFIG_ZMK_BLE_INIT_PRIORITY);