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
#include <zmk/split/bluetooth/ptp.h>
#include <zmk/split/bluetooth/ptp_central.h>

#include "ptp_frame.h"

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

#define PTP_STALE_AFTER_MS 100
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
    uint32_t token;
    uint16_t mtu;
    bool first_frame;
    bool stale_reported;
    uint16_t last_seq;
    uint32_t last_rx_ms;
    uint32_t last_capture;
    uint8_t prev_frame_state;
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

static struct ptp_session sessions[ZMK_SPLIT_BLE_PERIPHERAL_COUNT];
static struct k_timer ptp_status_timer;

static struct ptp_session *session_for_conn(struct bt_conn *conn) {
    for (size_t i = 0; i < ARRAY_SIZE(sessions); i++) {
        if (sessions[i].conn == conn) {
            return &sessions[i];
        }
    }

    return NULL;
}

static struct ptp_session *session_alloc(void) {
    for (size_t i = 0; i < ARRAY_SIZE(sessions); i++) {
        if (sessions[i].conn == NULL) {
            return &sessions[i];
        }
    }

    return NULL;
}

static void session_log_final(struct ptp_session *s) {
    LOG_INF("[PTP] session end state %d rx %u badlen %u decerr %u staletok %u gaps %u stale %u errs %u",
            s->state, s->rx_frames, s->rx_bad_len, s->rx_decode_err, s->rx_stale_token,
            s->seq_gaps, s->stale_events, s->start_errs);
}

static void session_reset(struct ptp_session *s) {
#if IS_ENABLED(CONFIG_ZMK_PTP_USB_PROBE)
    zmk_ptp_usb_probe_split_end();
#endif
    memset(s, 0, sizeof(*s));
}

static uint8_t ptp_snapshot_notify_cb(struct bt_conn *conn, struct bt_gatt_subscribe_params *params,
                                      const void *data, uint16_t length) {
    ARG_UNUSED(conn);

    struct ptp_session *s = NULL;
    for (size_t i = 0; i < ARRAY_SIZE(sessions); i++) {
        if (&sessions[i].sub == params) {
            s = &sessions[i];
            break;
        }
    }
    if (s == NULL) {
        return BT_GATT_ITER_STOP;
    }

    if (!data) {
        LOG_INF("[PTP] unsubscribed");
        session_log_final(s);
        session_reset(s);
        return BT_GATT_ITER_STOP;
    }

    if (length != PTP_FRAME_BYTES) {
        s->rx_bad_len++;
        LOG_WRN("[PTP] bad length %u", length);
        return BT_GATT_ITER_CONTINUE;
    }

    struct ptp_frame frame;
    if (ptp_frame_decode(data, PTP_PROFILE_ID, &frame)) {
        s->rx_decode_err++;
        LOG_WRN("[PTP] decode failed");
        return BT_GATT_ITER_CONTINUE;
    }

    if (frame.token != s->token) {
        s->rx_stale_token++;
        LOG_DBG("[PTP] stale token %u", frame.token);
        return BT_GATT_ITER_CONTINUE;
    }

    uint32_t now = k_uptime_get_32();
    if (!s->first_frame) {
        uint32_t age = now - s->last_rx_ms;
        if (age > PTP_STALE_AFTER_MS) {
            s->stale_events++;
            LOG_WRN("[PTP] stale gap %u ms", age);
        }
    }

    if (s->first_frame) {
        if (frame.seq != 0) {
            LOG_INF("[PTP] resync at seq %u", frame.seq);
        }
    } else if (frame.seq != (uint16_t)(s->last_seq + 1)) {
        uint16_t diff = (uint16_t)(frame.seq - s->last_seq - 1);
        s->seq_gaps += diff;
        LOG_WRN("[PTP] seq jump %u -> %u (+%u)", s->last_seq, frame.seq, diff);
    }

    if (frame.state != s->prev_frame_state) {
        LOG_INF("[PTP] state %u -> %u active %u conf %u", s->prev_frame_state, frame.state,
                frame.active, frame.confidence);
        s->prev_frame_state = frame.state;
    }

    s->first_frame = false;
    s->stale_reported = false;
    s->last_seq = frame.seq;
    s->last_rx_ms = now;
    s->last_capture = frame.capture;
    s->rx_frames++;
#if IS_ENABLED(CONFIG_ZMK_PTP_USB_PROBE)
    zmk_ptp_usb_probe_submit_frame(&frame);
#endif

    return BT_GATT_ITER_CONTINUE;
}

static void ptp_start_done_cb(struct bt_conn *conn, uint8_t err,
                              struct bt_gatt_write_params *params) {
    ARG_UNUSED(conn);

    struct ptp_session *s = CONTAINER_OF(params, struct ptp_session, write_params);

    if (err) {
        s->start_errs++;
        LOG_WRN("[PTP] START rejected (att %u)", err);
        return;
    }

    s->state = PTP_SESSION_ACTIVE;
    s->first_frame = true;
    s->last_seq = 0;
#if IS_ENABLED(CONFIG_ZMK_PTP_USB_PROBE)
    zmk_ptp_usb_probe_split_begin();
#endif
    LOG_INF("[PTP] session active token %u profile %u surface %ux%u", s->token, PTP_PROFILE_ID,
            PTP_X_MAX, PTP_Y_MAX);
}

static void ptp_start_send(struct ptp_session *s) {
    uint32_t token = 0;
    for (int i = 0; i < 8; i++) {
        token = sys_rand32_get();
        if (token != 0) {
            break;
        }
    }
    if (token == 0) {
        token = ((uint32_t)k_uptime_get_32()) | 1U;
    }

    s->token = token;
    s->cmd[0] = PTP_FRAME_VERSION;
    s->cmd[1] = PTP_PROFILE_ID;
    sys_put_le32(token, &s->cmd[2]);

    s->write_params.func = ptp_start_done_cb;
    s->write_params.handle = s->command_handle;
    s->write_params.offset = 0;
    s->write_params.data = s->cmd;
    s->write_params.length = ZMK_SPLIT_BT_PTP_COMMAND_LEN;

    int err = bt_gatt_write(s->conn, &s->write_params);
    if (err) {
        s->start_errs++;
        LOG_WRN("[PTP] START queue failed (%d)", err);
    }
}

static void ptp_subscribe_done_cb(struct bt_conn *conn, uint8_t err,
                                  struct bt_gatt_subscribe_params *params) {
    ARG_UNUSED(conn);

    struct ptp_session *s = CONTAINER_OF(params, struct ptp_session, sub);

    if (err) {
        LOG_WRN("[PTP] subscribe failed (att %u)", err);
        return;
    }

    s->state = PTP_SESSION_SUBSCRIBED;
    LOG_INF("[PTP] subscribed");
    ptp_start_send(s);
}

static void ptp_subscribe(struct ptp_session *s) {
    s->sub.notify = ptp_snapshot_notify_cb;
    s->sub.subscribe = ptp_subscribe_done_cb;
    s->sub.value_handle = s->snapshot_handle;
    s->sub.end_handle = 0xFFFE;
    s->sub.disc_params = &s->ccc_disc;
    s->sub.value = BT_GATT_CCC_NOTIFY;
    atomic_set(&s->sub.flags, BT_GATT_SUBSCRIBE_FLAG_NO_RESUB);

    s->state = PTP_SESSION_SUBSCRIBING;

    int err = bt_gatt_subscribe(s->conn, &s->sub);
    if (err == -EALREADY) {
        ptp_subscribe_done_cb(s->conn, 0, &s->sub);
    } else if (err) {
        LOG_WRN("[PTP] subscribe queue failed (%d)", err);
    }
}

static void ptp_mtu_done_cb(struct bt_conn *conn, uint8_t err,
                            struct bt_gatt_exchange_params *params) {
    struct ptp_session *s = CONTAINER_OF(params, struct ptp_session, exchange_params);

    if (err) {
        LOG_WRN("[PTP] MTU exchange failed (att %u)", err);
        return;
    }

    s->mtu = bt_gatt_get_mtu(conn);
    LOG_INF("[PTP] MTU %u", s->mtu);

    if (s->mtu < PTP_FRAME_BYTES + 3) {
        LOG_WRN("[PTP] MTU too small for %u-byte frames", PTP_FRAME_BYTES);
    }

    ptp_subscribe(s);
}

static void ptp_session_kick(struct ptp_session *s) {
    if (s->state != PTP_SESSION_DISCOVERING) {
        return;
    }
    if (s->snapshot_handle == 0 || s->command_handle == 0) {
        return;
    }

    s->exchange_params.func = ptp_mtu_done_cb;
    int err = bt_gatt_exchange_mtu(s->conn, &s->exchange_params);
    if (err == -EALREADY) {
        s->mtu = bt_gatt_get_mtu(s->conn);
        LOG_INF("[PTP] MTU %u (already exchanged)", s->mtu);
        ptp_subscribe(s);
    } else if (err) {
        s->start_errs++;
        LOG_WRN("[PTP] MTU exchange queue failed (%d)", err);
    } else {
        s->state = PTP_SESSION_MTU;
    }
}

void zmk_split_bt_ptp_central_snapshot_found(struct bt_conn *conn, uint16_t value_handle) {
    struct ptp_session *s = session_for_conn(conn);
    if (s == NULL) {
        s = session_alloc();
        if (s == NULL) {
            LOG_WRN("[PTP] no session slot");
            return;
        }
        s->conn = conn;
        s->state = PTP_SESSION_DISCOVERING;
        s->prev_frame_state = 0xFF;
        LOG_INF("[PTP] session opened");
    }

    s->snapshot_handle = value_handle;
    ptp_session_kick(s);
}

void zmk_split_bt_ptp_central_command_found(struct bt_conn *conn, uint16_t value_handle) {
    struct ptp_session *s = session_for_conn(conn);
    if (s == NULL) {
        s = session_alloc();
        if (s == NULL) {
            LOG_WRN("[PTP] no session slot");
            return;
        }
        s->conn = conn;
        s->state = PTP_SESSION_DISCOVERING;
        s->prev_frame_state = 0xFF;
        LOG_INF("[PTP] session opened");
    }

    s->command_handle = value_handle;
    ptp_session_kick(s);
}

void zmk_split_bt_ptp_central_disconnected(struct bt_conn *conn) {
    struct ptp_session *s = session_for_conn(conn);
    if (s == NULL) {
        return;
    }

    session_log_final(s);
    session_reset(s);
}

static void ptp_status_timer_fn(struct k_timer *timer) {
    ARG_UNUSED(timer);

    uint32_t now = k_uptime_get_32();

    for (size_t i = 0; i < ARRAY_SIZE(sessions); i++) {
        struct ptp_session *s = &sessions[i];
        if (s->conn == NULL || s->state == PTP_SESSION_IDLE) {
            continue;
        }

        if (s->state == PTP_SESSION_ACTIVE && !s->first_frame && !s->stale_reported &&
            now - s->last_rx_ms > PTP_STALE_AFTER_MS) {
            s->stale_events++;
            s->stale_reported = true;
            LOG_WRN("[PTP] silent %u ms", now - s->last_rx_ms);
        }

        uint32_t age = s->first_frame ? 0 : now - s->last_rx_ms;
        LOG_INF("[PTP] sess state %d tok %u rx %u badlen %u decerr %u staletok %u gaps %u stale %u errs %u mtu %u age %u",
                s->state, s->token, s->rx_frames, s->rx_bad_len, s->rx_decode_err,
                s->rx_stale_token, s->seq_gaps, s->stale_events, s->start_errs, s->mtu, age);
    }
}

static int ptp_central_init(void) {
    k_timer_init(&ptp_status_timer, ptp_status_timer_fn, NULL);
    k_timer_start(&ptp_status_timer, K_MSEC(PTP_STATUS_PERIOD_MS), K_MSEC(PTP_STATUS_PERIOD_MS));

    return 0;
}

SYS_INIT(ptp_central_init, APPLICATION, CONFIG_ZMK_BLE_INIT_PRIORITY);