/* SPDX-License-Identifier: MIT */

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <zephyr/devicetree.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <zmk/split/bluetooth/ptp.h>

#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include "ptp_stream.h"

#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_DRIVER)
#include <drivers/iqs5xx.h>
#endif

LOG_MODULE_REGISTER(ptp_source, LOG_LEVEL_INF);

BUILD_ASSERT(PTP_FRAME_BYTES == ZMK_SPLIT_BT_PTP_FRAME_LEN);
#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_DRIVER)
BUILD_ASSERT(PTP_FRAME_SLOTS == IQS5XX_CONTACTS);
#endif

#define PTP_SOURCE_CMD_VERSION PTP_FRAME_VERSION
#define PTP_SYNTH_PERIOD_MS 10
#define PTP_SYNTH_CAPTURE_STEP 100
#define PTP_SYNTH_IDLE_TICKS 200
#define PTP_SYNTH_RAMP_TICKS 10
#define PTP_SYNTH_HOLD_TICKS 50

#define PTP_SOURCE_PROPS(node_id)                                                              \
    static const struct device *const ptp_device = DEVICE_DT_GET(DT_PHANDLE(node_id, device)); \
    static const uint16_t ptp_x_max = DT_PROP(node_id, x_max);                                 \
    static const uint16_t ptp_y_max = DT_PROP(node_id, y_max);                                 \
    static const uint8_t ptp_profile_id = (uint8_t)DT_PROP(node_id, profile_id);

DT_FOREACH_STATUS_OKAY(zmk_ptp_source, PTP_SOURCE_PROPS)

static struct k_spinlock ptp_lock;
static uint32_t ptp_token;
static uint16_t ptp_seq;
static struct bt_conn *peer;
static const struct bt_gatt_attr *snapshot_attr;
static uint32_t faults, completed, high_water;
static uint32_t started_at;
static bool faulted, first_scan;
static struct ptp_frame pending[ZMK_SPLIT_BT_PTP_QUEUE_DEPTH];
static uint32_t queued_at[ARRAY_SIZE(pending)];
static uint8_t head, count;
/* Leave at least one of the split link's TX buffers for keyboard traffic. */
#define MAX_PENDING_NOTIFICATIONS (CONFIG_BT_CONN_TX_MAX > 2 ? 2 : 1)
static uint32_t tx_epoch;
static uint8_t in_flight;
static uint32_t last_complete_ms;
static bool have_completion;
K_SEM_DEFINE(tx_wake, 0, 1);

/* Called under ptp_lock. Capture the pending queue before discarding it.
 * The worker has already popped a failed send, so report its age separately. */
static void latch_fault(const char *reason, int err, int32_t send_age_ms) {
    if (!faulted) {
        uint32_t now = k_uptime_get_32();
        int32_t oldest = count ? (int32_t)(now - queued_at[head]) : -1;
        int32_t since_done = have_completion ? (int32_t)(now - last_complete_ms) : -1;
        faults++;
        faulted = true;
        LOG_WRN("[PTP] TX fault %u reason=%s err=%d queued=%u oldest_ms=%d send_ms=%d "
                "in_flight=%u last_done_ms=%d completed=%u high_water=%u",
                faults, reason, err, count, oldest, send_age_ms, in_flight, since_done,
                completed, high_water);
        count = 0;
    }
}

static void ptp_submit(const struct ptp_frame *frame) {
    k_spinlock_key_t key = k_spin_lock(&ptp_lock);
    if (!ptp_token || faulted) {
        goto done;
    }
#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_DRIVER)
    /* Reject an acquisition already underway when START replaced its token. */
    if (first_scan && (int32_t)(frame->capture - started_at) < 0) {
        goto done;
    }
#endif
    first_scan = false;
    for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
        if (frame->slot[i].x > ptp_x_max || frame->slot[i].y > ptp_y_max) {
            latch_fault("coordinate", 0, -1);
            k_sem_give(&tx_wake);
            goto done;
        }
    }
    if (count == ARRAY_SIZE(pending)) {
        latch_fault("queue_full", 0, -1);
    } else {
        unsigned int tail = (head + count) % ARRAY_SIZE(pending);
        pending[tail] = *frame;
        queued_at[tail] = k_uptime_get_32();
        count++;
        high_water = MAX(high_water, count);
    }
    k_sem_give(&tx_wake);
done:
    k_spin_unlock(&ptp_lock, key);
}

static void tx_complete(struct bt_conn *conn, void *user_data) {
    k_spinlock_key_t key = k_spin_lock(&ptp_lock);
    if (peer == conn && tx_epoch == POINTER_TO_UINT(user_data) && in_flight) {
        in_flight--;
        completed++;
        last_complete_ms = k_uptime_get_32();
        have_completion = true;
        if (count) {
            k_sem_give(&tx_wake);
        }
    }
    k_spin_unlock(&ptp_lock, key);
}

/* Bounded outstanding notifications. The keyboard's service queue never waits
 * behind touch traffic. A terminal fault bypasses the snapshot ring. */
static void tx_worker(void *p1, void *p2, void *p3) {
    for (;;) {
        k_spinlock_key_t key = k_spin_lock(&ptp_lock);
        if (!peer || (!count && !faulted)) {
            k_spin_unlock(&ptp_lock, key);
            k_sem_take(&tx_wake, K_FOREVER);
            continue;
        }
        uint32_t queued = queued_at[head];
        if (!faulted && k_uptime_get_32() - queued > PTP_QUEUE_LIMIT_MS) {
            latch_fault("queue_age", 0, -1);
        }
        if (!faulted && in_flight >= MAX_PENDING_NOTIFICATIONS) {
            uint32_t age = k_uptime_get_32() - queued;
            k_spin_unlock(&ptp_lock, key);
            if (age <= PTP_QUEUE_LIMIT_MS) {
                k_sem_take(&tx_wake, K_MSEC(PTP_QUEUE_LIMIT_MS + 1 - age));
            }
            continue;
        }
        bool urgent = faulted;
        struct ptp_frame frame;
        if (urgent) {
            frame = (struct ptp_frame){.version = PTP_FRAME_VERSION, .profile = ptp_profile_id,
                                       .state = PTP_FRAME_STATE_FAULT};
        } else {
            frame = pending[head];
            head = (head + 1) % ARRAY_SIZE(pending);
            count--;
        }
        uint32_t epoch = tx_epoch;
        if (!urgent) {
            in_flight++;
        }
        frame.token = ptp_token;
        frame.seq = ptp_seq++;
        struct bt_conn *conn = bt_conn_ref(peer);
        const struct bt_gatt_attr *attr = snapshot_attr;
        k_spin_unlock(&ptp_lock, key);

        uint8_t wire[PTP_FRAME_BYTES];
        const char *reason = "encode";
        int err = ptp_frame_encode(&frame, wire);
        if (!err && bt_conn_get_security(conn) >= BT_SECURITY_L2 &&
            bt_gatt_is_subscribed(conn, attr, BT_GATT_CCC_NOTIFY)) {
            reason = "notify";
            struct bt_gatt_notify_params params = {
                .attr = attr, .data = wire, .len = sizeof(wire),
                .func = urgent ? NULL : tx_complete, .user_data = UINT_TO_POINTER(epoch),
            };
            do {
                err = bt_gatt_notify_cb(conn, &params);
                if (err != -ENOMEM && err != -EAGAIN) {
                    break;
                }
                k_msleep(1);
                key = k_spin_lock(&ptp_lock);
                bool retired = tx_epoch != epoch || faulted;
                k_spin_unlock(&ptp_lock, key);
                if (retired) {
                    break;
                }
            } while (k_uptime_get_32() - queued < PTP_QUEUE_LIMIT_MS);
        } else if (!err) {
            reason = "link_not_ready";
            err = -ENOTCONN;
        }
        bt_conn_unref(conn);
        key = k_spin_lock(&ptp_lock);
        if (epoch == tx_epoch && err && !urgent) {
            in_flight--;
            latch_fault(reason, err, (int32_t)(k_uptime_get_32() - queued));
        }
        k_spin_unlock(&ptp_lock, key);
        if (urgent) {
            k_sem_take(&tx_wake, K_MSEC(100));
        }
    }
}

K_THREAD_DEFINE(ptp_tx, 2048, tx_worker, NULL, NULL, NULL, K_PRIO_PREEMPT(7), 0, 0);

#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_DRIVER)
static bool ptp_callback_registered;

static void ptp_source_frame_cb(const struct device *dev, const struct iqs5xx_frame *frame,
                                void *user);

static int ptp_source_ensure_callback(void) {
    if (ptp_callback_registered) {
        return 0;
    }
    int err = iqs5xx_set_frame_callback(ptp_device, ptp_source_frame_cb, NULL);
    if (!err) {
        ptp_callback_registered = true;
    }
    return err;
}

static void ptp_source_frame_cb(const struct device *dev, const struct iqs5xx_frame *frame,
                                void *user) {
    ARG_UNUSED(dev);
    ARG_UNUSED(user);

    struct ptp_frame out = {0};
    out.version = PTP_FRAME_VERSION;
    out.profile = ptp_profile_id;
    out.capture = frame->capture_100us;
    out.state = (uint8_t)frame->state;
    out.active = frame->active;
    out.confidence = frame->confidence;
    out.previous_cycle_ms = frame->previous_cycle_ms;

    for (uint8_t slot = 0; slot < PTP_FRAME_SLOTS; slot++) {
        out.slot[slot].tag = frame->contacts[slot].tag;
        out.slot[slot].x = frame->contacts[slot].x;
        out.slot[slot].y = frame->contacts[slot].y;
    }

    ptp_submit(&out);
}
#endif

#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_SYNTHETIC)
enum ptp_synth_phase {
    PTP_SYNPHASE_INIT_CLEAR,
    PTP_SYNPHASE_IDLE,
    PTP_SYNPHASE_RAMP,
    PTP_SYNPHASE_HOLD,
    PTP_SYNPHASE_BLOCKED,
    PTP_SYNPHASE_CLEAR,
};

static struct k_timer ptp_synth_timer;
static enum ptp_synth_phase ptp_synth_phase;
static uint8_t ptp_synth_step;
static uint8_t ptp_synth_count;
static uint16_t ptp_synth_idle_ticks;
static uint16_t ptp_synth_hold_ticks;
static uint32_t ptp_synth_capture;
static uint8_t ptp_synth_present;
static uint16_t ptp_synth_tags[PTP_FRAME_SLOTS];

static uint16_t ptp_synth_next_tag(uint8_t slot) {
    uint16_t tag = ptp_synth_tags[slot] + 1;
    if (tag == 0) {
        tag = 1;
    }
    ptp_synth_tags[slot] = tag;
    return tag;
}

static uint16_t ptp_synth_x(uint8_t slot) {
    uint16_t base = (uint16_t)((uint32_t)ptp_x_max * (2u + 3u * (slot % 3u)) / 10u);
    return base + (uint16_t)((ptp_synth_step % 4u) * ((uint32_t)ptp_x_max / 64u));
}

static uint16_t ptp_synth_y(uint8_t slot) {
    uint16_t base = (uint16_t)((uint32_t)ptp_y_max * (3u + 3u * (slot / 3u)) / 10u);
    return base + (uint16_t)((ptp_synth_step % 2u) * ((uint32_t)ptp_y_max / 128u));
}

static void ptp_synth_emit(uint8_t state, uint8_t active) {
    struct ptp_frame frame = {0};
    frame.version = PTP_FRAME_VERSION;
    frame.profile = ptp_profile_id;
    frame.capture = ptp_synth_capture;
    frame.state = state;
    frame.active = active;
    frame.confidence = active;
    frame.previous_cycle_ms = PTP_SYNTH_PERIOD_MS;

    if (state == PTP_FRAME_STATE_LIVE) {
        for (uint8_t slot = 0; slot < PTP_FRAME_SLOTS; slot++) {
            if (active & BIT(slot)) {
                frame.slot[slot].tag = ptp_synth_tags[slot];
                frame.slot[slot].x = ptp_synth_x(slot);
                frame.slot[slot].y = ptp_synth_y(slot);
            }
        }
    }

    ptp_submit(&frame);
}

static void ptp_synth_work_fn(struct k_work *work) {
    ARG_UNUSED(work);
    ptp_synth_capture += PTP_SYNTH_CAPTURE_STEP;

    switch (ptp_synth_phase) {
    case PTP_SYNPHASE_INIT_CLEAR:
        ptp_synth_emit(PTP_FRAME_STATE_CLEAR, 0);
        ptp_synth_phase = PTP_SYNPHASE_IDLE;
        ptp_synth_idle_ticks = 0;
        break;
    case PTP_SYNPHASE_IDLE:
        ptp_synth_idle_ticks++;
        if (ptp_synth_idle_ticks >= PTP_SYNTH_IDLE_TICKS) {
            ptp_synth_phase = PTP_SYNPHASE_RAMP;
            ptp_synth_step = 0;
            ptp_synth_count = 1;
            ptp_synth_present = BIT(0);
            ptp_synth_next_tag(0);
        }
        break;
    case PTP_SYNPHASE_RAMP: {
        uint8_t active = 0;
        for (uint8_t slot = 0; slot < ptp_synth_count; slot++) {
            active |= BIT(slot);
        }
        ptp_synth_emit(PTP_FRAME_STATE_LIVE, active);
        ptp_synth_step++;
        if (ptp_synth_step >= PTP_SYNTH_RAMP_TICKS) {
            ptp_synth_step = 0;
            ptp_synth_count++;
            if (ptp_synth_count > PTP_FRAME_SLOTS) {
                ptp_synth_count = PTP_FRAME_SLOTS;
                ptp_synth_phase = PTP_SYNPHASE_HOLD;
                ptp_synth_hold_ticks = 0;
            } else {
                ptp_synth_present |= BIT(ptp_synth_count - 1);
                ptp_synth_next_tag(ptp_synth_count - 1);
            }
        }
        break;
    }
    case PTP_SYNPHASE_HOLD:
        ptp_synth_step = 0;
        ptp_synth_emit(PTP_FRAME_STATE_LIVE, ptp_synth_present);
        ptp_synth_hold_ticks++;
        if (ptp_synth_hold_ticks >= PTP_SYNTH_HOLD_TICKS) {
            ptp_synth_phase = PTP_SYNPHASE_BLOCKED;
        }
        break;
    case PTP_SYNPHASE_BLOCKED:
        ptp_synth_emit(PTP_FRAME_STATE_BLOCKED, 0);
        ptp_synth_phase = PTP_SYNPHASE_CLEAR;
        break;
    case PTP_SYNPHASE_CLEAR:
        ptp_synth_emit(PTP_FRAME_STATE_CLEAR, 0);
        ptp_synth_present = 0;
        ptp_synth_phase = PTP_SYNPHASE_IDLE;
        ptp_synth_idle_ticks = 0;
        break;
    }
}

K_WORK_DEFINE(ptp_synth_work, ptp_synth_work_fn);

static void ptp_synth_timer_fn(struct k_timer *timer) {
    ARG_UNUSED(timer);
    k_work_submit(&ptp_synth_work);
}
#endif

static void stop_peer(struct bt_conn *conn);

static int ptp_source_start(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                            const uint8_t *cmd, uint16_t len) {
    if (len != ZMK_SPLIT_BT_PTP_COMMAND_LEN || cmd[0] != PTP_SOURCE_CMD_VERSION ||
        cmd[1] != ptp_profile_id) {
        return -EINVAL;
    }

    uint32_t token = (uint32_t)cmd[2] | ((uint32_t)cmd[3] << 8) | ((uint32_t)cmd[4] << 16) |
                     ((uint32_t)cmd[5] << 24);
    if (token == 0) {
        return -EINVAL;
    }

#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_DRIVER)
    if (!device_is_ready(ptp_device)) {
        return -ENODEV;
    }
    int err = ptp_source_ensure_callback();
    if (err) {
        return err;
    }
#endif

    k_spinlock_key_t key = k_spin_lock(&ptp_lock);
    if (peer && peer != conn) {
        k_spin_unlock(&ptp_lock, key);
        return -EBUSY;
    }
    if (!peer) {
        peer = bt_conn_ref(conn);
    }
    snapshot_attr = attr;
    tx_epoch++;
    in_flight = 0;
    have_completion = false;
    head = count = 0;
    faulted = false;
    first_scan = true;
    started_at = k_ticks_to_us_floor64(k_uptime_ticks()) / 100;
    ptp_token = token;
    ptp_seq = 0;
    k_spin_unlock(&ptp_lock, key);

    k_sem_give(&tx_wake);

#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_SYNTHETIC)
    k_timer_stop(&ptp_synth_timer);
    ptp_synth_phase = PTP_SYNPHASE_INIT_CLEAR;
    ptp_synth_step = 0;
    ptp_synth_count = 0;
    ptp_synth_idle_ticks = 0;
    ptp_synth_hold_ticks = 0;
    ptp_synth_present = 0;
    for (uint8_t slot = 0; slot < PTP_FRAME_SLOTS; slot++) {
        ptp_synth_tags[slot] = 0;
    }
    k_timer_start(&ptp_synth_timer, K_MSEC(PTP_SYNTH_PERIOD_MS), K_MSEC(PTP_SYNTH_PERIOD_MS));
#endif

#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_DRIVER)
    err = iqs5xx_request_snapshot(ptp_device);
    if (err) {
        stop_peer(conn);
        return err;
    }
#endif

    struct bt_conn_info info;
    if (!bt_conn_get_info(conn, &info)) {
        LOG_INF("PTP session started, token %u split_interval_us=%u latency=%u", token,
                (unsigned int)info.le.interval * 1250U, info.le.latency);
    } else {
        LOG_INF("PTP session started, token %u", token);
    }
    return 0;
}

static void stop_peer(struct bt_conn *conn) {
    k_spinlock_key_t key = k_spin_lock(&ptp_lock);
    if (!peer || (conn && conn != peer)) {
        k_spin_unlock(&ptp_lock, key);
        return;
    }
    struct bt_conn *old = peer;
    peer = NULL;
    tx_epoch++;
    count = 0;
    ptp_token = 0;
    k_spin_unlock(&ptp_lock, key);

#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_SYNTHETIC)
    k_timer_stop(&ptp_synth_timer);
#endif

    bt_conn_unref(old);
    LOG_INF("PTP stopped, completed %u high water %u faults %u", completed, high_water, faults);
}

static void ptp_source_stop(void) { stop_peer(NULL); }

static void peer_disconnected(struct bt_conn *conn, uint8_t reason) { stop_peer(conn); }

static void peer_security(struct bt_conn *conn, bt_security_t level, enum bt_security_err err) {
    if (err || level < BT_SECURITY_L2) {
        stop_peer(conn);
    }
}

BT_CONN_CB_DEFINE(ptp_peer_callbacks) = {
    .disconnected = peer_disconnected,
    .security_changed = peer_security,
};

static int ptp_source_init(void) {
    zmk_split_bt_ptp_set_handlers(ptp_source_start, ptp_source_stop);

#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_DRIVER)
    int err = ptp_source_ensure_callback();
    if (err) {
        LOG_WRN("Touchpad frame callback not registered (%d)", err);
    }
#endif

#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_SYNTHETIC)
    k_timer_init(&ptp_synth_timer, ptp_synth_timer_fn, NULL);
#endif

    return 0;
}
SYS_INIT(ptp_source_init, APPLICATION, CONFIG_ZMK_BLE_INIT_PRIORITY);
