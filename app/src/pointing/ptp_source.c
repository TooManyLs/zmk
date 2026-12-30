/* SPDX-License-Identifier: MIT */

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <zephyr/devicetree.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <zmk/split/bluetooth/ptp.h>

#include "ptp_frame.h"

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
static uint32_t ptp_send_failed;

static void ptp_submit(const struct ptp_frame *frame) {
    k_spinlock_key_t key = k_spin_lock(&ptp_lock);
    uint32_t token = ptp_token;
    uint16_t seq = ptp_seq;
    if (token != 0) {
        ptp_seq = seq + 1;
    }
    k_spin_unlock(&ptp_lock, key);

    if (token == 0) {
        return;
    }

    struct ptp_frame out = *frame;
    out.token = token;
    out.seq = seq;

    uint8_t wire[PTP_FRAME_BYTES];
    if (ptp_frame_encode(&out, wire) != 0) {
        return;
    }
    if (zmk_split_bt_ptp_send(wire, out.state != PTP_FRAME_STATE_LIVE) != 0) {
        ptp_send_failed++;
    }
}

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

static int ptp_source_start(const uint8_t *cmd, uint16_t len) {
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
    ptp_token = token;
    ptp_seq = 0;
    k_spin_unlock(&ptp_lock, key);

    zmk_split_bt_ptp_flush();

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
    iqs5xx_request_snapshot(ptp_device);
#endif

    LOG_INF("PTP session started, token %u", token);
    return 0;
}

static void ptp_source_stop(void) {
    k_spinlock_key_t key = k_spin_lock(&ptp_lock);
    ptp_token = 0;
    k_spin_unlock(&ptp_lock, key);

#if IS_ENABLED(CONFIG_ZMK_PTP_SOURCE_SYNTHETIC)
    k_timer_stop(&ptp_synth_timer);
#endif

    zmk_split_bt_ptp_flush();

    LOG_INF("PTP session stopped, %u sends failed", ptp_send_failed);
}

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