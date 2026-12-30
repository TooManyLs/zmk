/* SPDX-License-Identifier: MIT */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <zephyr/usb/class/usb_hid.h>

#include <zmk/endpoints.h>
#include <zmk/ptp_usb_probe.h>

#include "ptp_frame.h"
#include "ptp_usb_descriptor.h"
#include "ptp_usb_report.h"

LOG_MODULE_REGISTER(ptp_usb_probe, LOG_LEVEL_INF);

#define PROBE_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(zmk_ptp_usb_probe)
#define X_MAX DT_PROP(PROBE_NODE, x_max)
#define Y_MAX DT_PROP(PROBE_NODE, y_max)
#define WIDTH DT_PROP(PROBE_NODE, width)
#define HEIGHT DT_PROP(PROBE_NODE, height)

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(zmk_ptp_usb_probe) == 1);
BUILD_ASSERT(X_MAX > 0 && X_MAX <= INT16_MAX && Y_MAX > 0 && Y_MAX <= INT16_MAX);
BUILD_ASSERT(WIDTH > 0 && WIDTH <= INT16_MAX && HEIGHT > 0 && HEIGHT <= INT16_MAX);
BUILD_ASSERT(CONFIG_USB_HID_DEVICE_COUNT == 2);
BUILD_ASSERT(CONFIG_HID_INTERRUPT_EP_MPS == 64);
BUILD_ASSERT(CONFIG_USB_HID_REPORTS >= PTP_TOUCH_ID);
BUILD_ASSERT(sizeof(struct ptp_usb_report) == 35);
BUILD_ASSERT(CONFIG_ZMK_USB_HID_INIT_PRIORITY < CONFIG_ZMK_USB_INIT_PRIORITY);

static const uint8_t ptp_usb_descriptor[] = {
    PTP_TOUCH_BEGIN,
    PTP_FINGER(X_MAX, Y_MAX, WIDTH, HEIGHT),
    PTP_FINGER(X_MAX, Y_MAX, WIDTH, HEIGHT),
    PTP_FINGER(X_MAX, Y_MAX, WIDTH, HEIGHT),
    PTP_FINGER(X_MAX, Y_MAX, WIDTH, HEIGHT),
    PTP_FINGER(X_MAX, Y_MAX, WIDTH, HEIGHT),
    PTP_SCAN_AND_COUNT,
    PTP_BUTTON,
    PTP_TOUCH_END,
    PTP_CONFIGURATION,
};

BUILD_ASSERT(sizeof(ptp_usb_descriptor) == 431);

/* Five contacts in the synthetic clickpad profile. */
static const uint8_t capabilities[] = {PTP_CAPABILITIES_ID, PTP_CONTACTS};

/* Default sample from Microsoft's Windows Precision Touchpad collection
 * documentation. This value provides the feature for development devices.
 */
static const uint8_t certification_status[] = {
    PTP_CERTIFICATION_ID,
    0xfc, 0x28, 0xfe, 0x84, 0x40, 0xcb, 0x9a, 0x87, 0x0d, 0xbe, 0x57, 0x3c, 0xb6, 0x70, 0x09, 0x88,
    0x07, 0x97, 0x2d, 0x2b, 0xe3, 0x38, 0x34, 0xb6, 0x6c, 0xed, 0xb0, 0xf7, 0xe5, 0x9c, 0xf6, 0xc2,
    0x2e, 0x84, 0x1b, 0xe8, 0xb4, 0x51, 0x78, 0x43, 0x1f, 0x28, 0x4b, 0x7c, 0x2d, 0x53, 0xaf, 0xfc,
    0x47, 0x70, 0x1b, 0x59, 0x6f, 0x74, 0x43, 0xc4, 0xf3, 0x47, 0x18, 0x53, 0x1a, 0xa2, 0xa1, 0x71,
    0xc7, 0x95, 0x0e, 0x31, 0x55, 0x21, 0xd3, 0xb5, 0x1e, 0xe9, 0x0c, 0xba, 0xec, 0xb8, 0x89, 0x19,
    0x3e, 0xb3, 0xaf, 0x75, 0x81, 0x9d, 0x53, 0xb9, 0x41, 0x57, 0xf4, 0x6d, 0x39, 0x25, 0x29, 0x7c,
    0x87, 0xd9, 0xb4, 0x98, 0x45, 0x7d, 0xa7, 0x26, 0x9c, 0x65, 0x3b, 0x85, 0x68, 0x89, 0xd7, 0x3b,
    0xbd, 0xff, 0x14, 0x67, 0xf2, 0x2b, 0xf0, 0x2a, 0x41, 0x54, 0xf0, 0xfd, 0x2c, 0x66, 0x7c, 0xf8,
    0xc0, 0x8f, 0x33, 0x13, 0x03, 0xf1, 0xd3, 0xc1, 0x0b, 0x89, 0xd9, 0x1b, 0x62, 0xcd, 0x51, 0xb7,
    0x80, 0xb8, 0xaf, 0x3a, 0x10, 0xc1, 0x8a, 0x5b, 0xe8, 0x8a, 0x56, 0xf0, 0x8c, 0xaa, 0xfa, 0x35,
    0xe9, 0x42, 0xc4, 0xd8, 0x55, 0xc3, 0x38, 0xcc, 0x2b, 0x53, 0x5c, 0x69, 0x52, 0xd5, 0xc8, 0x73,
    0x02, 0x38, 0x7c, 0x73, 0xb6, 0x41, 0xe7, 0xff, 0x05, 0xd8, 0x2b, 0x79, 0x9a, 0xe2, 0x34, 0x60,
    0x8f, 0xa3, 0x32, 0x1f, 0x09, 0x78, 0x62, 0xbc, 0x80, 0xe3, 0x0f, 0xbd, 0x65, 0x20, 0x08, 0x13,
    0xc1, 0xe2, 0xee, 0x53, 0x2d, 0x86, 0x7e, 0xa7, 0x5a, 0xc5, 0xd3, 0x7d, 0x98, 0xbe, 0x31, 0x48,
    0x1f, 0xfb, 0xda, 0xaf, 0xa2, 0xa8, 0x6a, 0x89, 0xd6, 0xbf, 0xf2, 0xd3, 0x32, 0x2a, 0x9a, 0xe4,
    0xcf, 0x17, 0xb7, 0xb8, 0xf4, 0xe1, 0x33, 0x08, 0x24, 0x8b, 0xc4, 0x43, 0xa5, 0xe5, 0x24, 0xc2,
};

BUILD_ASSERT(sizeof(certification_status) == 257);

enum {
    REPORT_TYPE_MASK = 0xff00,
    REPORT_ID_MASK = 0xff,
    INPUT_REPORT = 0x0100,
    FEATURE_REPORT = 0x0300,
    PTP_MODE = 3,
    SURFACE_ENABLED = BIT(0),
    DEFAULT_SWITCHES = BIT(0) | BIT(1),
    SAMPLE_COUNT = 35,
    SAMPLE_PERIOD_MS = 10,
};

struct probe_status {
    uint32_t generation;
    uint32_t gate_revision;
    uint16_t get_mask;
    uint16_t capability_length;
    uint16_t certification_length;
    uint16_t mode_writes;
    uint16_t switch_writes;
    uint16_t reports_completed;
    int last_error;
    uint8_t mode;
    uint8_t switches;
    bool configured;
    bool suspended;
    bool capabilities_read;
};

static const struct device *probe;
static struct k_spinlock lock;

static struct probe_status status = {.mode = PTP_MODE, .switches = DEFAULT_SWITCHES};
static struct ptp_usb_report committed = {.bytes = {PTP_TOUCH_ID}};
static struct ptp_usb_report tx_report;
/* Control transfers on EP0 are serialized by the USB stack. */
static struct ptp_usb_report control_input;
static uint8_t control_feature[2];

K_SEM_DEFINE(transfer_done, 0, 1);

#define SPLIT_QUEUE_DEPTH 8

static atomic_t split_active;
static uint32_t split_generation;

K_MSGQ_DEFINE(ptp_frame_q, sizeof(struct ptp_frame), SPLIT_QUEUE_DEPTH, 4);

static struct ptp_usb_report last_live_report;
static bool have_live;
static uint32_t drain_generation;

static struct probe_status status_snapshot(void) {
    k_spinlock_key_t key = k_spin_lock(&lock);
    struct probe_status snapshot = status;
    k_spin_unlock(&lock, key);
    return snapshot;
}

static bool surface_enabled(const struct probe_status *current) {
    return current->mode == PTP_MODE && (current->switches & SURFACE_ENABLED);
}

void zmk_ptp_usb_probe_bus_status(enum usb_dc_status_code event) {
    bool invalidate = false;
    k_spinlock_key_t key = k_spin_lock(&lock);

    switch (event) {
    case USB_DC_RESET:
    case USB_DC_DISCONNECTED:
    case USB_DC_ERROR:
        status = (struct probe_status){
            .generation = status.generation + 1,
            .mode = PTP_MODE,
            .switches = DEFAULT_SWITCHES,
        };
        ptp_usb_report_begin(&committed, 0);
        invalidate = true;
        break;
    case USB_DC_CONFIGURED:
        status.configured = true;
        status.suspended = false;
        break;
    case USB_DC_SUSPEND:
        status.suspended = true;
        status.gate_revision++;
        break;
    case USB_DC_RESUME:
        status.suspended = false;
        break;
    default:
        break;
    }

    k_spin_unlock(&lock, key);
    if (invalidate) {
        k_sem_give(&transfer_done);
    }
}

static int get_report(const struct device *dev, struct usb_setup_packet *setup, int32_t *length,
                      uint8_t **data) {
    /* The HID class has already matched wIndex to this interface. */
    if (dev != probe || setup->wIndex > UINT8_MAX) {
        return -EINVAL;
    }

    uint16_t type = setup->wValue & REPORT_TYPE_MASK;
    uint8_t id = setup->wValue & REPORT_ID_MASK;
    if (type == INPUT_REPORT && id == PTP_TOUCH_ID) {
        k_spinlock_key_t key = k_spin_lock(&lock);
        control_input = committed;
        k_spin_unlock(&lock, key);
        *data = control_input.bytes;
        *length = sizeof(control_input);
        return 0;
    }
    if (type != FEATURE_REPORT) {
        return -ENOTSUP;
    }

    if (id == PTP_CAPABILITIES_ID || id == PTP_CERTIFICATION_ID) {
        const bool read_capabilities = id == PTP_CAPABILITIES_ID;
        k_spinlock_key_t key = k_spin_lock(&lock);
        status.get_mask |= BIT(id);
        if (read_capabilities) {
            status.capability_length = setup->wLength;
            if (setup->wLength >= 2) {
                status.capabilities_read = true;
            }
        } else {
            status.certification_length = setup->wLength;
        }
        k_spin_unlock(&lock, key);

        /* The legacy callback type is non-const. EP0 reads this buffer
         * and limits the response to the host's wLength.
         */
        *data = (uint8_t *)(read_capabilities ? capabilities : certification_status);
        *length = read_capabilities ? sizeof(capabilities) : sizeof(certification_status);
        LOG_INF("GET feature %u, requested %u, available %d bytes", id, setup->wLength, *length);
        return 0;
    }

    k_spinlock_key_t key = k_spin_lock(&lock);
    control_feature[0] = id;
    switch (id) {
    case PTP_INPUT_MODE_ID:
        control_feature[1] = status.mode;
        break;
    case PTP_SWITCHES_ID:
        control_feature[1] = status.switches;
        break;
    default:
        k_spin_unlock(&lock, key);
        return -ENOTSUP;
    }
    status.get_mask |= BIT(id);
    k_spin_unlock(&lock, key);

    LOG_INF("GET feature %u, requested %u bytes", id, setup->wLength);
    *data = control_feature;
    *length = sizeof(control_feature);
    return 0;
}

static int set_report(const struct device *dev, struct usb_setup_packet *setup, int32_t *length,
                      uint8_t **data) {
    if (dev != probe || setup->wIndex > UINT8_MAX ||
        (setup->wValue & REPORT_TYPE_MASK) != FEATURE_REPORT) {
        return -EINVAL;
    }

    uint8_t id = setup->wValue & REPORT_ID_MASK;
    if (id != PTP_INPUT_MODE_ID && id != PTP_SWITCHES_ID) {
        return -ENOTSUP;
    }
    if (*length != 2 || setup->wLength != 2 || (*data)[0] != id) {
        LOG_WRN("Rejected SET feature %u, requested %u bytes, received %d", id, setup->wLength,
                *length);
        return -EINVAL;
    }

    uint8_t value = (*data)[1];
    if (id == PTP_SWITCHES_ID && (value & ~DEFAULT_SWITCHES)) {
        LOG_WRN("Rejected SET switches value 0x%02x", value);
        return -EINVAL;
    }

    k_spinlock_key_t key = k_spin_lock(&lock);
    bool was_enabled = surface_enabled(&status);
    if (id == PTP_INPUT_MODE_ID) {
        status.mode = value == PTP_MODE ? PTP_MODE : 0;
        status.mode_writes++;
    } else {
        status.switches = value;
        status.switch_writes++;
    }
    if (was_enabled && !surface_enabled(&status)) {
        status.gate_revision++;
    }
    k_spin_unlock(&lock, key);
    LOG_INF("SET feature %u to 0x%02x", id, value);
    return 0;
}

static void in_ready(const struct device *dev) {
    if (dev == probe) {
        k_sem_give(&transfer_done);
    }
}

static const struct hid_ops ops = {
    .get_report = get_report,
    .set_report = set_report,
    .int_in_ready = in_ready,
};

static int send_report(uint32_t generation, const struct ptp_usb_report *report) {
    struct probe_status current = status_snapshot();
    if (current.generation != generation || !current.configured) {
        return -ENODEV;
    }
    if (current.suspended) {
        return -EAGAIN;
    }

    /* No other sender uses HID_1. Keep tx_report stable through completion. */
    tx_report = *report;
    k_sem_reset(&transfer_done);
    uint32_t written = 0;
    int err = hid_int_ep_write(probe, tx_report.bytes, sizeof(tx_report), &written);
    if (err) {
        return err;
    }
    if (written != sizeof(tx_report)) {
        return -EIO;
    }
    if (k_sem_take(&transfer_done, K_MSEC(100))) {
        return -ETIMEDOUT;
    }

    k_spinlock_key_t key = k_spin_lock(&lock);
    if (status.generation != generation) {
        k_spin_unlock(&lock, key);
        return -ENODEV;
    }
    committed = tx_report;
    status.reports_completed++;
    k_spin_unlock(&lock, key);
    return 0;
}

static bool enabled(const struct probe_status *epoch) {
    struct probe_status current = status_snapshot();
    return current.generation == epoch->generation && current.gate_revision == epoch->gate_revision &&
           current.configured && !current.suspended && surface_enabled(&current) &&
           zmk_endpoint_get_selected().transport == ZMK_TRANSPORT_USB;
}

static uint16_t scan_time(int64_t start_ms) { return (uint16_t)((k_uptime_get() - start_ms) * 10); }

static int lift_contacts(uint32_t generation, struct ptp_usb_report *report, int64_t start_ms) {
    /* A suspended host can receive the final release on resume. A reset
     * invalidates its contact table, so never send old lifts after a reset.
     */
    struct probe_status current = status_snapshot();
    while (current.generation == generation && current.suspended) {
        k_msleep(25);
        current = status_snapshot();
    }

    ptp_usb_report_lift(report, scan_time(start_ms));
    int err = send_report(generation, report);
    if (!err) {
        k_spinlock_key_t key = k_spin_lock(&lock);
        if (status.generation == generation) {
            ptp_usb_report_begin(&committed, 0);
        }
        k_spin_unlock(&lock, key);
    }
    return err;
}

static int run_group(const struct probe_status *epoch, uint8_t count, uint8_t first_id) {
    int64_t start_ms = k_uptime_get();
    struct ptp_usb_report last_live;
    bool live = false;

    for (uint8_t sample = 0; sample < SAMPLE_COUNT && enabled(epoch); sample++) {
        struct ptp_usb_report current;
        ptp_usb_report_begin(&current, scan_time(start_ms));
        for (uint8_t slot = 0; slot < count; slot++) {
            /* Spread contacts on a grid. Only move one- and two-finger
             * groups so this probe does not trigger task switching gestures.
             */
            uint16_t x = X_MAX * (2 + 3 * (slot % 3)) / 10;
            uint16_t y = Y_MAX * (3 + 3 * (slot / 3)) / 10;
            if (count <= 2) {
                y += sample * Y_MAX / (8 * (SAMPLE_COUNT - 1));
            }
            int err = ptp_usb_report_add(&current, first_id + slot, x, y,
                                        PTP_CONFIDENCE | PTP_TIP);
            if (err) {
                return err;
            }
        }

        int err = send_report(epoch->generation, &current);
        if (err) {
            if (live && err == -EAGAIN) {
                return lift_contacts(epoch->generation, &last_live, start_ms);
            }
            return err;
        }
        last_live = current;
        live = true;
        k_msleep(SAMPLE_PERIOD_MS);
    }

    return live ? lift_contacts(epoch->generation, &last_live, start_ms) : 0;
}

static void flush_frame_queue(void) {
    struct ptp_frame frame;
    while (k_msgq_get(&ptp_frame_q, &frame, K_NO_WAIT) == 0) {
    }
}

void zmk_ptp_usb_probe_split_begin(void) {
    flush_frame_queue();
    split_generation = status_snapshot().generation;
    atomic_set(&split_active, 1);
}

void zmk_ptp_usb_probe_split_end(void) {
    atomic_set(&split_active, 0);
    flush_frame_queue();
}

void zmk_ptp_usb_probe_submit_frame(const struct ptp_frame *frame) {
    if (k_msgq_put(&ptp_frame_q, frame, K_NO_WAIT)) {
        struct ptp_frame discarded;
        if (k_msgq_get(&ptp_frame_q, &discarded, K_NO_WAIT) == 0) {
            k_msgq_put(&ptp_frame_q, frame, K_NO_WAIT);
        }
    }
}

static bool split_suppresses_synthetic(const struct probe_status *current) {
    return atomic_get(&split_active) ||
           (split_generation != 0 && current->generation == split_generation);
}

static int send_split_frame(const struct probe_status *epoch, const struct ptp_frame *frame) {
    if (frame->state != PTP_FRAME_STATE_LIVE || frame->active == 0) {
        if (!have_live) {
            return 0;
        }
        have_live = false;
        return lift_contacts(epoch->generation, &last_live_report, 0);
    }

    struct ptp_usb_report current;
    ptp_usb_report_begin(&current, scan_time(0));
    for (uint8_t i = 0; i < PTP_FRAME_SLOTS; i++) {
        if (!(frame->active & BIT(i))) {
            continue;
        }
        uint8_t flags = PTP_TIP;
        if (frame->confidence & BIT(i)) {
            flags |= PTP_CONFIDENCE;
        }
        int err = ptp_usb_report_add(&current, i + 1, MIN(frame->slot[i].x, (uint16_t)X_MAX),
                                     MIN(frame->slot[i].y, (uint16_t)Y_MAX), flags);
        if (err) {
            return err;
        }
    }

    int err = send_report(epoch->generation, &current);
    if (!err) {
        last_live_report = current;
        have_live = true;
    }
    return err;
}

static void drain_split_frames(struct probe_status *epoch) {
    if (epoch->generation != drain_generation) {
        drain_generation = epoch->generation;
        have_live = false;
        flush_frame_queue();
    }
    if (!enabled(epoch)) {
        flush_frame_queue();
        k_msleep(50);
        return;
    }

    struct ptp_frame frame;
    if (k_msgq_get(&ptp_frame_q, &frame, K_MSEC(10))) {
        return;
    }

    for (;;) {
        int err = send_split_frame(epoch, &frame);
        if (err == -ENODEV) {
            flush_frame_queue();
            return;
        }
        if (err && err != -EAGAIN) {
            LOG_WRN("Split frame send failed: %d", err);
        }
        if (k_msgq_get(&ptp_frame_q, &frame, K_NO_WAIT)) {
            break;
        }
    }
}

static void run_probe(void *unused1, void *unused2, void *unused3) {
    ARG_UNUSED(unused1);
    ARG_UNUSED(unused2);
    ARG_UNUSED(unused3);
    uint32_t completed_generation = UINT32_MAX;
    int64_t next_status_log = 0;

    for (;;) {
        struct probe_status current = status_snapshot();
        if (current.configured && !current.suspended && k_uptime_get() >= next_status_log) {
            LOG_INF("USB session %u, surface %u x %u (0.1 mm), reads 0x%03x, mode %u, switches 0x%02x",
                    current.generation, WIDTH, HEIGHT, current.get_mask, current.mode, current.switches);
            LOG_INF("Clickpad probe: requests cap/cert %u/%u, mode/switch writes %u/%u, reports %u, error %d",
                    current.capability_length, current.certification_length, current.mode_writes,
                    current.switch_writes, current.reports_completed, current.last_error);
            next_status_log = k_uptime_get() + 5000;
        }
        if (split_suppresses_synthetic(&current)) {
            if (current.capabilities_read) {
                drain_split_frames(&current);
            } else {
                k_msleep(50);
            }
            continue;
        }
        if (current.generation == completed_generation || !current.capabilities_read ||
            !enabled(&current)) {
            k_msleep(50);
            continue;
        }
        /* Allow the host to finish enumeration and set its preferences. */
        k_msleep(2000);
        if (!enabled(&current)) {
            continue;
        }

        completed_generation = current.generation;
        uint8_t next_id = 1;
        for (uint8_t count = 1; count <= PTP_CONTACTS && enabled(&current); count++) {
            int err = run_group(&current, count, next_id);
            if (err) {
                k_spinlock_key_t key = k_spin_lock(&lock);
                if (status.generation == current.generation) {
                    status.last_error = err;
                }
                k_spin_unlock(&lock, key);
                LOG_WRN("PTP USB probe stopped at %u contacts: %d", count, err);
                break;
            }
            LOG_INF("Synthetic group %u complete", count);
            next_id += count;
            k_msleep(350);
        }
    }
}

K_THREAD_DEFINE(ptp_usb_probe, 1024, run_probe, NULL, NULL, NULL, K_PRIO_PREEMPT(7), 0, 0);

int zmk_ptp_usb_probe_init(void) {
    probe = device_get_binding("HID_1");
    if (!device_is_ready(probe)) {
        LOG_ERR("PTP USB probe could not open HID_1");
        return -ENODEV;
    }
    usb_hid_register_device(probe, ptp_usb_descriptor, sizeof(ptp_usb_descriptor), &ops);
    return usb_hid_init(probe);
}
