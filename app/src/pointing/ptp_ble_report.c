/* SPDX-License-Identifier: MIT */
#include <errno.h>
#include <string.h>

#include "ptp_ble_report.h"

int ptp_ble_pack(const struct ptp_batch *batch, struct ptp_ble_packet packets[PTP_BLE_PACKETS]) {
    struct ptp_usb_report report;
    int err = ptp_usb_report_pack(&report, batch);
    if (err) {
        return err;
    }
    memset(packets, 0, PTP_BLE_PACKETS * sizeof(*packets));
    int n = (batch->count + PTP_BLE_SLOTS - 1) / PTP_BLE_SLOTS;
    for (int i = 0; i < n; i++) {
        unsigned int first = i * PTP_BLE_SLOTS;
        unsigned int remaining = batch->count - first;
        unsigned int records = remaining < PTP_BLE_SLOTS ? remaining : PTP_BLE_SLOTS;
        uint8_t *body = packets[i].body;
        /* GATT identifies the report via its Report Reference. Only the
         * first packet carries the total count, including all lifts. */
        memcpy(body, &report.bytes[1 + first * PTP_FINGER_BYTES], records * PTP_FINGER_BYTES);
        memcpy(body + PTP_BLE_SCAN, &report.bytes[PTP_SCAN_OFFSET], 2);
        if (!i) {
            body[PTP_BLE_SCAN + 2] = batch->count;
            body[PTP_BLE_SCAN + 3] = report.bytes[PTP_BUTTON_OFFSET];
        }
    }
    return n;
}

int ptp_ble_set(struct ptp_ble_features *f, uint8_t id, uint8_t value) {
    if (id == PTP_BLE_MODE) {
        f->mode = value == 3 ? 3 : 0;
    } else if (id == PTP_BLE_SWITCHES && value <= 3) {
        f->switches = value;
    } else {
        return -EINVAL;
    }
    return 0;
}

bool ptp_ble_enabled(const struct ptp_ble_features *f) {
    return f->mode == 3 && (f->switches & 1);
}
