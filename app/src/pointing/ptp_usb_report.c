/* SPDX-License-Identifier: MIT */

#include <errno.h>
#include <string.h>

#include "ptp_contacts.h"
#include "ptp_usb_report.h"

static void put_le16(uint16_t value, uint8_t *bytes) {
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
}

void ptp_usb_report_begin(struct ptp_usb_report *report, uint16_t scan) {
    memset(report->bytes, 0, sizeof(report->bytes));
    report->bytes[0] = PTP_TOUCH_ID;
    put_le16(scan, &report->bytes[PTP_SCAN_OFFSET]);
}

int ptp_usb_report_add(struct ptp_usb_report *report, uint8_t id, uint16_t x, uint16_t y,
                       uint8_t flags) {
    uint8_t count = report->bytes[PTP_COUNT_OFFSET];

    if (id == 0 || (flags & ~(PTP_CONFIDENCE | PTP_TIP))) {
        return -EINVAL;
    }
    if (count >= PTP_CONTACTS) {
        return -ENOSPC;
    }
    for (size_t i = 0; i < count; i++) {
        if (report->bytes[2 + i * PTP_FINGER_BYTES] == id) {
            return -EEXIST;
        }
    }

    uint8_t *record = &report->bytes[1 + count * PTP_FINGER_BYTES];
    record[0] = flags;
    record[1] = id;
    put_le16(x, record + 2);
    put_le16(y, record + 4);
    report->bytes[PTP_COUNT_OFFSET] = count + 1;
    return 0;
}

void ptp_usb_report_lift(struct ptp_usb_report *report, uint16_t scan) {
    for (size_t i = 0; i < report->bytes[PTP_COUNT_OFFSET]; i++) {
        report->bytes[1 + i * PTP_FINGER_BYTES] &= ~PTP_TIP;
    }
    put_le16(scan, &report->bytes[PTP_SCAN_OFFSET]);
}

int ptp_usb_report_pack(struct ptp_usb_report *report, const struct ptp_batch *batch) {
    if (batch->count > PTP_CONTACTS) {
        return -ENOSPC;
    }
    ptp_usb_report_begin(report, batch->next.scan);
    for (int i = 0; i < batch->count; i++) {
        const struct ptp_contact *c = &batch->records[i];
        uint8_t flags = (batch->tips & (1U << i) ? PTP_TIP : 0) |
                        (c->confident ? PTP_CONFIDENCE : 0);
        int err = ptp_usb_report_add(report, c->id, c->x, c->y, flags);
        if (err) {
            return err;
        }
    }
    return 0;
}
