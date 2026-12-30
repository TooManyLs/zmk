/* SPDX-License-Identifier: MIT */

#pragma once

#include <stddef.h>
#include <stdint.h>

enum {
    PTP_INPUT_MODE_ID = 4,
    PTP_TOUCH_ID = 5,
    PTP_SWITCHES_ID = 6,
    PTP_CAPABILITIES_ID = 7,
    PTP_CERTIFICATION_ID = 8,
    PTP_CONTACTS = 5,
    PTP_FINGER_BYTES = 6,
    PTP_SCAN_OFFSET = 1 + PTP_CONTACTS * PTP_FINGER_BYTES,
    PTP_COUNT_OFFSET = PTP_SCAN_OFFSET + 2,
    PTP_BUTTON_OFFSET = PTP_COUNT_OFFSET + 1,
    PTP_USB_REPORT_BYTES = PTP_BUTTON_OFFSET + 1,
    PTP_CONFIDENCE = 1,
    PTP_TIP = 2,
};

/* Windows parallel format. All lengths here include the report ID. */
struct ptp_usb_report {
    uint8_t bytes[PTP_USB_REPORT_BYTES];
};

void ptp_usb_report_begin(struct ptp_usb_report *report, uint16_t scan);
int ptp_usb_report_add(struct ptp_usb_report *report, uint8_t id, uint16_t x, uint16_t y,
                       uint8_t flags);
void ptp_usb_report_lift(struct ptp_usb_report *report, uint16_t scan);

struct ptp_batch;
int ptp_usb_report_pack(struct ptp_usb_report *report, const struct ptp_batch *batch);
