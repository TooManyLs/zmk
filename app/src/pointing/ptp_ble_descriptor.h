/* SPDX-License-Identifier: MIT */
#pragma once

#include <zephyr/devicetree.h>
#include "ptp_ble_report.h"
#include "ptp_usb_descriptor.h"

#define PTP_GEOM DT_COMPAT_GET_ANY_STATUS_OKAY(zmk_ptp_usb_probe)
#define PTP_BLE_FINGER PTP_FINGER(DT_PROP(PTP_GEOM, x_max), DT_PROP(PTP_GEOM, y_max), \
                                  DT_PROP(PTP_GEOM, width), DT_PROP(PTP_GEOM, height))

/* Match the working USB clickpad collections, with two fingers per
 * notification. The five-contact maximum is in the capabilities feature. */
static const uint8_t ptp_hog_map[] = {
#include <zmk/hid_report_desc.inc>
    PTP_TOUCH_BEGIN,
    PTP_BLE_FINGER,
    PTP_BLE_FINGER,
    PTP_SCAN_AND_COUNT,
    PTP_BUTTON,
    PTP_TOUCH_END,
    PTP_CONFIGURATION,
};

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(zmk_ptp_usb_probe) == 1);
BUILD_ASSERT(PTP_BLE_SLOTS == 2);
BUILD_ASSERT(sizeof(ptp_hog_map) == sizeof(zmk_hid_report_desc) + 266);
BUILD_ASSERT(sizeof(ptp_hog_map) <= 512, "Bluetooth HID Report Map exceeds 512 bytes");
BUILD_ASSERT(sizeof(struct ptp_ble_packet) == 16);
