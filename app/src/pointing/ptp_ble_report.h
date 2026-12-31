/* SPDX-License-Identifier: MIT */
#pragma once

#include "ptp_contacts.h"

#include "ptp_usb_report.h"

enum {
    PTP_BLE_MODE = PTP_INPUT_MODE_ID,
    PTP_BLE_TOUCH = PTP_TOUCH_ID,
    PTP_BLE_SWITCHES = PTP_SWITCHES_ID,
    PTP_BLE_CAPABILITIES = PTP_CAPABILITIES_ID,
    PTP_BLE_CERTIFICATE = PTP_CERTIFICATION_ID,
    PTP_BLE_SLOTS = 2,
    PTP_BLE_PACKETS = (PTP_CONTACTS + PTP_BLE_SLOTS - 1) / PTP_BLE_SLOTS,
    PTP_BLE_SCAN = PTP_BLE_SLOTS * PTP_FINGER_BYTES,
    PTP_BLE_BYTES = PTP_BLE_SCAN + 4,
};

struct ptp_ble_packet {
    uint8_t body[PTP_BLE_BYTES];
};

struct ptp_ble_features {
    uint8_t mode, switches;
};

#define PTP_BLE_DEFAULTS ((struct ptp_ble_features){.mode = 3, .switches = 3})

int ptp_ble_pack(const struct ptp_batch *batch, struct ptp_ble_packet packets[PTP_BLE_PACKETS]);
int ptp_ble_set(struct ptp_ble_features *f, uint8_t id, uint8_t value);
bool ptp_ble_enabled(const struct ptp_ble_features *f);
