/* SPDX-License-Identifier: MIT */
#pragma once

#include <zephyr/bluetooth/gatt.h>

struct ptp_frame;

void zmk_ptp_ble_init(const struct bt_gatt_attr *input);
void zmk_ptp_ble_cancel(void);
void zmk_ptp_ble_route_changed(void);
int zmk_ptp_ble_submit(const struct ptp_frame *frame);
ssize_t zmk_ptp_ble_ccc(struct bt_conn *conn, const struct bt_gatt_attr *attr, uint16_t value);
void zmk_ptp_ble_suspend(struct bt_conn *conn, bool suspended);
ssize_t zmk_ptp_ble_read(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf,
                         uint16_t len, uint16_t offset);
ssize_t zmk_ptp_ble_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          const void *buf, uint16_t len, uint16_t offset, uint8_t flags);
