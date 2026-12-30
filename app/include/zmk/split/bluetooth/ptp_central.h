/* SPDX-License-Identifier: MIT */

#pragma once

#include <zephyr/types.h>

struct bt_conn;

void zmk_split_bt_ptp_central_snapshot_found(struct bt_conn *conn, uint16_t value_handle);
void zmk_split_bt_ptp_central_command_found(struct bt_conn *conn, uint16_t value_handle);
void zmk_split_bt_ptp_central_disconnected(struct bt_conn *conn);
void zmk_split_bt_ptp_central_resync(void);
