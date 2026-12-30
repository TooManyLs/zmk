/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define ZMK_SPLIT_BT_PTP_FRAME_LEN 46
#define ZMK_SPLIT_BT_PTP_QUEUE_DEPTH 8
#define ZMK_SPLIT_BT_PTP_COMMAND_LEN 6

struct bt_conn;
struct bt_gatt_attr;
typedef int (*zmk_split_bt_ptp_start_fn)(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                         const uint8_t *cmd, uint16_t len);
typedef void (*zmk_split_bt_ptp_stop_fn)(void);

void zmk_split_bt_ptp_set_handlers(zmk_split_bt_ptp_start_fn start, zmk_split_bt_ptp_stop_fn stop);
