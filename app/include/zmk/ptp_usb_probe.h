/* SPDX-License-Identifier: MIT */

#pragma once

#include <zephyr/usb/usb_device.h>

struct ptp_frame;

int zmk_ptp_usb_probe_init(void);
void zmk_ptp_usb_probe_bus_status(enum usb_dc_status_code status);
void zmk_ptp_usb_probe_split_begin(void);
void zmk_ptp_usb_probe_split_end(void);
void zmk_ptp_usb_probe_submit_frame(const struct ptp_frame *frame);
