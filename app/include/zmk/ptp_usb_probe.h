/* SPDX-License-Identifier: MIT */

#pragma once

#include <zephyr/usb/usb_device.h>

struct ptp_frame;

int zmk_ptp_usb_probe_init(void);
void zmk_ptp_usb_probe_bus_status(enum usb_dc_status_code status);
void zmk_ptp_usb_probe_route_changed(void);
void zmk_ptp_usb_probe_split_end(void);
int zmk_ptp_usb_probe_submit_frame(const struct ptp_frame *frame);
