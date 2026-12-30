/* SPDX-License-Identifier: MIT */

#pragma once

#include <zephyr/usb/usb_device.h>

int zmk_ptp_usb_probe_init(void);
void zmk_ptp_usb_probe_bus_status(enum usb_dc_status_code status);
