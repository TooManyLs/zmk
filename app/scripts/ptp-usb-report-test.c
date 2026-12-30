/* SPDX-License-Identifier: MIT */

/* Standalone host test. From the ZMK repository root:
 * cc -Iapp/src/pointing app/src/pointing/ptp_usb_report.c \
 *    app/scripts/ptp-usb-report-test.c -o ptp-usb-report-test
 */
#include <assert.h>
#include <errno.h>
#include <string.h>

#include "ptp_usb_report.h"

int main(void) {
    struct ptp_usb_report report;
    const uint8_t expected[35] = {
        [0] = 5, [1] = 3, [2] = 1, [3] = 0x23, [4] = 1, [5] = 0x34, [6] = 2,
        [31] = 100, [33] = 1, [34] = 0,
    };

    ptp_usb_report_begin(&report, 100);
    assert(ptp_usb_report_add(&report, 1, 291, 564, PTP_CONFIDENCE | PTP_TIP) == 0);
    assert(memcmp(report.bytes, expected, sizeof(expected)) == 0);
    assert(ptp_usb_report_add(&report, 1, 0, 0, PTP_TIP) == -EEXIST);
    assert(ptp_usb_report_add(&report, 0, 0, 0, PTP_TIP) == -EINVAL);
    assert(ptp_usb_report_add(&report, 2, 0, 0, 4) == -EINVAL);

    for (uint8_t id = 2; id <= 4; id++) {
        assert(ptp_usb_report_add(&report, id, 100 + id, 1024, PTP_CONFIDENCE | PTP_TIP) == 0);
    }
    assert(ptp_usb_report_add(&report, 255, 0, 0, PTP_TIP) == 0);
    assert(ptp_usb_report_add(&report, 6, 0, 0, PTP_TIP) == -ENOSPC);

    struct ptp_usb_report before = report;
    ptp_usb_report_lift(&report, 0xfffe);
    for (size_t i = 1; i < PTP_SCAN_OFFSET; i += PTP_FINGER_BYTES) {
        assert(report.bytes[i] == (before.bytes[i] & ~PTP_TIP));
        assert(memcmp(&report.bytes[i + 1], &before.bytes[i + 1], 5) == 0);
    }
    assert(report.bytes[31] == 0xfe && report.bytes[32] == 0xff);
    assert(report.bytes[33] == 5 && report.bytes[34] == 0);

    ptp_usb_report_begin(&report, (uint16_t)65536U);
    for (size_t i = 1; i < sizeof(report.bytes); i++) {
        assert(report.bytes[i] == 0);
    }
    return 0;
}
