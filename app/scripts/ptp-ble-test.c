/* SPDX-License-Identifier: MIT */
/* From app: cc -std=c11 -Isrc/pointing scripts/ptp-ble-test.c \
 *   src/pointing/ptp_contacts.c src/pointing/ptp_ble_report.c src/pointing/ptp_usb_report.c -o ptp-ble-test
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "ptp_ble_report.h"

static void check_packets(const struct ptp_batch *batch) {
    struct ptp_ble_packet p[PTP_BLE_PACKETS];
    int n = ptp_ble_pack(batch, p);
    assert(n == (batch->count + 1) / 2);
    for (int i = 0; i < n; i++) {
        const uint8_t *body = p[i].body;
        assert(body[14] == (i ? 0 : batch->count));
        assert((body[12] | (body[13] << 8)) == batch->next.scan);
        assert(body[15] == 0);
        for (int j = 0; j < 2; j++) {
            int k = i * 2 + j;
            const uint8_t *r = body + 6 * j;
            if (k >= batch->count) {
                assert(!memcmp(r, (uint8_t[6]){0}, 6));
                continue;
            }
            const struct ptp_contact *c = &batch->records[k];
            assert(r[1] == c->id && !(r[0] & ~3) && (r[0] & 1) == c->confident);
            assert(!!(r[0] & 2) == !!(batch->tips & (1U << k)));
            assert((r[2] | (r[3] << 8)) == c->x && (r[4] | (r[5] << 8)) == c->y);
        }
    }
}

static struct ptp_frame sample(unsigned mask, unsigned capture) {
    struct ptp_frame f = {.active = mask, .confidence = mask & 0x15, .capture = capture,
                          .state = mask ? PTP_FRAME_STATE_LIVE : PTP_FRAME_STATE_CLEAR};
    for (int i = 0; i < 5; i++) {
        if (mask & (1U << i)) {
            f.slot[i].tag = 1;
            f.slot[i].x = 291 + i;
            f.slot[i].y = 564 + i;
        }
    }
    return f;
}

int main(void) {
    struct ptp_ble_features f = PTP_BLE_DEFAULTS;
    for (int i = 0; i <= 255; i++) {
        assert(ptp_ble_set(&f, PTP_BLE_MODE, i) == 0);
        assert(ptp_ble_enabled(&f) == (i == 3));
        f = PTP_BLE_DEFAULTS;
        assert((ptp_ble_set(&f, PTP_BLE_SWITCHES, i) == 0) == (i <= 3));
        assert(ptp_ble_enabled(&f) == (i > 3 || (i & 1)));
        assert(ptp_ble_set(&f, PTP_BLE_CAPABILITIES, i) < 0);
        assert(ptp_ble_set(&f, PTP_BLE_CERTIFICATE, i) < 0);
        f = PTP_BLE_DEFAULTS;
    }

    struct ptp_frame one = sample(1, 0);
    struct ptp_batch b;
    ptp_contacts_plan(&(struct ptp_contacts){0}, &one, &b);
    b.next.scan = 100;
    struct ptp_ble_packet p[PTP_BLE_PACKETS];
    const uint8_t golden[16] = {3, 1, 0x23, 1, 0x34, 2, [12] = 100, [14] = 1};
    assert(ptp_ble_pack(&b, p) == 1 && !memcmp(p[0].body, golden, sizeof(golden)));
    b.records[0].id = 0;
    assert(ptp_ble_pack(&b, p) < 0);
    for (unsigned from = 0; from < 32; from++) {
        for (unsigned to = 0; to < 32; to++) {
            struct ptp_contacts host = {.last_id = 61};
            struct ptp_frame frames[] = {sample(from, UINT32_MAX-75), sample(to, 24),
                                         sample(to, 150), sample(0, 250)};
            for (int i = 0; i < 4; i++) {
                ptp_contacts_plan(&host, &frames[i], &b);
                check_packets(&b);
                host = b.next;
            }
            assert(!host.active);
        }
    }
    puts("PASS BLE feature settings, golden vector, 1024 contact mask pairs and lifts");
    return 0;
}
