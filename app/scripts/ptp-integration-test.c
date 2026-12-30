/* SPDX-License-Identifier: MIT */
/* cc -std=c11 -Iapp/src/pointing app/scripts/ptp-integration-test.c \
 *   app/src/pointing/ptp_{frame,stream,contacts,usb_report}.c -o ptp-test
 * Run with the right-half IQS5xx log as an optional argument. */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "ptp_contacts.h"
#include "ptp_stream.h"
#include "ptp_usb_report.h"

static struct ptp_frame sample(unsigned mask, unsigned tag, uint32_t capture) {
    struct ptp_frame f = {.version = 1, .profile = 1, .token = 9, .capture = capture,
                          .state = mask ? PTP_FRAME_STATE_LIVE : PTP_FRAME_STATE_CLEAR,
                          .active = mask, .confidence = mask};
    for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
        if (mask & (1U << i)) {
            f.slot[i].tag = tag;
            f.slot[i].x = 100 + i;
            f.slot[i].y = 400 + i;
        }
    }
    return f;
}

static void test_stream(void) {
    struct ptp_stream s = {.token = 9};
    struct ptp_frame f = sample(1, 1, 1);
    f.seq = 1;
    assert(ptp_stream_receive(&s, &f, 0, 1024, 1024) == PTP_GAP);
    f.seq = 0;
    assert(ptp_stream_receive(&s, &f, 1, 1024, 1024) == PTP_WAIT_CLEAR);
    assert(!s.armed && !ptp_stream_expired(&s, 90000));
    f = sample(0, 0, 2);
    f.seq = 1;
    assert(ptp_stream_receive(&s, &f, 3, 1024, 1024) == PTP_ACCEPT);
    assert(s.armed && !ptp_stream_expired(&s, 90000));
    f = sample(1, 1, UINT32_MAX - 100);
    f.seq = 2;
    assert(ptp_stream_receive(&s, &f, UINT32_MAX - 40, 1024, 1024) == PTP_ACCEPT);
    assert(ptp_stream_receive(&s, &f, 10, 1024, 1024) == PTP_LATE);
    f.token = 8;
    assert(ptp_stream_receive(&s, &f, 50, 1024, 1024) == PTP_OLD_TOKEN);
    assert(!ptp_stream_expired(&s, 58) && ptp_stream_expired(&s, 59));
    f.token = 9;
    f.seq = 3;
    f.capture = 4;
    assert(ptp_stream_receive(&s, &f, 59, 1024, 1024) == PTP_EXPIRED);
    s.seq = UINT16_MAX;
    f.seq = 0;
    assert(ptp_stream_receive(&s, &f, 2, 1024, 1024) == PTP_ACCEPT);
    f.seq = 1;
    assert(ptp_stream_receive(&s, &f, 3, 1024, 1024) == PTP_INVALID);
    f.capture = 5;
    f.slot[0].x = 1025;
    assert(ptp_stream_receive(&s, &f, 4, 1024, 1024) == PTP_INVALID);
    f.slot[0].x = 12;
    f.seq = 2;
    assert(ptp_stream_receive(&s, &f, 5, 1024, 1024) == PTP_GAP);
    f.seq = UINT16_MAX;
    assert(ptp_stream_receive(&s, &f, 6, 1024, 1024) == PTP_LATE);
    f = sample(0, 0, 6);
    f.seq = 1;
    f.state = PTP_FRAME_STATE_FAULT;
    assert(ptp_stream_receive(&s, &f, 7, 1024, 1024) == PTP_WAIT_CLEAR);
    assert(!s.live && !s.armed);
    f.state = PTP_FRAME_STATE_BLOCKED;
    f.seq++;
    assert(ptp_stream_receive(&s, &f, 8, 1024, 1024) == PTP_WAIT_CLEAR);
    f.state = PTP_FRAME_STATE_CLEAR;
    f.seq++;
    assert(ptp_stream_receive(&s, &f, 9, 1024, 1024) == PTP_ACCEPT);
    f = sample(1, 1, 10);
    f.slot[4].x = 1;
    uint8_t bytes[PTP_FRAME_BYTES];
    assert(ptp_frame_encode(&f, bytes) != 0);
}

static unsigned verify(struct ptp_contacts *host, const struct ptp_frame *f) {
    struct ptp_batch b;
    ptp_contacts_plan(host, f, &b);
    struct ptp_usb_report report;
    assert(ptp_usb_report_pack(&report, &b) == 0);
    assert(report.bytes[PTP_SCAN_OFFSET] == (uint8_t)b.next.scan);
    assert(report.bytes[PTP_SCAN_OFFSET + 1] == (uint8_t)(b.next.scan >> 8));
    unsigned lifts = 0;
    for (int j = 0; j < b.count; j++) {
        const struct ptp_contact *c = &b.records[j];
        unsigned tip = b.tips & (1U << j);
        assert(c->id && c->id <= 63);
        const uint8_t *record = &report.bytes[1 + j * PTP_FINGER_BYTES];
        assert(record[1] == c->id);
        assert(record[0] == ((tip ? PTP_TIP : 0) | (c->confident ? PTP_CONFIDENCE : 0)));
        assert((record[2] | (record[3] << 8)) == c->x);
        assert((record[4] | (record[5] << 8)) == c->y);
        lifts += !tip;
    }
    assert(report.bytes[PTP_COUNT_OFFSET] == b.count);
    for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
        const struct ptp_contact *c = &host->slots[i];
        if (!c->id) {
            continue;
        }
        int matches = 0;
        for (int j = 0; j < b.count; j++) {
            if (b.records[j].id != c->id) {
                continue;
            }
            matches++;
            if (f->slot[i].tag == c->tag) {
                assert((b.tips & (1U << j)) && b.next.slots[i].id == c->id);
                assert(b.records[j].x == f->slot[i].x && b.records[j].y == f->slot[i].y);
            } else {
                assert(!(b.tips & (1U << j)));
                assert(b.records[j].x == c->x && b.records[j].y == c->y);
                assert(b.records[j].confident == c->confident);
            }
        }
        assert(matches == 1);
    }
    assert((b.next.active | b.next.deferred) == f->active);
    *host = b.next;
    return lifts;
}

static void test_contacts(void) {
    for (unsigned a = 0; a < 32; a++) {
        for (unsigned b = 0; b < 32; b++) {
            struct ptp_contacts host = {.last_id = 62};
            struct ptp_frame f = sample(a, 1, UINT32_MAX - 5);
            f.confidence = a & 0x15;
            verify(&host, &f);
            f = sample(b, 1, 4);
            verify(&host, &f);
            if (a) {
                assert(host.scan == 10);
            }
            verify(&host, &f);
            assert(host.active == b && !host.deferred);
            f = sample(b, 2, 12);
            verify(&host, &f);
            if (b == 31) {
                assert(host.deferred == 31 && !host.active);
            }
            verify(&host, &f);
            assert(host.active == b && !host.deferred);
            f = sample(0, 0, 19);
            verify(&host, &f);
            assert(!verify(&host, &f));
        }
    }
}

static void replay(const char *path) {
    FILE *file = fopen(path, "r");
    assert(file);
    char line[512];
    unsigned n = 0, mixed = 0, clears = 0;
    struct ptp_frame f = {0};
    struct ptp_contacts host = {0};
    while (fgets(line, sizeof(line), file)) {
        const char *scan = strstr(line, "iqs5xx: Scan ");
        const char *slot = strstr(line, "iqs5xx: Slot ");
        unsigned t, state, mask, i, tag, x, y;
        if (scan && sscanf(scan, "iqs5xx: Scan %u state %u mask 0x%x", &t, &state, &mask) == 3) {
            if (n++) {
                unsigned lifts = verify(&host, &f);
                mixed += f.active && lifts;
                clears += !f.active && lifts;
            }
            f = sample(mask, 0, t);
            f.state = state;
        } else if (slot && sscanf(slot, "iqs5xx: Slot %u tag %u XY %u,%u", &i, &tag, &x, &y) == 4) {
            assert(i < PTP_FRAME_SLOTS && tag);
            f.slot[i].tag = tag;
            f.slot[i].x = x;
            f.slot[i].y = y;
        }
    }
    assert(n);
    unsigned lifts = verify(&host, &f);
    mixed += f.active && lifts;
    clears += !f.active && lifts;
    printf("%u snapshots, %u partial lifts, %u complete releases, final mask %u\n",
           n, mixed, clears, host.active);
    fclose(file);
}

int main(int argc, char **argv) {
    test_stream();
    test_contacts();
    if (argc > 1) {
        replay(argv[1]);
    }
    puts("PTP stream and all 1024 mask pairs passed");
    return 0;
}
