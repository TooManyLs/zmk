/* SPDX-License-Identifier: MIT */

/* Standalone host test. From the ZMK repository root:
 * cc -Iapp/src/pointing app/src/pointing/ptp_frame.c \
 *    app/scripts/ptp-frame-test.c -o ptp-frame-test
 */
#include <assert.h>
#include <errno.h>
#include <string.h>

#include "ptp_frame.h"

/* Golden LIVE vector: profile 1, seq 0, token 1, capture 100,
 * slot 4 with tag 1 at (291, 564), previous cycle 8 ms. */
static const uint8_t golden[PTP_FRAME_BYTES] = {
    [0] = 0x01, [1] = 0x01,
    [4] = 0x01,
    [8] = 0x64,
    [12] = 0x10, [13] = 0x01, [14] = 0x10, [15] = 0x08,
    [40] = 0x01, [41] = 0x00, [42] = 0x23, [43] = 0x01, [44] = 0x34, [45] = 0x02,
};

int main(void)
{
    struct ptp_frame frame = {0};
    frame.version = PTP_FRAME_VERSION;
    frame.profile = 1;
    frame.token = 1;
    frame.capture = 100;
    frame.active = 0x10;
    frame.state = PTP_FRAME_STATE_LIVE;
    frame.confidence = 0x10;
    frame.previous_cycle_ms = 8;
    frame.slot[4].tag = 1;
    frame.slot[4].x = 291;
    frame.slot[4].y = 564;

    uint8_t encoded[PTP_FRAME_BYTES];
    assert(ptp_frame_encode(&frame, encoded) == 0);
    assert(memcmp(encoded, golden, sizeof(golden)) == 0);

    struct ptp_frame decoded;
    assert(ptp_frame_decode(golden, 1, &decoded) == 0);
    assert(decoded.seq == 0 && decoded.token == 1 && decoded.capture == 100);
    assert(decoded.active == 0x10 && decoded.state == PTP_FRAME_STATE_LIVE);
    assert(decoded.confidence == 0x10 && decoded.previous_cycle_ms == 8);
    assert(decoded.slot[4].tag == 1 && decoded.slot[4].x == 291 && decoded.slot[4].y == 564);
    assert(decoded.slot[0].tag == 0 && decoded.slot[3].y == 0);

    uint8_t reencoded[PTP_FRAME_BYTES];
    assert(ptp_frame_encode(&decoded, reencoded) == 0);
    assert(memcmp(reencoded, golden, sizeof(golden)) == 0);

    /* Profile mismatch and profile match. */
    uint8_t bad[PTP_FRAME_BYTES];
    memcpy(bad, golden, sizeof(bad));
    bad[1] = 2;
    assert(ptp_frame_decode(bad, 1, &decoded) == -EINVAL);
    assert(ptp_frame_decode(bad, 2, &decoded) == 0);

    /* Unknown version, unknown state, reserved bits. */
    memcpy(bad, golden, sizeof(bad));
    bad[0] = 2;
    assert(ptp_frame_decode(bad, 1, &decoded) == -EINVAL);
    memcpy(bad, golden, sizeof(bad));
    bad[13] = 4;
    assert(ptp_frame_decode(bad, 1, &decoded) == -EINVAL);
    memcpy(bad, golden, sizeof(bad));
    bad[12] = 0x30;
    assert(ptp_frame_decode(bad, 1, &decoded) == -EINVAL);
    memcpy(bad, golden, sizeof(bad));
    bad[14] = 0x20;
    assert(ptp_frame_decode(bad, 1, &decoded) == -EINVAL);

    /* LIVE needs a nonempty mask and nonzero tags for active slots. */
    memcpy(bad, golden, sizeof(bad));
    bad[12] = 0x00;
    bad[14] = 0x00;
    assert(ptp_frame_decode(bad, 1, &decoded) == -EINVAL);
    memcpy(bad, golden, sizeof(bad));
    bad[40] = 0x00;
    bad[41] = 0x00;
    assert(ptp_frame_decode(bad, 1, &decoded) == -EINVAL);

    /* Non-LIVE frames carry no records or set bits. */
    memcpy(bad, golden, sizeof(bad));
    bad[13] = 0x00;
    assert(ptp_frame_decode(bad, 1, &decoded) == -EINVAL);
    memcpy(bad, golden, sizeof(bad));
    bad[12] = 0x00;
    bad[14] = 0x00;
    bad[13] = 0x02;
    for (size_t i = 16; i < PTP_FRAME_BYTES; i++) {
        bad[i] = 0x00;
    }
    assert(ptp_frame_decode(bad, 1, &decoded) == 0);

    /* Encoder rejects the same invalid frames. */
    struct ptp_frame invalid = frame;
    invalid.version = 2;
    assert(ptp_frame_encode(&invalid, encoded) == -EINVAL);
    invalid = frame;
    invalid.confidence = 0x20;
    assert(ptp_frame_encode(&invalid, encoded) == -EINVAL);
    invalid = frame;
    invalid.active = 0;
    invalid.confidence = 0;
    assert(ptp_frame_encode(&invalid, encoded) == -EINVAL);
    invalid = frame;
    invalid.slot[4].tag = 0;
    assert(ptp_frame_encode(&invalid, encoded) == -EINVAL);

    /* CLEAR frame with wrapping counters. */
    struct ptp_frame clear = {0};
    clear.version = PTP_FRAME_VERSION;
    clear.profile = 1;
    clear.seq = 65535;
    clear.token = 7;
    clear.capture = 0xffffffffU;
    clear.state = PTP_FRAME_STATE_CLEAR;
    assert(ptp_frame_encode(&clear, encoded) == 0);
    assert(encoded[2] == 0xff && encoded[3] == 0xff);
    assert(encoded[8] == 0xff && encoded[9] == 0xff);
    assert(encoded[10] == 0xff && encoded[11] == 0xff);
    assert(ptp_frame_decode(encoded, 1, &decoded) == 0);
    assert(decoded.seq == 65535 && decoded.capture == 0xffffffffU);
    assert(decoded.state == PTP_FRAME_STATE_CLEAR && decoded.active == 0);

    return 0;
}