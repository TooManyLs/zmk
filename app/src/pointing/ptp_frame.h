/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdint.h>

/* Split-transport touchpad frame v1: exactly 46 bytes, multibyte fields
 * little-endian, no bitfields or struct casts on the wire. */

#define PTP_FRAME_BYTES 46
#define PTP_FRAME_VERSION 1
#define PTP_FRAME_SLOTS 5

enum ptp_frame_state {
    PTP_FRAME_STATE_CLEAR = 0,
    PTP_FRAME_STATE_LIVE = 1,
    PTP_FRAME_STATE_BLOCKED = 2,
    PTP_FRAME_STATE_FAULT = 3,
};

struct ptp_frame {
    uint8_t version;
    uint8_t profile;
    uint16_t seq;
    uint32_t token;
    uint32_t capture; /* 100 µs ticks, right-half clock */
    uint8_t active;   /* low five bits, hardware slot positions */
    uint8_t state;    /* enum ptp_frame_state */
    uint8_t confidence; /* subset of active */
    uint8_t previous_cycle_ms;
    struct {
        uint16_t tag;
        uint16_t x;
        uint16_t y;
    } slot[PTP_FRAME_SLOTS];
};

int ptp_frame_encode(const struct ptp_frame *frame, uint8_t out[PTP_FRAME_BYTES]);
int ptp_frame_decode(const uint8_t in[PTP_FRAME_BYTES], uint8_t expected_profile,
                     struct ptp_frame *out);