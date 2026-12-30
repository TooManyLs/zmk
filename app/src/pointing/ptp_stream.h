/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include "ptp_frame.h"

#define PTP_LIVE_TIMEOUT_MS 100U
#define PTP_QUEUE_LIMIT_MS 30U

struct ptp_stream {
    uint32_t token, last_rx, capture;
    uint16_t seq;
    bool started, armed, live;
};

enum ptp_result {
    PTP_ACCEPT, PTP_WAIT_CLEAR, PTP_OLD_TOKEN, PTP_LATE, PTP_GAP, PTP_EXPIRED, PTP_INVALID
};

bool ptp_stream_expired(const struct ptp_stream *stream, uint32_t now);
enum ptp_result ptp_stream_receive(struct ptp_stream *stream, const struct ptp_frame *frame,
                                   uint32_t now, uint16_t x_max, uint16_t y_max);
