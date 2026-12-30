/* SPDX-License-Identifier: MIT */
#include "ptp_stream.h"

bool ptp_stream_expired(const struct ptp_stream *stream, uint32_t now) {
    return stream->live && now - stream->last_rx >= PTP_LIVE_TIMEOUT_MS;
}

/* Called after wire validation. Only an accepted snapshot can refresh the clock. */
enum ptp_result ptp_stream_receive(struct ptp_stream *s, const struct ptp_frame *f,
                                   uint32_t now, uint16_t x_max, uint16_t y_max) {
    if (!s->token || s->token != f->token) {
        return PTP_OLD_TOKEN;
    }
    if (ptp_stream_expired(s, now)) {
        return PTP_EXPIRED;
    }
    if (!s->started) {
        if (f->seq != 0) {
            return PTP_GAP;
        }
    } else {
        uint16_t distance = f->seq - s->seq;
        if (!distance || distance > 0x8000U) {
            return PTP_LATE;
        }
        if (distance != 1) {
            return PTP_GAP;
        }
    }
    if (s->live && f->state == PTP_FRAME_STATE_LIVE) {
        uint32_t delta = f->capture - s->capture;
        if (!delta || delta >= 0x80000000U) {
            return PTP_INVALID;
        }
    }
    for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
        if (f->slot[i].x > x_max || f->slot[i].y > y_max) {
            return PTP_INVALID;
        }
    }
    s->started = true;
    s->seq = f->seq;
    s->capture = f->capture;
    s->last_rx = now;
    if (f->state == PTP_FRAME_STATE_CLEAR) {
        s->armed = true;
    } else if (f->state != PTP_FRAME_STATE_LIVE) {
        s->armed = false;
    }
    s->live = s->armed && f->state == PTP_FRAME_STATE_LIVE;
    return s->armed ? PTP_ACCEPT : PTP_WAIT_CLEAR;
}
