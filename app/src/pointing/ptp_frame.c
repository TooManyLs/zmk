/* SPDX-License-Identifier: MIT */

#include <errno.h>

#include "ptp_frame.h"

#define PTP_ACTIVE_MASK 0x1FU

static void put_u16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)(value & 0xff);
    out[1] = (uint8_t)(value >> 8);
}

static void put_u32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value & 0xff);
    out[1] = (uint8_t)((value >> 8) & 0xff);
    out[2] = (uint8_t)((value >> 16) & 0xff);
    out[3] = (uint8_t)(value >> 24);
}

static uint16_t get_u16(const uint8_t *in)
{
    return (uint16_t)((uint16_t)in[0] | ((uint16_t)in[1] << 8));
}

static uint32_t get_u32(const uint8_t *in)
{
    return (uint32_t)in[0] | ((uint32_t)in[1] << 8) | ((uint32_t)in[2] << 16) |
           ((uint32_t)in[3] << 24);
}

static int frame_valid(const struct ptp_frame *frame)
{
    if (frame->version != PTP_FRAME_VERSION) {
        return -EINVAL;
    }
    if (frame->state > PTP_FRAME_STATE_FAULT) {
        return -EINVAL;
    }
    if (frame->active & ~PTP_ACTIVE_MASK) {
        return -EINVAL;
    }
    if (frame->confidence & ~frame->active) {
        return -EINVAL;
    }

    if (frame->state == PTP_FRAME_STATE_LIVE) {
        if (frame->active == 0) {
            return -EINVAL;
        }
        for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
            if (frame->active & (1U << i)) {
                if (!frame->slot[i].tag) {
                    return -EINVAL;
                }
            } else if (frame->slot[i].tag || frame->slot[i].x || frame->slot[i].y) {
                return -EINVAL;
            }
        }
    } else {
        if (frame->active != 0 || frame->confidence != 0) {
            return -EINVAL;
        }
        for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
            if (frame->slot[i].tag != 0 || frame->slot[i].x != 0 || frame->slot[i].y != 0) {
                return -EINVAL;
            }
        }
    }

    return 0;
}

int ptp_frame_encode(const struct ptp_frame *frame, uint8_t out[PTP_FRAME_BYTES])
{
    int ret = frame_valid(frame);
    if (ret) {
        return ret;
    }

    out[0] = frame->version;
    out[1] = frame->profile;
    put_u16(&out[2], frame->seq);
    put_u32(&out[4], frame->token);
    put_u32(&out[8], frame->capture);
    out[12] = frame->active;
    out[13] = frame->state;
    out[14] = frame->confidence;
    out[15] = frame->previous_cycle_ms;
    for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
        put_u16(&out[16 + i * 6], frame->slot[i].tag);
        put_u16(&out[18 + i * 6], frame->slot[i].x);
        put_u16(&out[20 + i * 6], frame->slot[i].y);
    }

    return 0;
}

int ptp_frame_decode(const uint8_t in[PTP_FRAME_BYTES], uint8_t expected_profile,
                     struct ptp_frame *out)
{
    if (in[0] != PTP_FRAME_VERSION) {
        return -EINVAL;
    }
    if (in[1] != expected_profile) {
        return -EINVAL;
    }
    if (in[13] > PTP_FRAME_STATE_FAULT) {
        return -EINVAL;
    }
    if (in[12] & ~PTP_ACTIVE_MASK) {
        return -EINVAL;
    }
    if (in[14] & ~PTP_ACTIVE_MASK) {
        return -EINVAL;
    }

    struct ptp_frame frame;
    frame.version = in[0];
    frame.profile = in[1];
    frame.seq = get_u16(&in[2]);
    frame.token = get_u32(&in[4]);
    frame.capture = get_u32(&in[8]);
    frame.active = in[12];
    frame.state = in[13];
    frame.confidence = in[14];
    frame.previous_cycle_ms = in[15];
    for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
        frame.slot[i].tag = get_u16(&in[16 + i * 6]);
        frame.slot[i].x = get_u16(&in[18 + i * 6]);
        frame.slot[i].y = get_u16(&in[20 + i * 6]);
    }

    int ret = frame_valid(&frame);
    if (ret) {
        return ret;
    }

    *out = frame;
    return 0;
}