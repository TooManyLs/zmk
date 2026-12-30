/* SPDX-License-Identifier: MIT */
#include "ptp_contacts.h"

static uint8_t allocate_id(const struct ptp_contacts *old, struct ptp_contacts *next) {
    for (;;) {
        next->last_id = next->last_id % 63 + 1;
        bool in_use = false;
        for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
            if (old->slots[i].id == next->last_id || next->slots[i].id == next->last_id) {
                in_use = true;
                break;
            }
        }
        if (!in_use) {
            return next->last_id;
        }
    }
}

static void down(struct ptp_batch *batch, const struct ptp_frame *frame, int i, uint8_t id) {
    struct ptp_contact c = {.tag = frame->slot[i].tag,
                            .x = frame->slot[i].x,
                            .y = frame->slot[i].y,
                            .id = id,
                            .confident = (frame->confidence & (1U << i)) != 0};
    batch->next.slots[i] = c;
    batch->next.active |= 1U << i;
    batch->tips |= 1U << batch->count;
    batch->records[batch->count++] = c;
}

void ptp_contacts_plan(const struct ptp_contacts *old, const struct ptp_frame *frame,
                       struct ptp_batch *batch) {
    *batch = (struct ptp_batch){0};
    struct ptp_contacts *next = &batch->next;
    next->last_id = old->last_id;
    next->capture = frame->capture;
    uint32_t delta = frame->capture - old->capture;
    next->scan = old->active ? (uint16_t)(old->scan + (delta ? delta : 1)) : 0;
    uint8_t active = frame->state == PTP_FRAME_STATE_LIVE ? frame->active : 0;

    /* Every old identity gets exactly one record, even on immediate slot reuse. */
    for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
        const struct ptp_contact *c = &old->slots[i];
        if (!c->id) {
            continue;
        }
        if ((active & (1U << i)) && frame->slot[i].tag == c->tag) {
            down(batch, frame, i, c->id);
        } else {
            batch->records[batch->count++] = *c;
        }
    }
    for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
        if (!(active & (1U << i)) || next->slots[i].id) {
            continue;
        }
        if (batch->count == PTP_FRAME_SLOTS) {
            next->deferred |= 1U << i;
        } else {
            down(batch, frame, i, allocate_id(old, next));
        }
    }
}
