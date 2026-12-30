/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include "ptp_frame.h"

struct ptp_contact {
    uint16_t tag, x, y;
    uint8_t id;
    bool confident;
};

struct ptp_contacts {
    struct ptp_contact slots[PTP_FRAME_SLOTS];
    uint32_t capture;
    uint16_t scan;
    uint8_t last_id, active, deferred;
};

struct ptp_batch {
    struct ptp_contacts next;
    struct ptp_contact records[PTP_FRAME_SLOTS];
    uint8_t count, tips;
};

/* Build from the last completed transfer. Commit batch.next only on success. */
void ptp_contacts_plan(const struct ptp_contacts *old, const struct ptp_frame *frame,
                       struct ptp_batch *batch);
