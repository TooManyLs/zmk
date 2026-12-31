/* SPDX-License-Identifier: MIT */
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zmk/endpoints.h>
#include <zmk/ptp_ble.h>
#include <zmk/split/bluetooth/ptp_central.h>

#include "ptp_ble_report.h"
#include "ptp_stream.h"

LOG_MODULE_REGISTER(ptp_ble, LOG_LEVEL_INF);

static const uint8_t certificate[] = {
#include "ptp_certification.inc"
};
BUILD_ASSERT(sizeof(certificate) == 256);

struct peer {
    struct bt_conn *conn;
    struct ptp_ble_features features;
    struct ptp_ble_packet last;
    uint32_t revision;
    uint16_t reads, writes;
    bool suspended, failed;
};

/* A slot is valid from connected to disconnected. The worker takes its own
 * reference before leaving the lock. Never retain a profile across reconnect. */
static struct peer peers[CONFIG_BT_MAX_CONN];
static const struct bt_gatt_attr *input_attr;
static struct k_spinlock lock;
static atomic_t epoch;
K_SEM_DEFINE(wake, 0, 1);
K_SEM_DEFINE(completed, 0, 2);
static atomic_t transfer;

struct sample {
    struct ptp_frame frame;
    uint32_t received;
};

static struct sample queue[8];
static uint8_t head, count;
static bool accepting;
static uint32_t merged, overflows, sent, errors, expired;

void zmk_ptp_ble_init(const struct bt_gatt_attr *input) {
    input_attr = input;
    k_sem_give(&wake);
}

static void connected(struct bt_conn *conn, uint8_t err) {
    struct bt_conn_info info;
    if (err || bt_conn_get_info(conn, &info) || info.role != BT_CONN_ROLE_PERIPHERAL) {
        return;
    }
    struct peer *p = &peers[bt_conn_index(conn)];
    k_spinlock_key_t key = k_spin_lock(&lock);
    *p = (struct peer){.conn = bt_conn_ref(conn), .features = PTP_BLE_DEFAULTS};
    k_spin_unlock(&lock, key);
    k_sem_give(&wake);
}

static void disconnected(struct bt_conn *conn, uint8_t reason) {
    struct peer *p = &peers[bt_conn_index(conn)];
    k_spinlock_key_t key = k_spin_lock(&lock);
    bool owned = p->conn == conn;
    if (owned) {
        *p = (struct peer){0};
    }
    k_spin_unlock(&lock, key);
    if (owned) {
        bt_conn_unref(conn);
        k_sem_give(&wake);
    }
}

BT_CONN_CB_DEFINE(ptp_host_callbacks) = {
    .connected = connected,
    .disconnected = disconnected,
};

ssize_t zmk_ptp_ble_read(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf,
                         uint16_t len, uint16_t offset) {
    uint8_t id = *(const uint8_t *)attr->user_data;
    k_spinlock_key_t key = k_spin_lock(&lock);
    struct peer *slot = &peers[bt_conn_index(conn)];
    if (slot->conn == conn && !offset && id != PTP_BLE_TOUCH) {
        slot->reads |= BIT(id);
    }
    struct peer p = *slot;
    k_spin_unlock(&lock, key);
    if (p.conn != conn) {
        return BT_GATT_ERR(BT_ATT_ERR_UNLIKELY);
    }
    uint8_t value;
    switch (id) {
    case PTP_BLE_MODE:
        value = p.features.mode;
        break;
    case PTP_BLE_SWITCHES:
        value = p.features.switches;
        break;
    case PTP_BLE_CAPABILITIES:
        value = PTP_CONTACTS; /* Match USB clickpad, Button 1 always released. */
        break;
    case PTP_BLE_CERTIFICATE:
        if (!offset) {
            LOG_INF("[PTP] BLE certificate read on connection %u", bt_conn_index(conn));
        }
        return bt_gatt_attr_read(conn, attr, buf, len, offset, certificate, sizeof(certificate));
    case PTP_BLE_TOUCH:
        return bt_gatt_attr_read(conn, attr, buf, len, offset, p.last.body, sizeof(p.last.body));
    default:
        return BT_GATT_ERR(BT_ATT_ERR_READ_NOT_PERMITTED);
    }
    return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

ssize_t zmk_ptp_ble_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          const void *buf, uint16_t len, uint16_t offset, uint8_t flags) {
    uint8_t id = *(const uint8_t *)attr->user_data;
    if (id != PTP_BLE_MODE && id != PTP_BLE_SWITCHES) {
        return BT_GATT_ERR(BT_ATT_ERR_WRITE_NOT_PERMITTED);
    }
    if (offset) {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
    }
    if (len != 1 || (flags & BT_GATT_WRITE_FLAG_PREPARE)) {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
    }
    struct peer *p = &peers[bt_conn_index(conn)];
    k_spinlock_key_t key = k_spin_lock(&lock);
    bool enabled = ptp_ble_enabled(&p->features);
    if (p->conn != conn || ptp_ble_set(&p->features, id, *(const uint8_t *)buf)) {
        k_spin_unlock(&lock, key);
        return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
    }
    p->writes |= BIT(id);
    if (enabled != ptp_ble_enabled(&p->features)) {
        p->revision++;
    }
    k_spin_unlock(&lock, key);
    LOG_INF("[PTP] BLE feature %u = %u", id, *(const uint8_t *)buf);
    k_sem_give(&wake);
    return len;
}

void zmk_ptp_ble_suspend(struct bt_conn *conn, bool suspended) {
    struct peer *p = &peers[bt_conn_index(conn)];
    k_spinlock_key_t key = k_spin_lock(&lock);
    if (p->conn == conn && p->suspended != suspended) {
        p->suspended = suspended;
        p->revision++;
    }
    k_spin_unlock(&lock, key);
    k_sem_give(&wake);
}

ssize_t zmk_ptp_ble_ccc(struct bt_conn *conn, const struct bt_gatt_attr *attr, uint16_t value) {
    if (value && value != BT_GATT_CCC_NOTIFY) {
        return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
    }
    if (!value) {
        k_spinlock_key_t key = k_spin_lock(&lock);
        peers[bt_conn_index(conn)].revision++;
        k_spin_unlock(&lock, key);
    }
    LOG_INF("[PTP] BLE subscription %u on connection %u", value, bt_conn_index(conn));
    k_sem_give(&wake);
    return sizeof(value);
}

void zmk_ptp_ble_cancel(void) {
    k_spinlock_key_t key = k_spin_lock(&lock);
    atomic_inc(&epoch);
    count = 0;
    k_spin_unlock(&lock, key);
    k_sem_give(&wake);
}

void zmk_ptp_ble_route_changed(void) {
    k_spinlock_key_t key = k_spin_lock(&lock);
    accepting = false;
    k_spin_unlock(&lock, key);
    zmk_ptp_ble_cancel();
}

static bool motion_only(const struct ptp_frame *a, const struct ptp_frame *b) {
    if (!a->active || a->active != b->active || a->confidence != b->confidence ||
        a->token != b->token) {
        return false;
    }
    for (int i = 0; i < PTP_FRAME_SLOTS; i++) {
        if (a->slot[i].tag != b->slot[i].tag) {
            return false;
        }
    }
    return true;
}

int zmk_ptp_ble_submit(const struct ptp_frame *frame) {
    int err = 0;
    k_spinlock_key_t key = k_spin_lock(&lock);
    if (accepting) {
        unsigned int tail = (head + count) % ARRAY_SIZE(queue);
        unsigned int last = (tail + ARRAY_SIZE(queue) - 1) % ARRAY_SIZE(queue);
        if (count && motion_only(&queue[last].frame, frame)) {
            tail = last;
            merged++;
        } else if (count == ARRAY_SIZE(queue)) {
            overflows++;
            err = -ENOSPC;
        } else {
            count++;
        }
        if (!err) {
            queue[tail] = (struct sample){.frame = *frame, .received = k_uptime_get_32()};
        }
    }
    k_spin_unlock(&lock, key);
    k_sem_give(&wake);
    return err;
}

static bool available(struct bt_conn *conn) {
    return bt_conn_get_security(conn) >= BT_SECURITY_L2 &&
           bt_gatt_is_subscribed(conn, input_attr, BT_GATT_CCC_NOTIFY);
}

static bool selected(struct bt_conn *conn) {
    struct zmk_endpoint_instance route = zmk_endpoint_get_selected();
    int index = zmk_ble_profile_index(bt_conn_get_dst(conn));
    return index >= 0 && route.transport == ZMK_TRANSPORT_BLE && route.ble.profile_index == index;
}

static void notify_done(struct bt_conn *conn, void *user_data) {
    if (POINTER_TO_UINT(user_data) == (uint32_t)atomic_get(&transfer)) {
        k_sem_give(&completed);
    }
}

/* Only the worker changes the committed contact table. Keep the old host
 * referenced for a final lift even after the active profile changes. */
struct output {
    struct bt_conn *conn;
    struct ptp_contacts host;
    uint32_t rx, revision;
    atomic_val_t epoch;
};

static struct output outputs[CONFIG_BT_MAX_CONN];

static int deliver(struct output *out, const struct ptp_frame *frame, uint32_t rx, bool release) {
    struct ptp_batch batch;
    struct ptp_ble_packet packets[PTP_BLE_PACKETS];
    ptp_contacts_plan(&out->host, frame, &batch);
    int total = ptp_ble_pack(&batch, packets);
    if (total <= 0) {
        return total;
    }
    struct bt_conn *conn = out->conn;
    struct peer *p = &peers[bt_conn_index(conn)];
    uint32_t ticket = (uint32_t)atomic_inc(&transfer) + 1U;
    k_sem_reset(&completed);
    uint32_t started = k_uptime_get_32();
    int pending = 0;
    for (int i = 0; i < total; i++) {
        /* Reserve one of the three TX buffers for keyboard traffic. */
        if (pending == 2) {
            uint32_t elapsed = k_uptime_get_32() - started;
            if (elapsed >= 100 || k_sem_take(&completed, K_MSEC(100 - elapsed))) {
                return -ETIMEDOUT;
            }
            pending--;
        }
        struct bt_gatt_notify_params params = {
            .attr = input_attr, .data = packets[i].body, .len = sizeof(packets[i].body),
            .func = notify_done, .user_data = UINT_TO_POINTER(ticket),
        };
        /* Once the first packet is submitted, finish on this same connection. */
        for (;;) {
            k_spinlock_key_t key = k_spin_lock(&lock);
            bool ready = p->conn == conn && !p->failed && !p->suspended;
            bool valid = p->revision == out->revision && out->epoch == atomic_get(&epoch);
            k_spin_unlock(&lock, key);
            if (!ready || !available(conn) || (!i && !release && (!valid || !selected(conn)))) {
                return i ? -EIO : -ECANCELED;
            }
            int err = bt_gatt_notify_cb(conn, &params);
            if (!err) {
                pending++;
                break;
            }
            if (k_uptime_get_32() - started >= PTP_QUEUE_LIMIT_MS ||
                (err != -EAGAIN && err != -ENOMEM)) {
                return i ? -EIO : err;
            }
            k_msleep(2);
        }
    }
    for (int i = 0; i < pending; i++) {
        uint32_t elapsed = k_uptime_get_32() - started;
        if (elapsed >= 100 || k_sem_take(&completed, K_MSEC(100 - elapsed))) {
            return -ETIMEDOUT;
        }
    }
    k_spinlock_key_t key = k_spin_lock(&lock);
    if (p->conn == conn) {
        p->last = batch.next.active ? packets[total - 1] : (struct ptp_ble_packet){0};
    }
    k_spin_unlock(&lock, key);
    out->host = batch.next;
    out->rx = rx;
    sent += total;
    return 0;
}

static void failed(struct output *out, int err) {
    if (err == -ECANCELED) {
        return;
    }
    errors++;
    LOG_WRN("[PTP] BLE send failed %d", err);
    if (err == -ETIMEDOUT || err == -EIO) {
        /* Do not continue a possibly half-delivered hybrid frame. */
        struct peer *p = &peers[bt_conn_index(out->conn)];
        k_spinlock_key_t key = k_spin_lock(&lock);
        if (p->conn == out->conn) {
            p->failed = true;
        }
        k_spin_unlock(&lock, key);
    }
    k_msleep(5);
}

static struct output *select_output(void) {
    struct output *next = NULL;
    for (size_t i = 0; i < ARRAY_SIZE(peers); i++) {
        struct output *out = &outputs[i];
        k_spinlock_key_t key = k_spin_lock(&lock);
        struct peer p = peers[i];
        if (p.conn && !out->conn) {
            out->conn = bt_conn_ref(p.conn);
        }
        k_spin_unlock(&lock, key);
        if (!p.conn || out->conn != p.conn) {
            if (out->conn) {
                bt_conn_unref(out->conn);
                *out = (struct output){0};
            }
            continue;
        }
        if (p.suspended || p.failed || !available(p.conn)) {
            continue;
        }
        bool active = selected(p.conn) && ptp_ble_enabled(&p.features);
        if (out->host.active && (!active || out->epoch != atomic_get(&epoch) ||
                                 out->revision != p.revision)) {
            uint32_t now = k_uptime_get_32();
            struct ptp_frame up = {.state = PTP_FRAME_STATE_CLEAR,
                                   .capture = out->host.capture + MAX(1U, (now - out->rx) * 10U)};
            int err = deliver(out, &up, now, true);
            if (err) {
                failed(out, err);
                continue;
            }
        }
        if (active) {
            out->revision = p.revision;
            next = out;
        }
    }
    return next;
}

static void worker(void *a, void *b, void *c) {
    struct output *current = NULL;
    uint32_t revision = 0;
    int64_t next_log = 0;
    while (!input_attr) {
        k_sem_take(&wake, K_FOREVER);
    }
    for (;;) {
        atomic_val_t before = atomic_get(&epoch);
        struct output *out = select_output();
        k_spinlock_key_t key = k_spin_lock(&lock);
        /* A cancellation during selection must be drained before a fresh
         * clear or live frame can replace the old committed table. */
        if (before != atomic_get(&epoch)) {
            k_spin_unlock(&lock, key);
            continue;
        }
        bool rearm = out != current || (out && (!accepting || out->revision != revision));
        if (rearm) {
            current = out;
            revision = out ? out->revision : 0;
            accepting = out != NULL;
            count = 0;
        }
        struct sample item;
        uint32_t merged_count = merged, overflow_count = overflows;
        bool have = out && count && !rearm;
        if (have) {
            item = queue[head];
            head = (head + 1) % ARRAY_SIZE(queue);
            count--;
            out->epoch = atomic_get(&epoch);
        }
        k_spin_unlock(&lock, key);

        if (rearm && out) {
            LOG_INF("[PTP] BLE profile %d MTU %u", zmk_ble_profile_index(bt_conn_get_dst(out->conn)),
                    bt_gatt_get_mtu(out->conn));
            zmk_split_bt_ptp_central_resync();
            continue;
        }
        if (out && k_uptime_get() >= next_log) {
            LOG_INF("[PTP] BLE packets %u merged %u overflow %u expired %u errors %u",
                    sent, merged_count, overflow_count, expired, errors);
            key = k_spin_lock(&lock);
            struct peer p = peers[bt_conn_index(out->conn)];
            k_spin_unlock(&lock, key);
            LOG_INF("[PTP] BLE clickpad body %u caps 0x%02x reads 0x%03x writes 0x%03x mode %u switches %u",
                    PTP_BLE_BYTES, PTP_CONTACTS, p.reads, p.writes, p.features.mode, p.features.switches);
            next_log = k_uptime_get() + 5000;
        }
        if (!have) {
            k_sem_take(&wake, K_MSEC(25));
            continue;
        }
        if (k_uptime_get_32() - item.received > PTP_QUEUE_LIMIT_MS) {
            expired++;
            zmk_split_bt_ptp_central_resync();
            continue;
        }
        int err = deliver(out, &item.frame, item.received, false);
        if (err) {
            failed(out, err);
            zmk_split_bt_ptp_central_resync();
        }
    }
}

K_THREAD_DEFINE(ptp_ble_sink, 2048, worker, NULL, NULL, NULL, K_PRIO_PREEMPT(7), 0, 0);
