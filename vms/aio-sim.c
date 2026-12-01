/*
 * Virtual-time completion of block requests. See aio-sim.h.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/thread.h"
#include "qemu/atomic.h"
#include "hw/core/cpu.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "block/aio-wait.h"
#include "vms/aio-sim.h"

/* Settings come from VMS_AIO_MODEL, for example "seed=1,base-ns=100000". */
typedef struct VmsAioModel {
    uint64_t seed;
    uint64_t base_ns;
    uint64_t per_kib_ns;
    uint64_t jitter_ns;
} VmsAioModel;

typedef struct Entry {
    void *acb;
    void (*complete)(void *acb);
    int64_t deadline;
    uint64_t seq;
    bool ready;
} Entry;

static VmsAioModel settings;
static VmsAioModel *model;
static FILE *trace;
static GOnce once = G_ONCE_INIT;
static gpointer init_once(gpointer unused);
static QemuMutex lock;
static GHashTable *table;
static GList *queue;
static QEMUTimer *timer;
static uint64_t next_seq;

static uint64_t mix(uint64_t x)
{
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}

static gint entry_cmp(gconstpointer a, gconstpointer b)
{
    const Entry *x = a, *y = b;

    if (x->deadline != y->deadline) {
        return x->deadline < y->deadline ? -1 : 1;
    }
    return x->seq < y->seq ? -1 : 1;
}

/* Caller holds the lock. */
static void arm_locked(void)
{
    if (queue) {
        timer_mod(timer, ((Entry *)queue->data)->deadline);
    }
}

/*
 * Completes the first entry whose deadline is at or before limit. The entry
 * leaves the queue under the lock before the wait, so two callers never
 * complete the same request. The wait is required: a request the host has not
 * finished must not complete early, or the guest would see host timing.
 */
static bool release_one(int64_t limit)
{
    Entry *e;
    bool waited;

    qemu_mutex_lock(&lock);
    e = queue ? queue->data : NULL;
    if (!e || e->deadline > limit) {
        arm_locked();
        qemu_mutex_unlock(&lock);
        return false;
    }
    queue = g_list_remove(queue, e);
    qemu_mutex_unlock(&lock);

    waited = !qatomic_load_acquire(&e->ready);
    AIO_WAIT_WHILE_UNLOCKED(NULL, !qatomic_load_acquire(&e->ready));

    qemu_mutex_lock(&lock);
    g_hash_table_remove(table, e->acb);
    qemu_mutex_unlock(&lock);

    if (trace) {
        fprintf(trace, "release seq=%" PRIu64 " now=%" PRId64 " cpu=%d waited=%d\n", e->seq,
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), current_cpu != NULL, waited);
        fflush(trace);
    }
    e->complete(e->acb);
    g_free(e);
    return true;
}

static void fire(void *opaque)
{
    while (release_one(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL))) {
    }
}

void vms_aio_submit(void *acb, int64_t bytes)
{
    Entry *e;
    uint64_t lat;

    g_once(&once, init_once, NULL);
    if (!model) {
        return;
    }
    e = g_new0(Entry, 1);
    qemu_mutex_lock(&lock);
    e->acb = acb;
    e->seq = next_seq++;
    lat = model->base_ns + model->per_kib_ns * (uint64_t)(bytes >> 10);
    if (model->jitter_ns) {
        lat += mix(model->seed ^ mix(e->seq)) % model->jitter_ns;
    }
    e->deadline = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + lat;
    if (trace) {
        fprintf(trace, "submit seq=%" PRIu64 " bytes=%" PRId64 " now=%" PRId64 " deadline=%" PRId64 "\n",
                e->seq, bytes, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), e->deadline);
    }
    g_hash_table_insert(table, acb, e);
    queue = g_list_insert_sorted(queue, e, entry_cmp);
    arm_locked();
    qemu_mutex_unlock(&lock);
}

bool vms_aio_hold(void *acb, void (*complete)(void *acb))
{
    Entry *e;

    g_once(&once, init_once, NULL);
    if (!model) {
        return false;
    }
    qemu_mutex_lock(&lock);
    e = g_hash_table_lookup(table, acb);
    if (!e || e->ready) {
        qemu_mutex_unlock(&lock);
        return false;
    }
    e->complete = complete;
    qemu_mutex_unlock(&lock);
    qatomic_store_release(&e->ready, true);
    aio_wait_kick();
    return true;
}

void vms_aio_drain(void)
{
    g_once(&once, init_once, NULL);
    if (!model) {
        return;
    }
    while (release_one(INT64_MAX)) {
    }
}

static void parse_settings(const char *text)
{
    g_auto(GStrv) parts = g_strsplit(text, ",", -1);

    for (char **p = parts; *p; p++) {
        g_auto(GStrv) kv = g_strsplit(*p, "=", 2);
        uint64_t v;

        if (!kv[0] || !kv[1] || qemu_strtou64(kv[1], NULL, 0, &v)) {
            error_report("vms: bad VMS_AIO_MODEL item '%s'", *p);
            exit(1);
        }
        if (!strcmp(kv[0], "seed")) {
            settings.seed = v;
        } else if (!strcmp(kv[0], "base-ns")) {
            settings.base_ns = v;
        } else if (!strcmp(kv[0], "per-kib-ns")) {
            settings.per_kib_ns = v;
        } else if (!strcmp(kv[0], "jitter-ns")) {
            settings.jitter_ns = v;
        } else {
            error_report("vms: unknown VMS_AIO_MODEL key '%s'", kv[0]);
            exit(1);
        }
    }
}

static gpointer init_once(gpointer unused)
{
    const char *text = getenv("VMS_AIO_MODEL");

    if (text && *text) {
        parse_settings(text);
        qemu_mutex_init(&lock);
        table = g_hash_table_new(g_direct_hash, g_direct_equal);
        timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, fire, NULL);
        if (getenv("VMS_AIO_TRACE")) {
            trace = fopen(getenv("VMS_AIO_TRACE"), "w");
        }
        model = &settings;
    }
    return NULL;
}
