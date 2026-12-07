/*
 * Virtual-time completion of block requests. See aio-sim.h.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/thread.h"
#include "qemu/atomic.h"
#include "qemu/module.h"
#include "qemu/aiocb.h"
#include "hw/core/cpu.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qemu/aio-wait.h"
#include "qom/object.h"
#include "qom/object_interfaces.h"
#include "qapi/visitor.h"
#include "hw/core/qdev.h"
#include "system/block-backend.h"
#include "block/block-io.h"
#include "block/graph-lock.h"
#include "system/dma.h"
#include "system/runstate.h"
#include "system/runstate-action.h"
#include "migration/vmstate.h"
#include "migration/qemu-file-types.h"
#include "hw/virtio/virtio.h"
#include "hw/virtio/virtio-blk.h"
#include "hw/virtio/virtio-access.h"
#include "standard-headers/linux/virtio_blk.h"
#include "vms/aio-sim.h"

/* Settings of the vms-aio-model object. */
typedef struct VmsAioModel {
    uint64_t seed;
    uint64_t base_ns;
    uint64_t per_kib_ns;
    uint64_t jitter_ns;
    uint64_t eio_read_ppm;
    uint64_t eio_write_ppm;
} VmsAioModel;

/*
 * A kept request. "acb" is set for a request of this process: the release
 * calls cb(opaque, ret) and drops the acb. "acb" is NULL for a request that
 * came in a snapshot: its host part is done, and the release does only the
 * guest-visible part of a virtio-blk completion (status byte, used element,
 * notify) from the fields below.
 */
typedef struct Entry {
    void *acb;
    BlockBackend *blk;
    void (*cb)(void *opaque, int ret);
    void *opaque;
    int ret;
    int64_t deadline;
    uint64_t seq;
    int64_t offset;
    int64_t bytes;
    int kind;
    bool fault;
    /* The fault is in fault_total: submitted before the shutdown request. */
    bool counted;
    /* The bytes at offset before this write, for a crash cut; or NULL. */
    uint8_t *undo;
    /* Submitted by a vCPU: a device request, not a debug request (HMP). */
    bool vcpu;
    bool ready;
    bool taken;
#ifdef CONFIG_VMS_TEST_HOOKS
    /* A delay timer of the test hook holds the entry. */
    bool delayed;
#endif
    VirtIODevice *vdev;
    VirtQueue *vq;
    uint32_t head;
    uint32_t in_len;
    uint64_t status_addr;
} Entry;

/*
 * Upper bound of one request latency: base-ns + per-kib-ns * the KiB of the
 * largest request + jitter-ns. It keeps every deadline far from overflow.
 */
#define MAX_LATENCY_NS (1000 * NANOSECONDS_PER_SECOND)
#define MAX_REQUEST_KIB (BDRV_REQUEST_MAX_BYTES >> 10)
#define PPM 1000000
/* Salt of the fault draw; the jitter draw does not use it. */
#define FAULT_SALT 0x6661756c74656971ULL
/* Bound of the undo bytes of all kept writes. */
#define UNDO_MAX (64 * MiB)
/* Crash file: magic, then version u32, count u32, then per write seq u64, offset u64, bytes u64 and the undo bytes. Little endian. */
#define CRASH_MAGIC "VMSCRASH"
#define CRASH_VERSION 1

/* Set once at object completion, before the guest starts; never cleared. */
static VmsAioModel *model;
static FILE *trace;
static QemuMutex lock;
static GHashTable *table;
static GList *queue;
static QEMUTimer *timer;
static uint64_t next_seq;
/* Set when the process exits (shutdown request with action poweroff). */
static bool exiting;
/* Set at the shutdown notifier, for each shutdown action; never cleared. */
static bool shut;
/* The backend inside blk_drain, set and read in the main loop thread. */
static BlockBackend *device_drain;
/* strict=on: a request the model cannot keep, or a cancel, ends QEMU. */
static bool strict;
/* crash-file: the path of the crash file; NULL when no undo is kept. */
static char *crash_file;
static uint64_t undo_total;
/*
 * Requests with a fault since the start, counted at submit. A request that
 * the guest submits after its shutdown request is not counted: its time is
 * set by the host.
 */
static uint64_t fault_total;
/* The largest slice end given to vms_aio_faults: reported counts stay valid. */
static int64_t faults_reported;
/* True while a submit runs. The overlap wait and the undo read poll the main loop. */
static bool submitting;

/*
 * The trace ends at the shutdown request, as the vms-net trace does. Between
 * the request and the stop the VM runs for a host time: an idle warp, a
 * release, a submit or the stop itself would show it. The vCPU thread sets the
 * request and the main thread clears it before the notifier sets "shut", each
 * with the BQL held, and each trace line is written with the BQL held.
 */
static bool trace_on(void)
{
    return trace && !shut && !qemu_shutdown_requested_get();
}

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

static void fire(void *opaque);

/* True when a request fails with -EIO: the seeded draw of its seq and kind. */
static bool fault_draw(uint64_t seq, int kind)
{
    uint64_t ppm = kind == VMS_AIO_READ ? model->eio_read_ppm :
                   kind == VMS_AIO_WRITE ? model->eio_write_ppm : 0;

    return ppm &&
           mix(mix(model->seed + FAULT_SALT + kind) ^ mix(seq)) % PPM < ppm;
}

/*
 * True when the kept request x and a new request of blk at offset/bytes
 * touch the same bytes and one of the two is not a read.
 */
static bool overlaps(const Entry *x, BlockBackend *blk, int64_t offset,
                     int64_t bytes, int kind)
{
    return x->blk == blk &&
           (x->kind != VMS_AIO_READ || kind != VMS_AIO_READ) && bytes > 0 && x->bytes > 0 && offset < x->offset + x->bytes &&
           x->offset < offset + bytes;
}

/* Caller holds the lock. The first kept request that the new one overlaps. */
static Entry *overlap_locked(BlockBackend *blk, int64_t offset, int64_t bytes,
                             int kind, bool unfinished)
{
    for (GList *l = queue; l; l = l->next) {
        Entry *x = l->data;

        if (overlaps(x, blk, offset, bytes, kind) &&
            !(unfinished && qatomic_load_acquire(&x->ready))) {
            return x;
        }
    }
    return NULL;
}

static bool overlap_unfinished(BlockBackend *blk, int64_t offset,
                               int64_t bytes, int kind)
{
    bool r;

    qemu_mutex_lock(&lock);
    r = overlap_locked(blk, offset, bytes, kind, true) != NULL;
    qemu_mutex_unlock(&lock);
    return r;
}

/*
 * Caller holds the lock. The timer is made at first use: the settings are
 * read at startup, before the clocks exist.
 */
static void arm_locked(void)
{
    if (!timer) {
        timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, fire, NULL);
    }
    if (queue) {
        timer_mod(timer, ((Entry *)queue->data)->deadline);
    }
}

/* Frees an entry that left the queue, with its undo bytes. */
static void entry_free(Entry *e)
{
    if (e->undo) {
        qemu_mutex_lock(&lock);
        undo_total -= e->bytes;
        qemu_mutex_unlock(&lock);
        g_free(e->undo);
    }
    g_free(e);
}

/* The guest-visible part of a virtio-blk completion, for a restored entry. */
static void complete_restored(Entry *e)
{
    uint8_t status = e->ret ? VIRTIO_BLK_S_IOERR : VIRTIO_BLK_S_OK;
    VirtQueueElement elem = { .index = e->head, .ndescs = 1 };

    dma_memory_write(e->vdev->dma_as, e->status_addr, &status, 1,
                     MEMTXATTRS_UNSPECIFIED);
    virtqueue_push(e->vq, &elem, e->in_len);
    virtio_notify(e->vdev, e->vq);
}

/*
 * Completes an entry that left the queue. The wait is required: a request the
 * host has not finished must not complete early, or the guest would see host
 * timing. "why" is NULL for a release at the deadline; else the entry completes
 * before its deadline and the trace names the reason.
 */
static void finish(Entry *e, const char *why)
{
    bool waited = !qatomic_load_acquire(&e->ready);

    AIO_WAIT_WHILE_UNLOCKED(NULL, !qatomic_load_acquire(&e->ready));

    if (e->acb) {
        qemu_mutex_lock(&lock);
        g_hash_table_remove(table, e->acb);
        qemu_mutex_unlock(&lock);
    }

    if (trace_on()) {
        fprintf(trace, "release seq=%" PRIu64 " now=%" PRId64 " cpu=%d waited=%d", e->seq,
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), current_cpu != NULL, waited);
        if (why) {
            fprintf(trace, " early=%s blk=%s deadline=%" PRId64, why,
                    blk_name(e->blk), e->deadline);
        }
        fputc('\n', trace);
        fflush(trace);
    }
    if (e->acb) {
        e->cb(e->opaque, e->ret);
        qemu_aio_unref(e->acb);
    } else {
        complete_restored(e);
    }
    entry_free(e);
}

/*
 * Takes the first entry of blk (any backend when blk is NULL) whose deadline
 * is at or before limit. The entry leaves the queue under the lock, so two
 * callers never complete the same request.
 */
static Entry *take(BlockBackend *blk, int64_t limit)
{
    Entry *e = NULL;

    qemu_mutex_lock(&lock);
    for (GList *l = queue; l; l = l->next) {
        Entry *x = l->data;

        if (x->deadline > limit) {
            break;
        }
        if (!blk || x->blk == blk) {
            e = x;
            break;
        }
    }
    if (e) {
        queue = g_list_remove(queue, e);
        e->taken = true;
    }
    arm_locked();
    qemu_mutex_unlock(&lock);
    return e;
}

static void fire(void *opaque)
{
    Entry *e;

    while ((e = take(NULL, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)))) {
        finish(e, NULL);
    }
}

/*
 * Returns NULL when the model can keep the requests of blk, else the reason
 * it cannot: the model keeps only a virtio-blk device in the main AioContext,
 * with request-merging and ioeventfd off, on a split ring without in-order,
 * without SCSI passthrough (an ioctl request has another opaque type). With
 * ioeventfd on, a stop drains the backend and would release the requests that
 * a snapshot must keep. Other requests complete on the upstream path.
 */
static const char *unholdable(BlockBackend *blk)
{
    DeviceState *dev = blk_get_attached_dev(blk);
    VirtIODevice *vdev;

#ifdef CONFIG_VMS_TEST_HOOKS
    /* Negative test only: VMS_AIO_HOLD_ANY keeps the requests of any device. */
    if (getenv("VMS_AIO_HOLD_ANY")) {
        return NULL;
    }
#endif
    if (!dev || !object_dynamic_cast(OBJECT(dev), TYPE_VIRTIO_BLK)) {
        return "not virtio-blk";
    }
    if (VIRTIO_BLK(dev)->conf.request_merging) {
        return "request-merging on";
    }
    if (blk_get_aio_context(blk) != qemu_get_aio_context()) {
        return "not in the main AioContext";
    }
    vdev = VIRTIO_DEVICE(dev);
    if (virtio_vdev_has_feature(vdev, VIRTIO_F_RING_PACKED)) {
        return "packed ring";
    }
    if (virtio_vdev_has_feature(vdev, VIRTIO_F_IN_ORDER)) {
        return "in-order";
    }
    if (virtio_device_ioeventfd_enabled(vdev)) {
        return "ioeventfd on";
    }
    if (virtio_has_feature(vdev->host_features, VIRTIO_BLK_F_SCSI)) {
        return "SCSI passthrough";
    }
    return NULL;
}

/* Ends QEMU for a request that the model cannot handle under strict=on. */
static void strict_exit(BlockBackend *blk, const char *what, const char *why)
{
    DeviceState *dev = blk_get_attached_dev(blk);

    error_report("vms: strict vms-aio-model: %s on blk=%s dev=%s: %s", what,
                 blk_name(blk), dev ? object_get_typename(OBJECT(dev)) : "none",
                 why);
    exit(VMS_AIO_EXIT_STRICT);
}

/*
 * The bytes of blk at offset before a write, read below the backend, so the
 * read does not enter the model or wait for a drained backend.
 */
static uint8_t *undo_read(BlockBackend *blk, int64_t offset, int64_t bytes)
{
    uint8_t *buf = g_malloc(bytes);
    int ret;

    GRAPH_RDLOCK_GUARD_MAINLOOP();
    ret = bdrv_pread((BdrvChild *)blk_root(blk), offset, bytes, buf, 0);
    if (ret < 0) {
        g_free(buf);
        strict_exit(blk, "undo read for a crash cut", strerror(-ret));
    }
    return buf;
}

#ifdef CONFIG_VMS_TEST_HOOKS
typedef struct Nest {
    BlockBackend *blk;
    int64_t offset;
    int64_t bytes;
} Nest;

static void nest_cb(void *opaque, int ret)
{
}

/* Negative test only: a write of the same range, submitted by a bottom half. */
static void nest_bh(void *opaque)
{
    Nest *n = opaque;

    vms_aio_submit(n, n->offset, n->bytes, VMS_AIO_WRITE, n->blk, nest_cb,
                   NULL);
}

/*
 * Negative test only: a guest shutdown request, then a release of each kept
 * request before the main loop takes the request.
 */
static void shutdown_bh(void *opaque)
{
    Entry *e;

    qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
    while ((e = take(NULL, INT64_MAX))) {
        finish(e, "hook");
    }
}
#endif

void vms_aio_submit(void *acb, int64_t offset, int64_t bytes, int kind,
                    BlockBackend *blk, void (*cb)(void *opaque, int ret),
                    void *opaque)
{
    Entry *e, *x;
    DeviceState *dev;
    const char *why;
    uint64_t lat;
    int64_t now;

    if (!model) {
        return;
    }
    why = unholdable(blk);
    if (why) {
        if (strict) {
            strict_exit(blk, "request the model cannot keep", why);
        }
        if (trace_on()) {
            dev = blk_get_attached_dev(blk);
            fprintf(trace, "pass bytes=%" PRId64 " blk=%s dev=%s\n", bytes,
                    blk_name(blk),
                    dev ? object_get_typename(OBJECT(dev)) : "none");
            fflush(trace);
        }
        return;
    }
    qemu_mutex_lock(&lock);
    if (submitting) {
        qemu_mutex_unlock(&lock);
        /*
         * A request that a bottom half submits while another submit polls
         * would start on the host before the first one: the image order
         * would differ from the seq order.
         */
        if (strict) {
            strict_exit(blk, "nested submit", "submit during a submit poll");
        }
        if (trace_on()) {
            fprintf(trace, "pass bytes=%" PRId64 " blk=%s nested=1\n", bytes,
                    blk_name(blk));
            fflush(trace);
        }
        return;
    }
    submitting = true;
    qemu_mutex_unlock(&lock);
    dev = blk_get_attached_dev(blk);
    e = g_new0(Entry, 1);
    e->acb = acb;
    e->offset = offset;
    e->bytes = bytes;
    e->kind = kind;
    e->vcpu = current_cpu != NULL;
    e->blk = blk;
    e->cb = cb;
    e->opaque = opaque;
    e->vdev = dev && object_dynamic_cast(OBJECT(dev), TYPE_VIRTIO_DEVICE) ?
              VIRTIO_DEVICE(dev) : NULL;
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qemu_mutex_lock(&lock);
    e->seq = next_seq++;
    e->fault = fault_draw(e->seq, kind);
    e->counted = !qemu_shutdown_requested_get();
#ifdef CONFIG_VMS_TEST_HOOKS
    /* Negative test only: VMS_AIO_UNCOUNTED acts as a set shutdown request. */
    if (getenv("VMS_AIO_UNCOUNTED")) {
        e->counted = false;
    }
#endif
    fault_total += e->fault && e->counted;
    /* The block layer rejects a larger request later; clamp to the bound. */
    lat = model->base_ns + model->per_kib_ns *
          (uint64_t)(MIN(MAX(bytes, 0), BDRV_REQUEST_MAX_BYTES) >> 10);
    if (model->jitter_ns) {
        lat += mix(model->seed ^ mix(e->seq)) % model->jitter_ns;
    }
    /* lat is at most MAX_LATENCY_NS; saturate for a clock near INT64_MAX. */
    if (sadd64_overflow(now, (int64_t)lat, &e->deadline)) {
        e->deadline = INT64_MAX;
    }
    /*
     * A request completes no earlier than a kept request that it overlaps,
     * so at a cut every request over a kept write is kept too.
     */
    for (GList *l = queue; l; l = l->next) {
        Entry *y = l->data;

        if (overlaps(y, blk, offset, bytes, kind)) {
            e->deadline = MAX(e->deadline, y->deadline);
        }
    }
    /*
     * The queue holds a request until its virtual deadline, so the overlap
     * line is the same in every run. Only the wait depends on the host.
     */
    x = overlap_locked(blk, offset, bytes, kind, false);
    if (x) {
        if (trace_on()) {
            fprintf(trace, "overlap seq=%" PRIu64 " on=%" PRIu64 "\n", e->seq,
                    x->seq);
            fflush(trace);
        }
        qemu_mutex_unlock(&lock);
#ifdef CONFIG_VMS_TEST_HOOKS
        /* Negative test only: VMS_AIO_NEST_SUBMIT runs a submit in the wait. */
        if (getenv("VMS_AIO_NEST_SUBMIT")) {
            Nest *n = g_new0(Nest, 1);

            n->blk = blk;
            n->offset = offset;
            n->bytes = bytes;
            aio_bh_schedule_oneshot(qemu_get_aio_context(), nest_bh, n);
        }
#endif
        AIO_WAIT_WHILE_UNLOCKED(NULL, overlap_unfinished(blk, offset, bytes,
                                                         kind));
        qemu_mutex_lock(&lock);
    }
    if (crash_file && kind == VMS_AIO_WRITE && bytes > 0) {
        if (bytes > UNDO_MAX - undo_total) {
            qemu_mutex_unlock(&lock);
            strict_exit(blk, "undo of kept writes", "above 64 MiB");
        }
        undo_total += bytes;
        qemu_mutex_unlock(&lock);
        e->undo = undo_read(blk, offset, bytes);
        qemu_mutex_lock(&lock);
    }
#ifdef CONFIG_VMS_TEST_HOOKS
    /*
     * Negative test only: VMS_AIO_REPORTED acts as a slice end at the deadline
     * that is already reported. A real report is at the current clock, and
     * fire takes each request at its deadline, so a cancel does not see it.
     */
    if (getenv("VMS_AIO_REPORTED")) {
        faults_reported = MAX(faults_reported, e->deadline);
    }
#endif
    if (trace_on()) {
        fprintf(trace, "submit seq=%" PRIu64 " bytes=%" PRId64 " now=%" PRId64 " deadline=%" PRId64 "%s kind=%d\n",
                e->seq, bytes, now, e->deadline, e->fault ? " fault=eio" : "",
                kind);
        fflush(trace);
    }
    g_hash_table_insert(table, acb, e);
    queue = g_list_insert_sorted(queue, e, entry_cmp);
    arm_locked();
    submitting = false;
    qemu_mutex_unlock(&lock);
#ifdef CONFIG_VMS_TEST_HOOKS
    /* Negative test only: VMS_AIO_SHUTDOWN_SEQ=<n> runs shutdown_bh at seq n. */
    {
        const char *v = getenv("VMS_AIO_SHUTDOWN_SEQ");
        uint64_t n;

        if (v && !qemu_strtou64(v, NULL, 10, &n) && n == e->seq) {
            aio_bh_schedule_oneshot(qemu_get_aio_context(), shutdown_bh, NULL);
        }
    }
#endif
}

#ifdef CONFIG_VMS_TEST_HOOKS
typedef struct Late {
    Entry *e;
    QEMUTimer *t;
} Late;

static void ready_late(void *opaque)
{
    Late *l = opaque;

    qatomic_store_release(&l->e->ready, true);
    aio_wait_kick();
    timer_free(l->t);
    g_free(l);
}
#endif

bool vms_aio_hold(void *acb, int ret)
{
    Entry *e;

    if (!model) {
        return false;
    }
    qemu_mutex_lock(&lock);
    e = g_hash_table_lookup(table, acb);
    if (!e || e->ready) {
        qemu_mutex_unlock(&lock);
        return false;
    }
    e->ret = e->fault ? -EIO : ret;
    qemu_mutex_unlock(&lock);
#ifdef CONFIG_VMS_TEST_HOOKS
    /*
     * Negative test only: VMS_AIO_READY_DELAY_MS marks the host part of a
     * write finished that many ms of host time later.
     */
    if (getenv("VMS_AIO_READY_DELAY_MS") && e->kind == VMS_AIO_WRITE) {
        Late *l = g_new0(Late, 1);

        l->e = e;
        e->delayed = true;
        l->t = aio_timer_new(qemu_get_aio_context(), QEMU_CLOCK_REALTIME,
                             SCALE_MS, ready_late, l);
        timer_mod(l->t, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) +
                  atoi(getenv("VMS_AIO_READY_DELAY_MS")));
        return true;
    }
#endif
    qatomic_store_release(&e->ready, true);
    aio_wait_kick();
    return true;
}

/*
 * While the VM is stopped, a drain of all backends (stop, snapshot) keeps the
 * requests in the queue with their deadlines. The virtual clock does not move
 * while stopped, so they complete at the same virtual time as in a run without
 * the stop, and a snapshot carries them. A drain of one backend by its device
 * (reset, unplug) releases in every run state: after it the device resets or
 * frees its queues. At exit (blk_remove_bs drains each backend) nothing is
 * released: a completion writes guest RAM, and the RAM file of a cut must
 * not change after the cut. With strict=on, a release of a kept request by a
 * drain that the device did not start, while the VM runs (a host blk_drain from
 * a block job or a QMP command), ends QEMU: it would let host timing reach the
 * guest.
 */
void vms_aio_device_drain(BlockBackend *blk)
{
    device_drain = blk;
}

void vms_aio_drain(BlockBackend *blk, bool device)
{
    Entry *e;

    if (!model || exiting || (!device && !runstate_is_running())) {
        return;
    }
    while ((e = take(blk, INT64_MAX))) {
        if (strict && !device && blk != device_drain) {
            strict_exit(blk, "early release of a kept request",
                        "drain started by the host while the VM runs");
        }
        finish(e, "drain");
    }
}

/*
 * The release runs in a bottom half of the main AioContext. A synchronous
 * cancel polls that context, so it does not wait for the virtual clock.
 */
static void cancel_bh(void *opaque)
{
    finish(opaque, "cancel");
}

/*
 * A kept request completes now, with the result of the host. A request the
 * host has not finished leaves the model and completes on the upstream path.
 * Both complete at a host-chosen time, so strict=on ends QEMU instead.
 */
void vms_aio_cancel_async(BlockAIOCB *acb)
{
    Entry *e;
    uint64_t total;

    if (!model) {
        return;
    }
    qemu_mutex_lock(&lock);
    e = g_hash_table_lookup(table, acb);
    if (!e || e->taken) {
        qemu_mutex_unlock(&lock);
        return;
    }
    if (strict) {
        qemu_mutex_unlock(&lock);
        strict_exit(e->blk, "cancel of a kept request", "cancel");
    }
    queue = g_list_remove(queue, e);
    arm_locked();
    if (!qatomic_load_acquire(&e->ready)) {
        /*
         * The host result replaces the fault. Take the fault out of the count
         * unless a slice end at or after the deadline already reported it.
         */
        if (e->fault && e->counted && e->deadline > faults_reported) {
            fault_total--;
        }
        g_hash_table_remove(table, acb);
        total = fault_total;
        qemu_mutex_unlock(&lock);
        if (trace_on()) {
            fprintf(trace, "cancel seq=%" PRIu64 " host=1 faults=%" PRIu64 "\n",
                    e->seq, total);
            fflush(trace);
        }
#ifdef CONFIG_VMS_TEST_HOOKS
        if (e->delayed) {
            return;
        }
#endif
        entry_free(e);
        return;
    }
    e->taken = true;
    qemu_mutex_unlock(&lock);
    aio_bh_schedule_oneshot(qemu_get_aio_context(), cancel_bh, e);
}

uint64_t vms_aio_faults(int64_t at)
{
    uint64_t n;

    if (!model) {
        return 0;
    }
    qemu_mutex_lock(&lock);
    faults_reported = MAX(faults_reported, at);
    n = fault_total;
    for (GList *l = queue; l; l = l->next) {
        Entry *e = l->data;

        n -= e->fault && e->counted && e->deadline > at;
    }
    qemu_mutex_unlock(&lock);
    return n;
}

unsigned vms_aio_pending(void)
{
    unsigned n;

    if (!model) {
        return 0;
    }
    qemu_mutex_lock(&lock);
    n = g_list_length(queue);
    qemu_mutex_unlock(&lock);
    return n;
}

/*
 * Snapshot record of the queue: the model settings seed, base-ns, per-kib-ns,
 * jitter-ns, eio-read-ppm and eio-write-ppm as u64 each, next_seq u64,
 * fault_total u64, count u32, then per entry in queue order: seq u64,
 * deadline u64, ret u32, device path (u32 length and bytes), queue index u32,
 * head u32, in_len u32, status address u64, offset u64, bytes u64, kind u32,
 * fault u8 (1 only for a fault in fault_total), undo length u64 (0 or bytes)
 * and the undo bytes. A load counts each restored fault: the saved
 * fault_total holds it.
 * Only virtio-blk requests without merging (request-merging=off) on a split
 * ring are supported. Save fails for any other request, for a request that
 * no vCPU submitted (HMP qemu-io), or for a request the host has not
 * finished (stop drains them, so this does not occur after a stop). A
 * restored entry is saved again from its own fields.
 *
 * A failed request gets its device error policy here: "ignore" saves ret 0,
 * "report" keeps ret, and "stop" fails the save, because the restored release
 * completes the request and cannot stop the VM.
 */
static bool save_entry(QEMUFile *f, Entry *e, Error **errp)
{
    VirtIODevice *vdev = e->vdev;
    VirtQueue *vq = e->vq;
    uint32_t head = e->head, in_len = e->in_len;
    uint64_t status_addr = e->status_addr;
    int ret = e->ret;
    g_autofree char *path = NULL;

    if (!qatomic_load_acquire(&e->ready)) {
        error_setg(errp, "vms: request seq=%" PRIu64 " is not finished on the "
                   "host", e->seq);
        return false;
    }
    if (e->acb && !e->vcpu) {
        error_setg(errp, "vms: request seq=%" PRIu64 " did not come from a "
                   "vCPU (a debug request); save is not supported", e->seq);
        return false;
    }
    if (e->acb) {
        DeviceState *dev = blk_get_attached_dev(e->blk);
        VirtIOBlockReq *req = e->opaque;
        VirtQueueElement *elem = &req->elem;
        uint64_t last = 0;

        if (!dev || !object_dynamic_cast(OBJECT(dev), TYPE_VIRTIO_BLK) ||
            req->mr_next) {
            error_setg(errp, "vms: request seq=%" PRIu64 " is not a single "
                       "virtio-blk request", e->seq);
            return false;
        }
        vdev = VIRTIO_DEVICE(dev);
        if (ret) {
            uint32_t type = virtio_ldl_p(vdev, &req->out.type) &
                            ~VIRTIO_BLK_T_BARRIER;
            BlockErrorAction action =
                blk_get_error_action(e->blk, type == VIRTIO_BLK_T_IN, -ret);

            if (action == BLOCK_ERROR_ACTION_STOP) {
                error_setg(errp, "vms: request seq=%" PRIu64 " failed with "
                           "error policy stop; save is not supported", e->seq);
                return false;
            }
            if (action == BLOCK_ERROR_ACTION_IGNORE) {
                ret = 0;
            }
        }
        /* The status byte is the last byte of the device-writable buffers. */
        for (unsigned i = 0; i + 1 < elem->in_num; i++) {
            last += elem->in_sg[i].iov_len;
        }
        vq = req->vq;
        head = elem->index;
        in_len = req->in_len;
        status_addr = elem->in_addr[elem->in_num - 1] + in_len - last - 1;
    }
    if (virtio_vdev_has_feature(vdev, VIRTIO_F_RING_PACKED) ||
        virtio_vdev_has_feature(vdev, VIRTIO_F_IN_ORDER)) {
        error_setg(errp, "vms: request seq=%" PRIu64 " is not on a split ring "
                   "without in-order", e->seq);
        return false;
    }
    path = object_get_canonical_path(OBJECT(vdev));
    qemu_put_be64(f, e->seq);
    qemu_put_be64(f, e->deadline);
    qemu_put_be32(f, ret);
    qemu_put_be32(f, strlen(path));
    qemu_put_buffer(f, (uint8_t *)path, strlen(path));
    qemu_put_be32(f, virtio_get_queue_index(vq));
    qemu_put_be32(f, head);
    qemu_put_be32(f, in_len);
    qemu_put_be64(f, status_addr);
    qemu_put_be64(f, e->offset);
    qemu_put_be64(f, e->bytes);
    qemu_put_be32(f, e->kind);
    /* ret holds the fault; the byte only keeps the count consistent. */
    qemu_put_byte(f, e->fault && e->counted);
    qemu_put_be64(f, e->undo ? e->bytes : 0);
    if (e->undo) {
        qemu_put_buffer(f, e->undo, e->bytes);
    }
    return true;
}

/*
 * Writes the kept writes with their undo bytes to the crash file, so a crash
 * restore can lose or tear them on a copy of the disk.
 */
static bool crash_write(Error **errp)
{
    g_autoptr(GByteArray) b = g_byte_array_new();
    uint32_t n = 0;
    uint8_t w[8];

    g_byte_array_append(b, (const uint8_t *)CRASH_MAGIC, 8);
    stl_le_p(w, CRASH_VERSION);
    g_byte_array_append(b, w, 4);
    g_byte_array_append(b, w, 4);
    for (GList *l = queue; l; l = l->next) {
        Entry *e = l->data;

        if (!e->undo) {
            continue;
        }
        n++;
        stq_le_p(w, e->seq);
        g_byte_array_append(b, w, 8);
        stq_le_p(w, e->offset);
        g_byte_array_append(b, w, 8);
        stq_le_p(w, e->bytes);
        g_byte_array_append(b, w, 8);
        g_byte_array_append(b, e->undo, e->bytes);
    }
    stl_le_p(b->data + 12, n);
    if (!g_file_set_contents(crash_file, (const char *)b->data, b->len, NULL)) {
        error_setg(errp, "vms: write crash file '%s'", crash_file);
        return false;
    }
    return true;
}

static bool queue_save(QEMUFile *f, void *pv, size_t size,
                       const VMStateField *field, JSONWriter *vmdesc,
                       Error **errp)
{
#ifdef CONFIG_VMS_TEST_HOOKS
    /* Negative test only: VMS_AIO_SAVE_SKIP writes no kept requests. */
    bool skip = getenv("VMS_AIO_SAVE_SKIP") != NULL;
#else
    bool skip = false;
#endif
    unsigned n = 0;

    qemu_mutex_lock(&lock);
    if (!skip) {
        n = g_list_length(queue);
    }
    qemu_put_be64(f, model->seed);
    qemu_put_be64(f, model->base_ns);
    qemu_put_be64(f, model->per_kib_ns);
    qemu_put_be64(f, model->jitter_ns);
    qemu_put_be64(f, model->eio_read_ppm);
    qemu_put_be64(f, model->eio_write_ppm);
    qemu_put_be64(f, next_seq);
    qemu_put_be64(f, fault_total);
    qemu_put_be32(f, n);
    for (GList *l = queue; l && n; l = l->next) {
        if (!save_entry(f, l->data, errp)) {
            qemu_mutex_unlock(&lock);
            return false;
        }
    }
    if (crash_file && !crash_write(errp)) {
        qemu_mutex_unlock(&lock);
        return false;
    }
    qemu_mutex_unlock(&lock);
    if (trace_on()) {
        fprintf(trace, "save now=%" PRId64 " next_seq=%" PRIu64 " kept=%u%s\n",
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), next_seq, n,
                skip ? " skipped" : "");
        fflush(trace);
    }
    return true;
}

static bool queue_load(QEMUFile *f, void *pv, size_t size,
                       const VMStateField *field, Error **errp)
{
    static const char *const names[] = {
        "seed", "base-ns", "per-kib-ns", "jitter-ns", "eio-read-ppm",
        "eio-write-ppm"
    };
    const uint64_t here[] = {
        model->seed, model->base_ns, model->per_kib_ns, model->jitter_ns,
        model->eio_read_ppm, model->eio_write_ppm
    };
    unsigned n;

    /*
     * The deadlines in the snapshot come from its model. Another model would
     * mix two timings in one run, so the load stops.
     */
    for (unsigned i = 0; i < ARRAY_SIZE(names); i++) {
        uint64_t v = qemu_get_be64(f);

        if (v != here[i]) {
            error_setg(errp, "vms: snapshot has vms-aio-model %s=%" PRIu64
                       ", this VM has %" PRIu64, names[i], v, here[i]);
            return false;
        }
    }
    qemu_mutex_lock(&lock);
    next_seq = qemu_get_be64(f);
    fault_total = qemu_get_be64(f);
    n = qemu_get_be32(f);
    for (unsigned i = 0; i < n; i++) {
        Entry *e = g_new0(Entry, 1);
        uint32_t len, qidx;
        uint64_t deadline, offset, bytes, undo;
        g_autofree char *path = NULL;
        Object *obj;

        e->seq = qemu_get_be64(f);
        deadline = qemu_get_be64(f);
        e->ret = (int32_t)qemu_get_be32(f);
        if (deadline > INT64_MAX) {
            error_setg(errp, "vms: deadline %" PRIu64 " in snapshot", deadline);
            goto fail;
        }
        e->deadline = deadline;
        len = qemu_get_be32(f);
        if (len > 4096) {
            error_setg(errp, "vms: device path of %u bytes in snapshot", len);
            goto fail;
        }
        path = g_malloc0(len + 1);
        qemu_get_buffer(f, (uint8_t *)path, len);
        qidx = qemu_get_be32(f);
        e->head = qemu_get_be32(f);
        e->in_len = qemu_get_be32(f);
        e->status_addr = qemu_get_be64(f);
        offset = qemu_get_be64(f);
        bytes = qemu_get_be64(f);
        e->kind = qemu_get_be32(f);
        e->fault = qemu_get_byte(f);
        e->counted = true;
        undo = qemu_get_be64(f);
        if (offset > INT64_MAX || bytes > BDRV_REQUEST_MAX_BYTES ||
            (undo && undo != bytes) || undo > UNDO_MAX - undo_total) {
            error_setg(errp, "vms: request seq=%" PRIu64 " at %" PRIu64
                       " of %" PRIu64 " bytes, undo %" PRIu64 " in snapshot",
                       e->seq, offset, bytes, undo);
            goto fail;
        }
        e->offset = offset;
        e->bytes = bytes;
        if (undo) {
            e->undo = g_malloc(undo);
            qemu_get_buffer(f, e->undo, undo);
            undo_total += undo;
        }
        obj = object_resolve_path_type(path, TYPE_VIRTIO_BLK, NULL);
        if (!obj || qidx >= VIRTIO_QUEUE_MAX ||
            !virtio_queue_get_num(VIRTIO_DEVICE(obj), qidx)) {
            error_setg(errp, "vms: no virtio-blk queue %u at '%s'", qidx, path);
            goto fail;
        }
        e->vdev = VIRTIO_DEVICE(obj);
        e->blk = VIRTIO_BLK(obj)->blk;
        e->vq = virtio_get_queue(e->vdev, qidx);
        e->ready = true;
        queue = g_list_insert_sorted(queue, e, entry_cmp);
        continue;
fail:
        if (e->undo) {
            undo_total -= e->bytes;
            g_free(e->undo);
        }
        g_free(e);
        qemu_mutex_unlock(&lock);
        return false;
    }
    arm_locked();
    qemu_mutex_unlock(&lock);
    if (trace_on()) {
        fprintf(trace, "load next_seq=%" PRIu64 " kept=%u\n", next_seq, n);
        fflush(trace);
    }
    return true;
}

static const VMStateInfo queue_info = {
    .name = "vms-aio-queue",
    .load = queue_load,
    .save = queue_save,
};

static const VMStateDescription vmstate_aio = {
    .name = "vms-aio",
    .version_id = 4,
    .minimum_version_id = 4,
    .fields = (const VMStateField[]) {
        {
            .name = "queue",
            .info = &queue_info,
            .flags = VMS_SINGLE,
        },
        VMSTATE_END_OF_LIST()
    },
};

static void shutdown_notify(Notifier *n, void *data)
{
    exiting = shutdown_action == SHUTDOWN_ACTION_POWEROFF;
    shut = true;
}

static Notifier shutdown_notifier = { .notify = shutdown_notify };

/*
 * Marks stop and start in the trace, so a check can find work while stopped.
 * The stop at shutdown is after the trace end (see trace_on).
 */
static void state_change(void *opaque, bool running, RunState state)
{
    if (!trace_on()) {
        return;
    }
    fprintf(trace, "%s now=%" PRId64 "\n", running ? "resume" : "pause",
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    fflush(trace);
}

#define TYPE_VMS_AIO_MODEL "vms-aio-model"
OBJECT_DECLARE_SIMPLE_TYPE(VmsAioModelObject, VMS_AIO_MODEL)

struct VmsAioModelObject {
    Object parent_obj;
    VmsAioModel s;
    char *trace;
    char *crash_file;
    bool strict;
    bool done;
};

/* The opaque of a number property is its offset in VmsAioModel. */
static void prop_get(Object *obj, Visitor *v, const char *name, void *opaque,
                     Error **errp)
{
    uint64_t *p = (void *)((char *)&VMS_AIO_MODEL(obj)->s + (uintptr_t)opaque);

    visit_type_uint64(v, name, p, errp);
}

static void prop_set(Object *obj, Visitor *v, const char *name, void *opaque,
                     Error **errp)
{
    VmsAioModelObject *o = VMS_AIO_MODEL(obj);
    uint64_t *p = (void *)((char *)&o->s + (uintptr_t)opaque);

    if (o->done) {
        error_setg(errp, "vms: %s is fixed after start", name);
        return;
    }
    visit_type_uint64(v, name, p, errp);
}

static char *trace_get(Object *obj, Error **errp)
{
    return g_strdup(VMS_AIO_MODEL(obj)->trace);
}

static void trace_set(Object *obj, const char *value, Error **errp)
{
    VmsAioModelObject *o = VMS_AIO_MODEL(obj);

    if (o->done) {
        error_setg(errp, "vms: trace is fixed after start");
        return;
    }
    g_free(o->trace);
    o->trace = g_strdup(value);
}

static char *crash_file_get(Object *obj, Error **errp)
{
    return g_strdup(VMS_AIO_MODEL(obj)->crash_file);
}

static void crash_file_set(Object *obj, const char *value, Error **errp)
{
    VmsAioModelObject *o = VMS_AIO_MODEL(obj);

    if (o->done) {
        error_setg(errp, "vms: crash-file is fixed after start");
        return;
    }
    g_free(o->crash_file);
    o->crash_file = g_strdup(value);
}

static bool strict_get(Object *obj, Error **errp)
{
    return VMS_AIO_MODEL(obj)->strict;
}

static void strict_set(Object *obj, bool value, Error **errp)
{
    VmsAioModelObject *o = VMS_AIO_MODEL(obj);

    if (o->done) {
        error_setg(errp, "vms: strict is fixed after start");
        return;
    }
    o->strict = value;
}

/* Returns false when the worst-case latency is above MAX_LATENCY_NS. */
static bool latency_ok(const VmsAioModel *s)
{
    uint64_t lat;

    return !umul64_overflow(s->per_kib_ns, MAX_REQUEST_KIB, &lat) &&
           !uadd64_overflow(lat, s->base_ns, &lat) &&
           !uadd64_overflow(lat, s->jitter_ns, &lat) &&
           lat <= MAX_LATENCY_NS;
}

/*
 * The section must exist before an incoming snapshot loads, so it is
 * registered here, before the devices.
 */
static void model_complete(UserCreatable *uc, Error **errp)
{
    VmsAioModelObject *o = VMS_AIO_MODEL(uc);

    if (model) {
        error_setg(errp, "vms: only one vms-aio-model is allowed");
        return;
    }
    if (phase_check(PHASE_MACHINE_READY)) {
        error_setg(errp, "vms: vms-aio-model must be on the command line");
        return;
    }
    if (!latency_ok(&o->s)) {
        error_setg(errp, "vms: vms-aio-model latency above %" PRIu64 " ns "
                   "for a request of %" PRIu64 " KiB", (uint64_t)MAX_LATENCY_NS,
                   (uint64_t)MAX_REQUEST_KIB);
        return;
    }
    if (o->s.eio_read_ppm > PPM || o->s.eio_write_ppm > PPM) {
        error_setg(errp, "vms: vms-aio-model eio-read-ppm and eio-write-ppm "
                   "must be at most %d", PPM);
        return;
    }
    if (o->trace && *o->trace) {
        trace = fopen(o->trace, "w");
        if (!trace) {
            error_setg_errno(errp, errno, "vms: open aio trace '%s'", o->trace);
            return;
        }
    }
    o->done = true;
    qemu_mutex_init(&lock);
    table = g_hash_table_new(g_direct_hash, g_direct_equal);
    strict = o->strict;
    if (o->crash_file && *o->crash_file) {
        crash_file = o->crash_file;
    }
    model = &o->s;
    vmstate_register(NULL, 0, &vmstate_aio, model);
    qemu_register_shutdown_notifier(&shutdown_notifier);
    if (trace) {
        qemu_add_vm_change_state_handler(state_change, NULL);
    }
}

static bool model_prepare_delete(UserCreatable *uc, Error **errp)
{
    error_setg(errp, "vms: vms-aio-model cannot be deleted");
    return false;
}

static void model_class_init(ObjectClass *oc, const void *data)
{
    UserCreatableClass *ucc = USER_CREATABLE_CLASS(oc);
    static const struct {
        const char *name;
        size_t off;
    } nums[] = {
        { "seed", offsetof(VmsAioModel, seed) },
        { "base-ns", offsetof(VmsAioModel, base_ns) },
        { "per-kib-ns", offsetof(VmsAioModel, per_kib_ns) },
        { "jitter-ns", offsetof(VmsAioModel, jitter_ns) },
        { "eio-read-ppm", offsetof(VmsAioModel, eio_read_ppm) },
        { "eio-write-ppm", offsetof(VmsAioModel, eio_write_ppm) },
    };

    ucc->complete = model_complete;
    ucc->prepare_delete = model_prepare_delete;
    for (size_t i = 0; i < ARRAY_SIZE(nums); i++) {
        object_class_property_add(oc, nums[i].name, "uint64", prop_get,
                                  prop_set, NULL, (void *)nums[i].off);
    }
    object_class_property_add_str(oc, "trace", trace_get, trace_set);
    object_class_property_add_str(oc, "crash-file", crash_file_get,
                                  crash_file_set);
    object_class_property_add_bool(oc, "strict", strict_get, strict_set);
}

static const TypeInfo model_info = {
    .name = TYPE_VMS_AIO_MODEL,
    .parent = TYPE_OBJECT,
    .instance_size = sizeof(VmsAioModelObject),
    .class_init = model_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_USER_CREATABLE },
        { }
    },
};

static void register_types(void)
{
    type_register_static(&model_info);
}
type_init(register_types);
