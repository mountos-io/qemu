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
#include "qemu/module.h"
#include "qemu/aiocb.h"
#include "hw/core/cpu.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qemu/aio-wait.h"
#include "qom/object.h"
#include "system/block-backend.h"
#include "system/dma.h"
#include "system/runstate.h"
#include "migration/vmstate.h"
#include "migration/qemu-file-types.h"
#include "hw/virtio/virtio.h"
#include "hw/virtio/virtio-blk.h"
#include "hw/virtio/virtio-access.h"
#include "standard-headers/linux/virtio_blk.h"
#include "vms/aio-sim.h"

/* Settings come from VMS_AIO_MODEL, for example "seed=1,base-ns=100000". */
typedef struct VmsAioModel {
    uint64_t seed;
    uint64_t base_ns;
    uint64_t per_kib_ns;
    uint64_t jitter_ns;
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
    bool ready;
    VirtIODevice *vdev;
    VirtQueue *vq;
    uint32_t head;
    uint32_t in_len;
    uint64_t status_addr;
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

static void fire(void *opaque);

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

    if (e->acb) {
        qemu_mutex_lock(&lock);
        g_hash_table_remove(table, e->acb);
        qemu_mutex_unlock(&lock);
    }

    if (trace) {
        fprintf(trace, "release seq=%" PRIu64 " now=%" PRId64 " cpu=%d waited=%d\n", e->seq,
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), current_cpu != NULL, waited);
        fflush(trace);
    }
    if (e->acb) {
        e->cb(e->opaque, e->ret);
        qemu_aio_unref(e->acb);
    } else {
        complete_restored(e);
    }
    g_free(e);
    return true;
}

static void fire(void *opaque)
{
    while (release_one(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL))) {
    }
}

void vms_aio_submit(void *acb, int64_t bytes, BlockBackend *blk,
                    void (*cb)(void *opaque, int ret), void *opaque)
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
    e->blk = blk;
    e->cb = cb;
    e->opaque = opaque;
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

bool vms_aio_hold(void *acb, int ret)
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
    e->ret = ret;
    qemu_mutex_unlock(&lock);
    qatomic_store_release(&e->ready, true);
    aio_wait_kick();
    return true;
}

/*
 * While the VM is stopped, kept requests stay in the queue with their
 * deadlines. The virtual clock does not move while stopped, so they complete
 * at the same virtual time as in a run without the stop, and a snapshot
 * carries them.
 */
void vms_aio_drain(void)
{
    g_once(&once, init_once, NULL);
    if (!model || !runstate_is_running()) {
        return;
    }
    while (release_one(INT64_MAX)) {
    }
}

unsigned vms_aio_pending(void)
{
    unsigned n;

    g_once(&once, init_once, NULL);
    if (!model) {
        return 0;
    }
    qemu_mutex_lock(&lock);
    n = g_list_length(queue);
    qemu_mutex_unlock(&lock);
    return n;
}

/*
 * Snapshot record of the queue: next_seq u64, count u32, then per entry in
 * queue order: seq u64, deadline u64, ret u32, device path (u32 length and
 * bytes), queue index u32, head u32, in_len u32, status address u64.
 * Only virtio-blk requests without merging (request-merging=off) on a split
 * ring are supported. Save fails for any other request, or for a request the
 * host has not finished (stop drains them, so this does not occur after a
 * stop). A restored entry is saved again from its own fields.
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
    return true;
}

static bool queue_save(QEMUFile *f, void *pv, size_t size,
                       const VMStateField *field, JSONWriter *vmdesc,
                       Error **errp)
{
    bool skip = getenv("VMS_AIO_SAVE_SKIP") != NULL;
    unsigned n = 0;

    qemu_mutex_lock(&lock);
    if (!skip) {
        n = g_list_length(queue);
    }
    qemu_put_be64(f, next_seq);
    qemu_put_be32(f, n);
    for (GList *l = queue; l && n; l = l->next) {
        if (!save_entry(f, l->data, errp)) {
            qemu_mutex_unlock(&lock);
            return false;
        }
    }
    qemu_mutex_unlock(&lock);
    if (trace) {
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
    unsigned n;

    g_once(&once, init_once, NULL);
    if (!model) {
        error_setg(errp, "vms: snapshot has kept requests, set VMS_AIO_MODEL");
        return false;
    }
    qemu_mutex_lock(&lock);
    next_seq = qemu_get_be64(f);
    n = qemu_get_be32(f);
    for (unsigned i = 0; i < n; i++) {
        Entry *e = g_new0(Entry, 1);
        uint32_t len, qidx;
        g_autofree char *path = NULL;
        Object *obj;

        e->seq = qemu_get_be64(f);
        e->deadline = qemu_get_be64(f);
        e->ret = (int32_t)qemu_get_be32(f);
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
        obj = object_resolve_path_type(path, TYPE_VIRTIO_BLK, NULL);
        if (!obj || qidx >= VIRTIO_QUEUE_MAX ||
            !virtio_queue_get_num(VIRTIO_DEVICE(obj), qidx)) {
            error_setg(errp, "vms: no virtio-blk queue %u at '%s'", qidx, path);
            goto fail;
        }
        e->vdev = VIRTIO_DEVICE(obj);
        e->vq = virtio_get_queue(e->vdev, qidx);
        e->ready = true;
        queue = g_list_insert_sorted(queue, e, entry_cmp);
        continue;
fail:
        g_free(e);
        qemu_mutex_unlock(&lock);
        return false;
    }
    arm_locked();
    qemu_mutex_unlock(&lock);
    if (trace) {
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
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        {
            .name = "queue",
            .info = &queue_info,
            .flags = VMS_SINGLE,
        },
        VMSTATE_END_OF_LIST()
    },
};

/* Marks stop and start in the trace, so a check can find work while stopped. */
static void state_change(void *opaque, bool running, RunState state)
{
    fprintf(trace, "%s now=%" PRId64 "\n", running ? "resume" : "pause",
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    fflush(trace);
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
        if (getenv("VMS_AIO_TRACE")) {
            trace = fopen(getenv("VMS_AIO_TRACE"), "w");
        }
        model = &settings;
    }
    return NULL;
}

/*
 * The section must exist before an incoming snapshot loads, so it is
 * registered at startup, not at the first request.
 */
static void register_state(void)
{
    g_once(&once, init_once, NULL);
    if (model) {
        vmstate_register(NULL, 0, &vmstate_aio, &settings);
        if (trace) {
            qemu_add_vm_change_state_handler(state_change, NULL);
        }
    }
}
migration_init(register_state);
