/*
 * Virtual-time completion of block requests. See aio-sim.h.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/host-utils.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/memalign.h"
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
#include "block/block_int-io.h"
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
#include "vms/vring-sim.h"

/* Settings of the vms-aio-model object. */
typedef struct VmsAioModel {
    uint64_t seed;
    uint64_t base_ns;
    uint64_t per_kib_ns;
    uint64_t jitter_ns;
    uint64_t eio_read_ppm;
    uint64_t eio_write_ppm;
    uint64_t eio_flush_ppm;
    uint64_t atomic_bytes;
    uint64_t undo_max_mib;
    uint64_t eio_write_lost_ppm;
    uint64_t eio_write_torn_ppm;
    uint64_t key_max;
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
    /* The result that the guest gets: -EIO for a drawn fault, else host_ret. */
    int ret;
    /* The host result, also when the model drew a fault. */
    int host_ret;
    int64_t deadline;
    uint64_t seq;
    int64_t offset;
    int64_t bytes;
    int kind;
    /* FUA write: durable at its completion when it does not fail. */
    bool fua;
    bool fault;
    /* The error policy ignores ret: the guest sees success. */
    bool ignored;
    /* Fate of a failed write (FATE_*) and its draw. */
    int fate;
    uint64_t draw;
    /* A flush: the writes released up to this count are covered. */
    uint64_t upto;
    /* The fault is in fault_total: submitted before the shutdown request. */
    bool counted;
    /* The bytes at offset before this write, for a crash cut; or NULL. */
    uint8_t *undo;
    /*
     * The undo bytes are in undo_total, and the host part of the write reads
     * them before it writes.
     */
    bool undo_due;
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
/* Neither eio-write-lost-ppm nor eio-write-torn-ppm set: one third each. */
#define FATE_SPLIT_UNSET UINT64_MAX
/* Bound of undo-max-mib: 64 GiB of undo bytes. */
#define MAX_UNDO_MIB 65536
/* Default and bound of key-max, the number of draw keys. */
#define DEFAULT_KEY_MAX (1 << 20)
#define MAX_KEY_MAX (1 << 24)
/* Salts of the fault and the jitter draws of one fault key. */
#define FAULT_SALT 0x6661756c74656971ULL
#define JITTER_SALT 0x6a69747465726b79ULL
/* Salt of the fate draw of a failed write. */
#define FATE_SALT 0x6661746577726974ULL
/* Fate of a failed write. */
#define FATE_KEPT 0
#define FATE_LOST 1
#define FATE_TORN 2
/*
 * Crash file: magic, then version u32, count u32, then per write seq u64,
 * offset u64, bytes u64, flags u32 (CRASH_ACKED, CRASH_DURABLE) and the undo
 * bytes. Little endian.
 */
#define CRASH_MAGIC "VMSCRASH"
#define CRASH_VERSION 2
/* The guest saw the write complete; no flush covers it. */
#define CRASH_ACKED 1
/*
 * A write with FUA: kept at a crash. It is in the file so that the undo of an
 * older write does not go under it.
 */
#define CRASH_DURABLE 2

/*
 * A released write that no flush covers yet, with its undo bytes. "rel" is
 * its place in the release order of the writes.
 */
typedef struct Dirty {
    BlockBackend *blk;
    uint64_t seq;
    uint64_t rel;
    int64_t offset;
    int64_t bytes;
    bool durable;
    /*
     * A flush that covered it failed: the cache may have lost it. No later
     * flush makes it durable; a crash gives it a seeded fate.
     */
    bool stuck;
    uint8_t *undo;
} Dirty;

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
/*
 * Set at the shutdown notifier, for each shutdown action. Cleared when the VM
 * runs again (shutdown action pause, then a reset and cont).
 */
static bool shut;
/* The backend whose device marked its blk_drain; main loop thread only. */
static BlockBackend *device_drain;
/* strict=on: a request the model cannot keep, or a cancel, ends QEMU. */
static bool strict;
/* crash-file: the path of the crash file; NULL when no undo is kept. */
static char *crash_file;
/* Undo bytes of the kept writes and of the dirty writes. */
static uint64_t undo_total;
static uint64_t dirty_total;
/* Bytes of the private copies of write data (vms_aio_write). */
static uint64_t copy_total;
/* Bytes of the dirty writes behind a failed flush. */
static uint64_t stuck_total;
/*
 * Released writes with undo bytes that no flush covers, in release order,
 * and the durable writes over them.
 */
static GQueue dirty = G_QUEUE_INIT;
/* Count of released writes with undo bytes: the "rel" of the last one. */
static uint64_t released;
/*
 * Records of each backend in "dirty", so a FUA write on a backend without
 * one skips the scan.
 */
static GHashTable *dirty_count;
/*
 * FaultKey records, one per device id, kind and offset that a request used;
 * at most key-max.
 */
static GHashTable *fault_keys;
/* The device ids of the fault keys, one copy each; the keys point to them. */
static GHashTable *dev_ids;
#ifdef CONFIG_VMS_TEST_HOOKS
/* Steps of the dirty list scans, for the save trace line (tests only). */
static uint64_t scan_steps;
#define SCAN_STEP() (scan_steps++)
#else
#define SCAN_STEP() ((void)0)
#endif
/*
 * Requests with a fault since the start, counted at submit. A request that
 * the guest submits after its shutdown request is not counted: its time is
 * set by the host.
 */
static uint64_t fault_total;
/* The largest slice end given to vms_aio_faults: reported counts stay valid. */
static int64_t faults_reported;
/* True while a submit runs. The overlap wait polls the main loop. */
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

/*
 * Count of the requests of one kind at one offset of one device so far. The
 * fault and jitter draws of a request use its device id, its kind, its
 * offset and this count, not its seq.
 */
typedef struct FaultKey {
    char *id;
    int kind;
    int64_t offset;
    uint64_t count;
} FaultKey;

static guint fault_key_hash(gconstpointer p)
{
    const FaultKey *k = p;

    return g_str_hash(k->id) ^
           mix((uint64_t)k->offset ^ ((uint64_t)k->kind << 56));
}

static gboolean fault_key_equal(gconstpointer a, gconstpointer b)
{
    const FaultKey *x = a, *y = b;

    return x->kind == y->kind && x->offset == y->offset &&
           !strcmp(x->id, y->id);
}

/* Order of keys: by device id, then by kind, then by offset. */
static int fault_key_order(const FaultKey *x, const FaultKey *y)
{
    int c = strcmp(x->id, y->id);

    if (c) {
        return c < 0 ? -1 : 1;
    }
    if (x->kind != y->kind) {
        return x->kind < y->kind ? -1 : 1;
    }
    return x->offset < y->offset ? -1 : x->offset > y->offset;
}

static gint fault_key_cmp(gconstpointer a, gconstpointer b)
{
    return fault_key_order(*(FaultKey *const *)a, *(FaultKey *const *)b);
}

/* The copy in dev_ids of id; adds it when dev_ids has none. */
static char *intern_id(const char *id)
{
    char *p = g_hash_table_lookup(dev_ids, id);

    if (!p) {
        p = g_strdup(id);
        g_hash_table_add(dev_ids, p);
    }
    return p;
}

/*
 * The draw key of the n-th request of a kind at offset of the device id:
 * h = mix(offset), then h = mix(h ^ c) for each byte c of id, then
 * mix(h ^ n). The kind is in the salt of each draw.
 */
static uint64_t draw_key(const char *id, int64_t offset, uint64_t n)
{
    uint64_t h = mix((uint64_t)offset);

    for (const char *c = id; *c; c++) {
        h = mix(h ^ (uint8_t)*c);
    }
    return mix(h ^ n);
}

/*
 * Caller holds the lock. Sets *key to the draw key of a new request of kind
 * at offset of the device id, with n the count of such requests before it.
 * A request at a negative offset (the block layer refuses it) has n 0 and
 * keeps no count, so each saved key has an offset that the load takes.
 * False when the request needs a new count and key-max counts are in use.
 */
static bool fault_key_next(const char *id, int kind, int64_t offset,
                           uint64_t *key)
{
    FaultKey probe = { (char *)id, kind, offset, 0 };
    FaultKey *k;

    if (offset < 0) {
        *key = draw_key(id, offset, 0);
        return true;
    }
    k = g_hash_table_lookup(fault_keys, &probe);
    if (!k) {
        if (g_hash_table_size(fault_keys) >= model->key_max) {
            return false;
        }
        k = g_new(FaultKey, 1);
        *k = probe;
        k->id = intern_id(id);
        g_hash_table_add(fault_keys, k);
    }
    *key = draw_key(id, offset, k->count++);
    return true;
}

/* The -EIO rate of kind in parts per million. */
static uint64_t fault_ppm(int kind)
{
    return kind == VMS_AIO_READ ? model->eio_read_ppm :
           kind == VMS_AIO_WRITE ? model->eio_write_ppm :
           kind == VMS_AIO_FLUSH ? model->eio_flush_ppm : 0;
}

/* A kind with a draw, so with counts: a fault rate, or jitter-ns set. */
static bool keyed(int kind)
{
    return fault_ppm(kind) || model->jitter_ns;
}

/*
 * The qdev id of the device of blk: its own id, or for a virtio device the
 * id of its transport (virtio-blk-pci). NULL when it has none.
 */
static const char *dev_id(BlockBackend *blk)
{
    DeviceState *dev = blk_get_attached_dev(blk);

    if (dev && !dev->id && dev->parent_bus &&
        object_dynamic_cast(OBJECT(dev), TYPE_VIRTIO_DEVICE)) {
        dev = dev->parent_bus->parent;
    }
    return dev ? dev->id : NULL;
}

/* True when a request fails with -EIO: the seeded draw of its key and kind. */
static bool fault_draw(uint64_t key, int kind)
{
    return mix(mix(model->seed + FAULT_SALT + kind) ^ key) % PPM <
           fault_ppm(kind);
}

/*
 * Units of a write at offset of bytes bytes: the atomic units of the disk it
 * touches. Unit j is the j-th of them from the lowest.
 */
static int64_t units_of(int64_t offset, int64_t bytes)
{
    int64_t u = model->atomic_bytes;

    return bytes <= 0 ? 0 : (offset + bytes - 1) / u - offset / u + 1;
}

/*
 * True when unit j of n keeps the new bytes in a torn write of draw t: bit 0
 * of mix(t + j). When the bits keep all units, the last one is lost; when
 * they keep none, the first one is kept. The crash model of the controller
 * (orrery src/diskcrash.zig) uses the same rule.
 */
static bool torn_keeps(uint64_t t, int64_t j, int64_t n)
{
    bool all = true, none = true;

    for (int64_t i = 0; i < n && (all || none); i++) {
        bool k = mix(t + i) & 1;

        all = all && k;
        none = none && !k;
    }
    if (all) {
        return j != n - 1;
    }
    if (none) {
        return j == 0;
    }
    return mix(t + j) & 1;
}

static const char *const fate_names[] = { "kept", "lost", "torn" };

/*
 * Fate of the failed write of draw key "key", torn only with two units or
 * more. With the
 * split not set: draw % 3. Else p = draw % PPM gives lost for p below
 * eio-write-lost-ppm, torn for p below the sum of the two, else kept.
 */
static int fate_draw(uint64_t key, int64_t units, uint64_t *draw)
{
    uint64_t lost = model->eio_write_lost_ppm;
    uint64_t p;
    int f;

    *draw = mix(mix(model->seed + FATE_SALT) ^ key);
    if (lost == FATE_SPLIT_UNSET) {
        f = *draw % 3;
    } else {
        p = *draw % PPM;
        f = p < lost ? FATE_LOST :
            p < lost + model->eio_write_torn_ppm ? FATE_TORN : FATE_KEPT;
    }
    return f == FATE_TORN && units < 2 ? FATE_KEPT : f;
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

/* True while a copy of "bytes" more bytes of write data is over the limit. */
static bool copy_full(int64_t bytes)
{
    uint64_t held;

    qemu_mutex_lock(&lock);
    held = copy_total;
    qemu_mutex_unlock(&lock);
    return held && held + bytes > model->undo_max_mib * MiB;
}

#ifdef CONFIG_VMS_TEST_HOOKS
/*
 * Caller holds the lock. With VMS_AIO_HOLD_FIFO set, the trace line
 * "hook <what> seq=<n>", with " on=<m>" when on is set.
 */
static void hold_line(const char *what, const Entry *e, const Entry *on)
{
    if (!getenv("VMS_AIO_HOLD_FIFO") || !trace_on()) {
        return;
    }
    fprintf(trace, "hook %s seq=%" PRIu64, what, e->seq);
    if (on) {
        fprintf(trace, " on=%" PRIu64, on->seq);
    }
    fputc('\n', trace);
    fflush(trace);
}
#endif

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
    if (e->undo || e->undo_due) {
        qemu_mutex_lock(&lock);
        undo_total -= e->bytes;
        qemu_mutex_unlock(&lock);
        g_free(e->undo);
    }
    g_free(e);
}

static void dirty_count_add(BlockBackend *blk, int delta)
{
    guint n = GPOINTER_TO_UINT(g_hash_table_lookup(dirty_count, blk)) + delta;

    if (n) {
        g_hash_table_insert(dirty_count, blk, GUINT_TO_POINTER(n));
    } else {
        g_hash_table_remove(dirty_count, blk);
    }
}

/* Caller holds the lock. Appends d, which holds its undo bytes, to the list. */
static void dirty_push_locked(Dirty *d)
{
    dirty_total += d->bytes;
    stuck_total += d->stuck ? d->bytes : 0;
    dirty_count_add(d->blk, 1);
    g_queue_push_tail(&dirty, d);
}

static void dirty_free(Dirty *d)
{
    dirty_count_add(d->blk, -1);
    undo_total -= d->bytes;
    dirty_total -= d->bytes;
    stuck_total -= d->stuck ? d->bytes : 0;
    g_free(d->undo);
    g_free(d);
}

/*
 * Caller holds the lock. True when a record of blk before "upto" in the list
 * (an older write) overlaps offset and bytes; with "stuck", only a stuck one.
 */
static bool dirty_under_locked(GList *upto, BlockBackend *blk, int64_t offset,
                               int64_t bytes, bool stuck)
{
    for (GList *l = dirty.head; l != upto; l = l->next) {
        Dirty *d = l->data;

        SCAN_STEP();
        if (d->blk == blk && (!stuck || d->stuck) &&
            d->offset < offset + bytes && offset < d->offset + d->bytes) {
            return true;
        }
    }
    return false;
}

/*
 * A segment tree over the gaps of the sorted offsets "at": leaf i is the
 * range from at[i] to at[i + 1]. Each node holds the least (lo) and the most
 * (hi) value of its leaves and a raise that its children do not have yet
 * (tag). All values start at 0 and only go up.
 */
typedef struct Cover {
    int64_t *at;
    guint n;
    uint64_t *lo;
    uint64_t *hi;
    uint64_t *tag;
} Cover;

static gint offset_cmp(gconstpointer a, gconstpointer b)
{
    int64_t x = *(const int64_t *)a, y = *(const int64_t *)b;

    return x < y ? -1 : x > y;
}

/* Makes c over the offsets in "at", which it takes and sorts. */
static void cover_init(Cover *c, GArray *at)
{
    guint n = 0, leaves;

    g_array_sort(at, offset_cmp);
    for (guint i = 0; i < at->len; i++) {
        if (!n || g_array_index(at, int64_t, i) !=
                  g_array_index(at, int64_t, n - 1)) {
            g_array_index(at, int64_t, n++) = g_array_index(at, int64_t, i);
        }
    }
    c->n = n;
    c->at = (int64_t *)g_array_free(at, FALSE);
    leaves = MAX(n, 2) - 1;
    c->lo = g_new0(uint64_t, 4 * leaves);
    c->hi = g_new0(uint64_t, 4 * leaves);
    c->tag = g_new0(uint64_t, 4 * leaves);
}

static void cover_free(Cover *c)
{
    g_free(c->at);
    g_free(c->lo);
    g_free(c->hi);
    g_free(c->tag);
}

/* Index of offset x, which must be in c. */
static guint cover_index(Cover *c, int64_t x)
{
    guint l = 0, r = c->n;

    while (l < r) {
        guint m = l + (r - l) / 2;

        if (c->at[m] < x) {
            l = m + 1;
        } else {
            r = m;
        }
    }
    assert(l < c->n && c->at[l] == x);
    return l;
}

static void cover_apply(Cover *c, guint node, uint64_t v)
{
    c->lo[node] = MAX(c->lo[node], v);
    c->hi[node] = MAX(c->hi[node], v);
    c->tag[node] = MAX(c->tag[node], v);
}

/*
 * Raises each leaf in l..r-1 to at least v; with "most" set, gives the most
 * value of those leaves, else the least. Node "node" holds leaves nl..nr-1.
 * A range with no leaf of the node gives the identity value, so a leaf that
 * the walk reaches is always in the range and never pushes its tag.
 */
static uint64_t cover_walk(Cover *c, guint node, guint nl, guint nr,
                           guint l, guint r, uint64_t v, bool most)
{
    guint mid = nl + (nr - nl) / 2;
    uint64_t a, b;

    if (l >= r || r <= nl || nr <= l) {
        return most ? 0 : UINT64_MAX;
    }
    SCAN_STEP();
    if (l <= nl && nr <= r) {
        cover_apply(c, node, v);
        return most ? c->hi[node] : c->lo[node];
    }
    cover_apply(c, 2 * node, c->tag[node]);
    cover_apply(c, 2 * node + 1, c->tag[node]);
    c->tag[node] = 0;
    a = l < mid ? cover_walk(c, 2 * node, nl, mid, l, r, v, most) :
        most ? 0 : UINT64_MAX;
    b = mid < r ? cover_walk(c, 2 * node + 1, mid, nr, l, r, v, most) :
        most ? 0 : UINT64_MAX;
    c->lo[node] = MIN(c->lo[2 * node], c->lo[2 * node + 1]);
    c->hi[node] = MAX(c->hi[2 * node], c->hi[2 * node + 1]);
    return most ? MAX(a, b) : MIN(a, b);
}

/*
 * Raises each leaf of the bytes of d to at least v. Gives the most value of
 * those leaves with "most" set, else the least.
 */
static uint64_t cover_range(Cover *c, Dirty *d, uint64_t v, bool most)
{
    return cover_walk(c, 1, 0, c->n - 1, cover_index(c, d->offset),
                      cover_index(c, d->offset + d->bytes), v, most);
}

typedef struct Rec {
    GList *link;
    Dirty *d;
} Rec;

/* Newer release first. */
static gint rec_cmp(gconstpointer a, gconstpointer b)
{
    const Rec *x = a, *y = b;

    return x->d->rel > y->d->rel ? -1 : x->d->rel < y->d->rel;
}

/*
 * Caller holds the lock. Frees each stuck record of blk that durable records
 * of blk, newer by release and by seq, cover in full. A crash keeps a
 * durable record and undoes from the newest write, so the undo bytes of such
 * a record never reach the crash disk; each other fate depends only on its
 * own seq. The crash disk stays the same, and a guest that writes a block
 * again after a failed flush does not hold undo bytes until the undo limit.
 * The records go from the newest release to the oldest: each leaf holds the
 * highest seq of the durable records over it, so a stuck record is covered
 * when the least of its leaves is above its seq. This pass frees no durable
 * record, so the result does not depend on the order of the frees.
 */
static void dirty_free_covered_locked(BlockBackend *blk)
{
    g_autoptr(GArray) recs = NULL;
    g_autoptr(GPtrArray) covered = NULL;
    GArray *at;
    Cover c;
    bool any = false;

    if (!stuck_total) {
        return;
    }
    recs = g_array_new(FALSE, FALSE, sizeof(Rec));
    for (GList *l = dirty.head; l; l = l->next) {
        Dirty *d = l->data;
        Rec r = { l, d };

        SCAN_STEP();
        if (d->blk == blk && (d->durable || d->stuck)) {
            g_array_append_val(recs, r);
            any = any || d->stuck;
        }
    }
    if (!any) {
        return;
    }
    at = g_array_sized_new(FALSE, FALSE, sizeof(int64_t), 2 * recs->len);
    for (guint i = 0; i < recs->len; i++) {
        Dirty *d = g_array_index(recs, Rec, i).d;
        int64_t end = d->offset + d->bytes;

        g_array_append_val(at, d->offset);
        g_array_append_val(at, end);
    }
    cover_init(&c, at);
    g_array_sort(recs, rec_cmp);
    covered = g_ptr_array_new();
    for (guint i = 0, j; i < recs->len; i = j) {
        uint64_t rel = g_array_index(recs, Rec, i).d->rel;

        /* A record covers only records of a lower rel. */
        for (j = i; j < recs->len && g_array_index(recs, Rec, j).d->rel == rel;
             j++) {
            Rec *r = &g_array_index(recs, Rec, j);

            if (r->d->stuck && cover_range(&c, r->d, 0, false) > r->d->seq) {
                g_ptr_array_add(covered, r->link);
            }
        }
        for (guint k = i; k < j; k++) {
            Dirty *d = g_array_index(recs, Rec, k).d;

            if (d->durable) {
                cover_range(&c, d, d->seq, false);
            }
        }
    }
    cover_free(&c);
    for (guint i = 0; i < covered->len; i++) {
        GList *l = g_ptr_array_index(covered, i);
        Dirty *d = l->data;

        g_queue_delete_link(&dirty, l);
        dirty_free(d);
    }
}

/*
 * The next run of a write of "bytes" bytes at offset, at or after *pos,
 * that the write changed on the image: all bytes for a kept fate, none for a
 * lost fate, each run of the units that torn_keeps keeps for a torn fate of
 * the given draw. Sets *pos and *end to the run; false when no run is left.
 * The host part of a write writes these runs. Only these bytes can be new at a
 * crash: a record of other bytes would keep the undo of an older write from
 * them.
 */
static bool written_run(int64_t offset, int64_t bytes, int fate, uint64_t draw,
                        int64_t *pos, int64_t *end)
{
    int64_t u = model->atomic_bytes;
    int64_t base = offset / u, n, j;

    if (*pos >= bytes || fate == FATE_LOST) {
        return false;
    }
    if (fate == FATE_KEPT) {
        *end = bytes;
        return true;
    }
    n = units_of(offset, bytes);
    j = (offset + *pos) / u - base;
    while (j < n && !torn_keeps(draw, j, n)) {
        j++;
    }
    if (j == n) {
        return false;
    }
    *pos = MAX(*pos, (base + j) * u - offset);
    while (j < n && torn_keeps(draw, j, n)) {
        j++;
    }
    *end = MIN(bytes, (base + j) * u - offset);
    return true;
}

/*
 * Caller holds the lock. A released write with undo bytes stays volatile
 * until a flush covers it; the entry gives the undo bytes of each run that
 * it wrote (written_run) to the dirty list and frees the rest. A good FUA
 * write is durable and is a record only over an older record: it keeps the
 * undo of that write from going under it at a crash. A failed write is
 * volatile even with FUA: only a later good flush makes its bytes durable.
 */
static void dirty_add_locked(Entry *e)
{
    int64_t pos, end, held = 0;
    bool fua = e->fua && e->ret == 0, durable = false;

    ++released;
    for (pos = 0; written_run(e->offset, e->bytes, e->fate, e->draw, &pos,
                              &end); pos = end) {
        Dirty *d;

        if (fua && (!g_hash_table_contains(dirty_count, e->blk) ||
                       !dirty_under_locked(NULL, e->blk, e->offset + pos,
                                           end - pos, false))) {
            continue;
        }
        d = g_new0(Dirty, 1);
        d->blk = e->blk;
        d->seq = e->seq;
        d->rel = released;
        d->offset = e->offset + pos;
        d->bytes = end - pos;
        d->durable = fua;
        d->undo = d->bytes == e->bytes ? g_steal_pointer(&e->undo)
                                       : g_memdup2(e->undo + pos, d->bytes);
        held += d->bytes;
        durable = durable || d->durable;
        dirty_push_locked(d);
    }
    undo_total -= e->bytes - held;
    g_free(e->undo);
    e->undo = NULL;
    if (durable) {
        dirty_free_covered_locked(e->blk);
    }
}

/*
 * Makes c over the offsets of the records of blk from l to the list end, for
 * the stuck ranges of a flush walk.
 */
static void stuck_init(Cover *c, GList *l, BlockBackend *blk)
{
    GArray *at = g_array_new(FALSE, FALSE, sizeof(int64_t));

    for (; l; l = l->next) {
        Dirty *d = l->data;
        int64_t end = d->offset + d->bytes;

        SCAN_STEP();
        if (d->blk == blk) {
            g_array_append_val(at, d->offset);
            g_array_append_val(at, end);
        }
    }
    cover_init(c, at);
}

/* True when a stuck range in c overlaps d. */
static bool over_stuck(Cover *c, Dirty *d)
{
    return c->at && cover_range(c, d, 0, true) > 0;
}

/*
 * Caller holds the lock. A flush of blk covers each write of blk released
 * before the flush was submitted. Without an error it drops them, but a
 * stuck write stays, and a write over a stuck write stays as durable. With
 * an error (ok false) it marks them stuck. "upto" UINT64_MAX with ok drops
 * all records of blk.
 */
static void dirty_flush_locked(BlockBackend *blk, uint64_t upto, bool ok)
{
    /*
     * A leaf above 0 is under a stuck record of blk before l. It is made at
     * the first stuck record: the common case has none.
     */
    Cover stuck = { 0 };
    GList *l = dirty.head;
    bool all = upto == UINT64_MAX;

    while (l) {
        GList *next = l->next;
        Dirty *d = l->data;

        SCAN_STEP();
        if (d->blk == blk && d->rel <= upto) {
            if (!ok) {
                stuck_total += d->durable || d->stuck ? 0 : d->bytes;
                d->stuck = d->stuck || !d->durable;
            } else if (!all && (d->stuck || over_stuck(&stuck, d))) {
                d->durable = !d->stuck;
            } else {
                g_queue_delete_link(&dirty, l);
                dirty_free(d);
                l = next;
                continue;
            }
        }
        if (ok && !all && d->blk == blk && d->stuck) {
            if (!stuck.at) {
                stuck_init(&stuck, l, blk);
            }
            cover_range(&stuck, d, 1, true);
        }
        l = next;
    }
    cover_free(&stuck);
    if (!all) {
        dirty_free_covered_locked(blk);
    }
}

/* Model state after the release of e: a write turns dirty, a flush covers. */
static void released_one(Entry *e)
{
    qemu_mutex_lock(&lock);
    if (e->undo && e->kind == VMS_AIO_WRITE) {
        dirty_add_locked(e);
    } else if (e->kind == VMS_AIO_FLUSH) {
        dirty_flush_locked(e->blk, e->upto, e->ret == 0);
    }
    qemu_mutex_unlock(&lock);
}

/* The guest-visible part of a virtio-blk completion, for a restored entry. */
static void complete_restored(Entry *e)
{
    uint8_t status = e->ret && !e->ignored ? VIRTIO_BLK_S_IOERR
                                           : VIRTIO_BLK_S_OK;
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
        /* At the release, not at the host completion: a virtual time. */
        if (e->host_ret < 0) {
            fprintf(trace, "host-error seq=%" PRIu64 " kind=%d ret=%d\n",
                    e->seq, e->kind, e->host_ret);
        }
        fflush(trace);
    }
    if (e->acb) {
        e->cb(e->opaque, e->ret);
        qemu_aio_unref(e->acb);
    } else {
        complete_restored(e);
    }
    released_one(e);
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

/* Ends QEMU with status code; "kind" names the cause class in the message. */
static void model_exit(BlockBackend *blk, const char *kind, const char *what,
                       const char *why, int code)
{
    DeviceState *dev = blk_get_attached_dev(blk);

    /*
     * Not error_report: in an HMP command it writes to the monitor, and the
     * exit drops that output.
     */
    fprintf(stderr, "%s: vms: %s vms-aio-model: %s on blk=%s dev=%s: %s\n",
            g_get_prgname(), kind, what, blk_name(blk),
            dev ? object_get_typename(OBJECT(dev)) : "none", why);
    exit(code);
}

/* Ends QEMU for a request that the model cannot handle under strict=on. */
static void strict_exit(BlockBackend *blk, const char *what, const char *why)
{
    model_exit(blk, "strict", what, why, VMS_AIO_EXIT_STRICT);
}

/* Ends QEMU for a host I/O error: a host fault, not a model limit. */
static void host_io_exit(BlockBackend *blk, const char *what, const char *why)
{
    model_exit(blk, "host I/O error in", what, why, VMS_AIO_EXIT_HOST_IO);
}

/*
 * The bytes of blk at offset before a write, read below the backend, so the
 * read does not enter the model or wait for a drained backend. It runs in
 * the coroutine of the write, before the host write: the submit does not
 * wait for it, and a request over the write waits at its submit until the
 * host part of the write (this read included) is finished.
 */
static uint8_t *coroutine_fn undo_read(BlockBackend *blk, int64_t offset,
                                       int64_t bytes)
{
    uint8_t *buf = g_malloc(bytes);
    int ret;

    GRAPH_RDLOCK_GUARD();
    ret = bdrv_co_pread((BdrvChild *)blk_root(blk), offset, bytes, buf, 0);
    if (ret < 0) {
        g_free(buf);
        host_io_exit(blk, "undo read for a crash cut", strerror(-ret));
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

    vms_aio_submit(n, n->offset, n->bytes, VMS_AIO_WRITE, false, n->blk,
                   nest_cb, NULL);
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
                    bool fua, BlockBackend *blk,
                    void (*cb)(void *opaque, int ret), void *opaque)
{
    Entry *e, *x;
    DeviceState *dev;
    const char *why, *id;
    uint64_t lat, key;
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
    id = dev_id(blk);
    if (!id) {
        if (strict) {
            strict_exit(blk, "kept request", "no device id (the fault and "
                        "jitter draws are keyed on it)");
        }
        id = "";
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
    e->fua = fua && kind == VMS_AIO_WRITE;
    e->vcpu = current_cpu != NULL;
    e->blk = blk;
    e->cb = cb;
    e->opaque = opaque;
    e->vdev = dev && object_dynamic_cast(OBJECT(dev), TYPE_VIRTIO_DEVICE) ?
              VIRTIO_DEVICE(dev) : NULL;
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qemu_mutex_lock(&lock);
    e->seq = next_seq++;
    /*
     * A kind with no draw keeps no count. A request at a negative offset
     * draws no fault.
     */
    key = 0;
    if (keyed(kind) && !fault_key_next(id, kind, offset, &key)) {
        g_autofree char *limit = g_strdup_printf(
            "a new draw key over the key-max=%" PRIu64 " limit (one key for "
            "each device id, kind and offset that a request used); use fewer "
            "offsets, or raise key-max", model->key_max);

        qemu_mutex_unlock(&lock);
        strict_exit(blk, "draw key", limit);
    }
    if (fault_ppm(kind) && offset >= 0) {
        e->fault = fault_draw(key, kind);
        if (e->fault && kind == VMS_AIO_WRITE) {
            e->fate = fate_draw(key, units_of(offset, bytes), &e->draw);
        }
    }
    e->upto = released;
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
        lat += mix(mix(model->seed + JITTER_SALT + kind) ^ key) %
               model->jitter_ns;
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
#ifdef CONFIG_VMS_TEST_HOOKS
        {
            Entry *w = overlap_locked(blk, offset, bytes, kind, true);

            if (w) {
                hold_line("wait", e, w);
            }
        }
#endif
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
    if (kind == VMS_AIO_WRITE && bytes > 0) {
        /*
         * The host part copies the data. The wait is host time only: the
         * virtual clock does not move in a submit.
         */
        qemu_mutex_unlock(&lock);
        AIO_WAIT_WHILE_UNLOCKED(NULL, copy_full(bytes));
        qemu_mutex_lock(&lock);
    }
    if (crash_file && kind == VMS_AIO_WRITE && bytes > 0) {
        if (bytes > model->undo_max_mib * MiB - undo_total) {
            g_autofree char *limit = g_strdup_printf(
                "%" PRId64 " bytes over the undo-max-mib=%" PRIu64 " limit "
                "(kept writes hold %" PRIu64 ", unflushed writes %" PRIu64
                ", of them %" PRIu64 " behind a failed flush, which only "
                "newer flushed writes over them free); the guest must flush "
                "more often between cuts, or raise undo-max-mib", bytes,
                model->undo_max_mib,
                undo_total - dirty_total, dirty_total, stuck_total);

            qemu_mutex_unlock(&lock);
            strict_exit(blk, "undo of kept and unflushed writes", limit);
        }
        undo_total += bytes;
        e->undo_due = true;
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
        fprintf(trace, "submit seq=%" PRIu64 " bytes=%" PRId64 " now=%" PRId64
                " deadline=%" PRId64 "%s%s%s kind=%d\n",
                e->seq, bytes, now, e->deadline, e->fault ? " fault=eio" : "",
                e->fault && kind == VMS_AIO_WRITE ? " fate=" : "",
                e->fault && kind == VMS_AIO_WRITE ? fate_names[e->fate] : "",
                kind);
        if (kind == VMS_AIO_WRITE) {
            fprintf(trace, "write seq=%" PRIu64 " offset=%" PRId64 " fua=%d",
                    e->seq, offset, e->fua);
            if (e->fault) {
                fprintf(trace, " draw=%" PRIu64, e->draw);
            }
            fputc('\n', trace);
        } else if (kind == VMS_AIO_READ) {
            fprintf(trace, "read seq=%" PRIu64 " offset=%" PRId64 "\n", e->seq,
                    offset);
        } else if (kind == VMS_AIO_OTHER) {
            fprintf(trace, "other seq=%" PRIu64 " offset=%" PRId64 "\n",
                    e->seq, offset);
        }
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

typedef struct Hold {
    Entry *e;
    int fd;
} Hold;

static void hold_read(void *opaque)
{
    Hold *h = opaque;
    char c;

    if (read(h->fd, &c, 1) != 1) {
        return;
    }
    aio_set_fd_handler(qemu_get_aio_context(), h->fd, NULL, NULL, NULL, NULL,
                       NULL);
    close(h->fd);
    qemu_mutex_lock(&lock);
    hold_line("unhold", h->e, NULL);
    qemu_mutex_unlock(&lock);
    qatomic_store_release(&h->e->ready, true);
    aio_wait_kick();
    g_free(h);
}

/*
 * Negative test only: VMS_AIO_HOLD_FIFO=<path> holds the host completion of
 * the first write until a byte comes on the FIFO at path. The handler is on
 * the main AioContext, so the overlap wait of a submit sees the byte.
 */
static bool hold_start(Entry *e)
{
    static bool used;
    const char *path = getenv("VMS_AIO_HOLD_FIFO");
    Hold *h;
    int fd;

    if (!path || used || e->kind != VMS_AIO_WRITE) {
        return false;
    }
    used = true;
    /* Open for write too: the FIFO then always has a writer and no EOF. */
    fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        error_report("vms: VMS_AIO_HOLD_FIFO '%s': %s", path, strerror(errno));
        exit(1);
    }
    h = g_new0(Hold, 1);
    h->e = e;
    h->fd = fd;
    e->delayed = true;
    qemu_mutex_lock(&lock);
    hold_line("hold", e, NULL);
    qemu_mutex_unlock(&lock);
    aio_set_fd_handler(qemu_get_aio_context(), fd, hold_read, NULL, NULL, NULL,
                       h);
    return true;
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
    e->host_ret = ret;
    e->ret = e->fault ? -EIO : ret;
    /*
     * ret is the host result, apart from the drawn fault: a host error does
     * not replay, also when the model drew a fault for this request. With
     * strict=off, the release traces it from host_ret.
     */
    if (ret < 0 && strict) {
        qemu_mutex_unlock(&lock);
        host_io_exit(e->blk, "request", strerror(-ret));
    }
    qemu_mutex_unlock(&lock);
#ifdef CONFIG_VMS_TEST_HOOKS
    if (hold_start(e)) {
        return true;
    }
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

int coroutine_fn vms_aio_write(void *acb, BlockBackend *blk, int64_t offset,
                               int64_t bytes, QEMUIOVector *qiov,
                               BdrvRequestFlags flags, VmsAioWriteFn *wr)
{
    Entry *e = NULL;
    g_autofree uint8_t *undo = NULL;
    QEMUIOVector local;
    uint8_t *copy = NULL;
    bool due = false;
    int fate = FATE_KEPT;
    uint64_t draw = 0;
    int64_t pos, end;
    int ret = 0, r;

    if (model) {
        qemu_mutex_lock(&lock);
        e = g_hash_table_lookup(table, acb);
        due = e && e->undo_due;
        if (e && qiov) {
            copy_total += bytes;
        }
        qemu_mutex_unlock(&lock);
    }
    if (!e) {
        return wr(blk, offset, bytes, qiov, 0, flags);
    }
    if (qiov) {
        /* Before the first yield, so the guest has not run since the submit. */
        copy = blk_blockalign(blk, bytes);
        qemu_iovec_to_buf(qiov, 0, copy, bytes);
        qemu_iovec_init_buf(&local, copy, bytes);
        qiov = &local;
        flags &= ~BDRV_REQ_REGISTERED_BUF;
    }
    /*
     * A drain that starts from here on waits for the whole host part: a write
     * that queued in the drain would never get ready for the release in it.
     */
    blk_co_start_counted(blk);
    flags |= BDRV_REQ_NO_QUEUE;
    if (due) {
        undo = undo_read(blk, offset, bytes);
    }
    qemu_mutex_lock(&lock);
    /* A cancel frees an entry that is not ready: look it up again. */
    e = g_hash_table_lookup(table, acb);
    if (e && due) {
        e->undo = g_steal_pointer(&undo);
        e->undo_due = false;
    }
    if (e && e->fault) {
        fate = e->fate;
        draw = e->draw;
    }
#ifdef CONFIG_VMS_TEST_HOOKS
    if (e) {
        hold_line("host", e, NULL);
    }
#endif
    qemu_mutex_unlock(&lock);
    if (fate == FATE_KEPT) {
        ret = wr(blk, offset, bytes, qiov, 0, flags);
    } else {
        for (pos = 0; written_run(offset, bytes, fate, draw, &pos, &end);
             pos = end) {
            r = wr(blk, offset + pos, end - pos, qiov, qiov ? pos : 0, flags);
            ret = ret ? ret : r;
        }
    }
    blk_end_counted(blk);
    if (copy) {
        qemu_vfree(copy);
        qemu_mutex_lock(&lock);
        copy_total -= bytes;
        qemu_mutex_unlock(&lock);
        aio_wait_kick();
    }
    return ret;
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

void vms_aio_forget(BlockBackend *blk)
{
    if (!model) {
        return;
    }
    qemu_mutex_lock(&lock);
    dirty_flush_locked(blk, UINT64_MAX, true);
    qemu_mutex_unlock(&lock);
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

/* The device path of a backend, for a saved record. */
static char *blk_path(BlockBackend *blk)
{
    DeviceState *dev = blk_get_attached_dev(blk);

    return dev ? object_get_canonical_path(OBJECT(dev)) : g_strdup("");
}

static void put_str(QEMUFile *f, const char *p)
{
    qemu_put_be32(f, strlen(p));
    qemu_put_buffer(f, (const uint8_t *)p, strlen(p));
}

/*
 * Snapshot record of the queue: the model settings seed, base-ns, per-kib-ns,
 * jitter-ns, eio-read-ppm, eio-write-ppm, eio-flush-ppm, atomic-bytes,
 * undo-max-mib, eio-write-lost-ppm, eio-write-torn-ppm (UINT64_MAX both when
 * the split is not set) and key-max as u64 each, next_seq u64, fault_total u64,
 * released u64, the fault keys (count u32, then per device id, kind and offset
 * in ascending order: device id (u32 length and bytes), kind u32, offset u64,
 * request count u64), count u32, then per entry in queue order: seq u64,
 * deadline u64, ret u32 (the guest result), device path (u32 length and
 * bytes), queue index u32, head u32, in_len u32, status address u64, offset
 * u64, bytes u64, kind u32, fua u8, upto u64, fault u8 (1 only for a fault in
 * fault_total), ignored u8 (the error policy ignores ret, so the guest sees
 * success), fate u8 (FATE_*: what the host part wrote) and its draw u64, host
 * ret u32 (the host result), undo length u64 (0 or bytes) and the undo
 * bytes. Then the unflushed writes: count u32, per
 * write device path, seq u64, rel u64, offset u64, bytes u64, durable u8, stuck
 * u8 and the undo bytes. Then the write cache modes: count u32, per virtio-blk
 * disk device path and mode u8 (1: on). A load counts each restored fault: the
 * saved fault_total holds it.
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
    bool ignored = e->ignored;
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
        if (e->ret) {
            uint32_t type = virtio_ldl_p(vdev, &req->out.type) &
                            ~VIRTIO_BLK_T_BARRIER;
            BlockErrorAction action =
                blk_get_error_action(e->blk, type == VIRTIO_BLK_T_IN, -e->ret);

            if (action == BLOCK_ERROR_ACTION_STOP) {
                error_setg(errp, "vms: request seq=%" PRIu64 " failed with "
                           "error policy stop; save is not supported", e->seq);
                return false;
            }
            ignored = action == BLOCK_ERROR_ACTION_IGNORE;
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
    qemu_put_be32(f, e->ret);
    put_str(f, path);
    qemu_put_be32(f, virtio_get_queue_index(vq));
    qemu_put_be32(f, head);
    qemu_put_be32(f, in_len);
    qemu_put_be64(f, status_addr);
    qemu_put_be64(f, e->offset);
    qemu_put_be64(f, e->bytes);
    qemu_put_be32(f, e->kind);
    qemu_put_byte(f, e->fua);
    qemu_put_be64(f, e->upto);
    /* ret holds the fault; the byte only keeps the count consistent. */
    qemu_put_byte(f, e->fault && e->counted);
    qemu_put_byte(f, ignored);
    qemu_put_byte(f, e->fate);
    qemu_put_be64(f, e->draw);
    qemu_put_be32(f, e->host_ret);
    qemu_put_be64(f, e->undo ? e->bytes : 0);
    if (e->undo) {
        qemu_put_buffer(f, e->undo, e->bytes);
    }
    return true;
}

/* Caller holds the lock. Appends one crash file record. */
static void crash_put(GByteArray *b, uint64_t seq, int64_t offset,
                      int64_t bytes, uint32_t flags, const uint8_t *undo)
{
    uint8_t w[8];

    stq_le_p(w, seq);
    g_byte_array_append(b, w, 8);
    stq_le_p(w, offset);
    g_byte_array_append(b, w, 8);
    stq_le_p(w, bytes);
    g_byte_array_append(b, w, 8);
    stl_le_p(w, flags);
    g_byte_array_append(b, w, 4);
    g_byte_array_append(b, undo, bytes);
}

/*
 * Caller holds the lock. The crash file bytes: the kept writes and the
 * unflushed writes with their undo bytes, so a crash restore can lose or
 * tear them on a copy of the disk. A kept write has a record for each run
 * that it wrote (written_run) only.
 */
static GByteArray *crash_bytes(void)
{
    GByteArray *b = g_byte_array_new();
    uint32_t n = 0;
    uint8_t w[4];

    g_byte_array_append(b, (const uint8_t *)CRASH_MAGIC, 8);
    stl_le_p(w, CRASH_VERSION);
    g_byte_array_append(b, w, 4);
    g_byte_array_append(b, w, 4);
    for (GList *l = queue; l; l = l->next) {
        Entry *e = l->data;
        int64_t pos, end;

        for (pos = 0; e->undo && written_run(e->offset, e->bytes, e->fate,
                                            e->draw, &pos, &end); pos = end) {
            crash_put(b, e->seq, e->offset + pos, end - pos, 0,
                      e->undo + pos);
            n++;
        }
    }
    for (GList *l = dirty.head; l; l = l->next) {
        Dirty *d = l->data;

        crash_put(b, d->seq, d->offset, d->bytes,
                  CRASH_ACKED | (d->durable ? CRASH_DURABLE : 0), d->undo);
        n++;
    }
    stl_le_p(b->data + 12, n);
    return b;
}

/* Caller holds the lock. Writes the fault keys in ascending order. */
static void fault_keys_save(QEMUFile *f)
{
    g_autoptr(GPtrArray) keys = g_ptr_array_new();
    GHashTableIter it;
    gpointer k;

    g_hash_table_iter_init(&it, fault_keys);
    while (g_hash_table_iter_next(&it, &k, NULL)) {
        g_ptr_array_add(keys, k);
    }
    g_ptr_array_sort(keys, fault_key_cmp);
    qemu_put_be32(f, keys->len);
    for (guint i = 0; i < keys->len; i++) {
        FaultKey *p = g_ptr_array_index(keys, i);

        put_str(f, p->id);
        qemu_put_be32(f, p->kind);
        qemu_put_be64(f, p->offset);
        qemu_put_be64(f, p->count);
    }
}

/* True when blk is the disk of a virtio-blk device. */
static bool is_virtio_blk(BlockBackend *blk)
{
    DeviceState *dev = blk_get_attached_dev(blk);

    return dev && object_dynamic_cast(OBJECT(dev), TYPE_VIRTIO_BLK);
}

/*
 * The write cache mode of each virtio-blk disk. The guest can change it in the
 * device config, and the virtio-blk section does not carry it.
 */
static void wce_save(QEMUFile *f)
{
    uint32_t n = 0;

    for (BlockBackend *b = blk_all_next(NULL); b; b = blk_all_next(b)) {
        n += is_virtio_blk(b);
    }
    qemu_put_be32(f, n);
    for (BlockBackend *b = blk_all_next(NULL); b; b = blk_all_next(b)) {
        if (is_virtio_blk(b)) {
            g_autofree char *path = blk_path(b);

            put_str(f, path);
            qemu_put_byte(f, blk_enable_write_cache(b));
        }
    }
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
    g_autoptr(GByteArray) crash = NULL;
    unsigned n = 0, dirty_n;
    uint64_t stuck = 0;
    G_GNUC_UNUSED uint64_t steps = 0;

    qemu_mutex_lock(&lock);
    dirty_n = dirty.length;
    if (!skip) {
        n = g_list_length(queue);
    }
    qemu_put_be64(f, model->seed);
    qemu_put_be64(f, model->base_ns);
    qemu_put_be64(f, model->per_kib_ns);
    qemu_put_be64(f, model->jitter_ns);
    qemu_put_be64(f, model->eio_read_ppm);
    qemu_put_be64(f, model->eio_write_ppm);
    qemu_put_be64(f, model->eio_flush_ppm);
    qemu_put_be64(f, model->atomic_bytes);
    qemu_put_be64(f, model->undo_max_mib);
    qemu_put_be64(f, model->eio_write_lost_ppm);
    qemu_put_be64(f, model->eio_write_torn_ppm);
    qemu_put_be64(f, model->key_max);
    qemu_put_be64(f, next_seq);
    qemu_put_be64(f, fault_total);
    qemu_put_be64(f, released);
    fault_keys_save(f);
    qemu_put_be32(f, n);
    for (GList *l = queue; l && n; l = l->next) {
        if (!save_entry(f, l->data, errp)) {
            qemu_mutex_unlock(&lock);
            return false;
        }
    }
    qemu_put_be32(f, dirty.length);
    for (GList *l = dirty.head; l; l = l->next) {
        Dirty *d = l->data;
        g_autofree char *path = blk_path(d->blk);

        put_str(f, path);
        qemu_put_be64(f, d->seq);
        qemu_put_be64(f, d->rel);
        qemu_put_be64(f, d->offset);
        qemu_put_be64(f, d->bytes);
        qemu_put_byte(f, d->durable);
        qemu_put_byte(f, d->stuck);
        qemu_put_buffer(f, d->undo, d->bytes);
        stuck += d->stuck ? d->bytes : 0;
    }
    if (crash_file) {
        crash = crash_bytes();
    }
#ifdef CONFIG_VMS_TEST_HOOKS
    steps = scan_steps;
#endif
    qemu_mutex_unlock(&lock);
    wce_save(f);
    /* The file write can be slow: it runs without the lock. */
#ifdef CONFIG_VMS_TEST_HOOKS
    /* Negative test only: VMS_AIO_CRASH_LOCK_CHECK fails a write under lock. */
    if (crash && getenv("VMS_AIO_CRASH_LOCK_CHECK")) {
        if (qemu_mutex_trylock(&lock)) {
            error_setg(errp, "vms: crash file write with the model lock held");
            return false;
        }
        qemu_mutex_unlock(&lock);
    }
#endif
    if (crash && !g_file_set_contents(crash_file, (const char *)crash->data,
                                      crash->len, NULL)) {
        error_setg(errp, "vms: write crash file '%s'", crash_file);
        return false;
    }
    if (trace_on()) {
        fprintf(trace, "save now=%" PRId64 " next_seq=%" PRIu64
                " kept=%u dirty=%u stuck=%" PRIu64 "%s",
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), next_seq, n, dirty_n,
                stuck, skip ? " skipped" : "");
#ifdef CONFIG_VMS_TEST_HOOKS
        fprintf(trace, " steps=%" PRIu64, steps);
#endif
        fputc('\n', trace);
        fflush(trace);
    }
    return true;
}

/* Reads a device path of at most 4096 bytes; NULL on a longer one. */
static char *get_path(QEMUFile *f, Error **errp)
{
    uint32_t len = qemu_get_be32(f);
    char *path;

    if (len > 4096) {
        error_setg(errp, "vms: device path of %u bytes in snapshot", len);
        return NULL;
    }
    path = g_malloc0(len + 1);
    qemu_get_buffer(f, (uint8_t *)path, len);
    return path;
}

/* Caller holds the lock. Loads the unflushed writes of a snapshot. */
static bool dirty_load_locked(QEMUFile *f, Error **errp)
{
    uint32_t n = qemu_get_be32(f);

    for (uint32_t i = 0; i < n; i++) {
        g_autofree char *path = get_path(f, errp);
        Dirty *d;
        Object *obj;
        uint64_t seq, rel, offset, bytes;
        bool durable, stuck;

        if (!path) {
            return false;
        }
        seq = qemu_get_be64(f);
        rel = qemu_get_be64(f);
        offset = qemu_get_be64(f);
        bytes = qemu_get_be64(f);
        durable = qemu_get_byte(f);
        stuck = qemu_get_byte(f);
        obj = object_resolve_path_type(path, TYPE_VIRTIO_BLK, NULL);
        if (!obj || offset > INT64_MAX || !bytes ||
            bytes > INT64_MAX - offset || (durable && stuck) ||
            offset % BDRV_SECTOR_SIZE || bytes % BDRV_SECTOR_SIZE ||
            bytes > BDRV_REQUEST_MAX_BYTES || rel > released ||
            bytes > model->undo_max_mib * MiB - undo_total) {
            error_setg(errp, "vms: unflushed write seq=%" PRIu64 " at %" PRIu64
                       " of %" PRIu64 " bytes on '%s' in snapshot", seq,
                       offset, bytes, path);
            return false;
        }
        d = g_new0(Dirty, 1);
        d->blk = VIRTIO_BLK(obj)->blk;
        d->seq = seq;
        d->rel = rel;
        d->offset = offset;
        d->bytes = bytes;
        d->durable = durable;
        d->stuck = stuck;
        d->undo = g_malloc(bytes);
        qemu_get_buffer(f, d->undo, bytes);
        undo_total += bytes;
        dirty_push_locked(d);
    }
    return true;
}

/*
 * Sets the write cache mode of each virtio-blk disk. No later step of the load
 * or the start changes it: virtio-blk sets it at a reset, and at a status
 * write of a guest without VIRTIO_BLK_F_CONFIG_WCE, which cannot change it.
 */
static bool wce_load(QEMUFile *f, Error **errp)
{
    uint32_t n = qemu_get_be32(f);

    for (uint32_t i = 0; i < n; i++) {
        g_autofree char *path = get_path(f, errp);
        uint8_t wce;
        Object *obj;

        if (!path) {
            return false;
        }
        wce = qemu_get_byte(f);
        obj = object_resolve_path_type(path, TYPE_VIRTIO_BLK, NULL);
        if (!obj || wce > 1) {
            error_setg(errp, "vms: write cache mode %u of '%s' in snapshot",
                       wce, path);
            return false;
        }
        blk_set_enable_write_cache(VIRTIO_BLK(obj)->blk, wce);
    }
    return true;
}

/*
 * Caller holds the lock. Replaces the fault keys with those of a snapshot:
 * at most key-max, in ascending order, each of a kind with a draw and a
 * count above 0.
 */
static bool fault_keys_load(QEMUFile *f, Error **errp)
{
    uint32_t n = qemu_get_be32(f);
    FaultKey *last = NULL;

    g_hash_table_remove_all(fault_keys);
    g_hash_table_remove_all(dev_ids);
    if (n > model->key_max) {
        error_setg(errp, "vms: %u fault keys in snapshot, key-max=%" PRIu64,
                   n, model->key_max);
        return false;
    }
    for (uint32_t i = 0; i < n; i++) {
        uint32_t len = qemu_get_be32(f);
        g_autofree char *id = NULL;
        FaultKey *k;
        uint32_t kind;
        uint64_t offset;

        if (len > 4096) {
            error_setg(errp, "vms: fault key id of %u bytes in snapshot", len);
            return false;
        }
        id = g_malloc0(len + 1);
        qemu_get_buffer(f, (uint8_t *)id, len);
        kind = qemu_get_be32(f);
        offset = qemu_get_be64(f);
        k = g_new0(FaultKey, 1);
        k->id = id;
        k->kind = kind;
        k->offset = offset;
        k->count = qemu_get_be64(f);
        if (strlen(id) != len || kind > VMS_AIO_FLUSH || !keyed(kind) ||
            offset > INT64_MAX || !k->count ||
            (last && fault_key_order(last, k) >= 0)) {
            error_setg(errp, "vms: fault key id=%s kind=%u offset=%" PRIu64
                       " count=%" PRIu64 " in snapshot", id, kind, offset,
                       k->count);
            g_free(k);
            return false;
        }
        k->id = intern_id(id);
        last = k;
        g_hash_table_add(fault_keys, k);
    }
    return true;
}

static bool queue_load(QEMUFile *f, void *pv, size_t size,
                       const VMStateField *field, Error **errp)
{
    static const char *const names[] = {
        "seed", "base-ns", "per-kib-ns", "jitter-ns", "eio-read-ppm",
        "eio-write-ppm", "eio-flush-ppm", "atomic-bytes", "undo-max-mib",
        "eio-write-lost-ppm", "eio-write-torn-ppm", "key-max"
    };
    const uint64_t here[] = {
        model->seed, model->base_ns, model->per_kib_ns, model->jitter_ns,
        model->eio_read_ppm, model->eio_write_ppm, model->eio_flush_ppm,
        model->atomic_bytes, model->undo_max_mib, model->eio_write_lost_ppm,
        model->eio_write_torn_ppm, model->key_max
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
    released = qemu_get_be64(f);
    if (!fault_keys_load(f, errp)) {
        qemu_mutex_unlock(&lock);
        return false;
    }
    n = qemu_get_be32(f);
    for (unsigned i = 0; i < n; i++) {
        Entry *e = g_new0(Entry, 1);
        uint32_t qidx;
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
        path = get_path(f, errp);
        if (!path) {
            goto fail;
        }
        qidx = qemu_get_be32(f);
        e->head = qemu_get_be32(f);
        e->in_len = qemu_get_be32(f);
        e->status_addr = qemu_get_be64(f);
        offset = qemu_get_be64(f);
        bytes = qemu_get_be64(f);
        e->kind = qemu_get_be32(f);
        e->fua = qemu_get_byte(f);
        e->upto = qemu_get_be64(f);
        e->fault = qemu_get_byte(f);
        e->ignored = qemu_get_byte(f);
        e->fate = qemu_get_byte(f);
        e->draw = qemu_get_be64(f);
        e->host_ret = (int32_t)qemu_get_be32(f);
        e->counted = true;
        undo = qemu_get_be64(f);
        /* Only a write has a fate other than kept; torn needs two units. */
        if (offset > INT64_MAX || bytes > BDRV_REQUEST_MAX_BYTES ||
            e->fate > FATE_TORN ||
            (e->fate != FATE_KEPT && e->kind != VMS_AIO_WRITE) ||
            (e->fate == FATE_TORN && units_of(offset, bytes) < 2) ||
            (undo && undo != bytes) || e->upto > released ||
            undo > model->undo_max_mib * MiB - undo_total) {
            error_setg(errp, "vms: request seq=%" PRIu64 " at %" PRIu64
                       " of %" PRIu64 " bytes, undo %" PRIu64 " in snapshot",
                       e->seq, offset, bytes, undo);
            goto fail;
        }
        /* ret is -EIO (a drawn fault) or the host result. */
        if (e->host_ret > 0 || (e->ret != e->host_ret && e->ret != -EIO)) {
            error_setg(errp, "vms: request seq=%" PRIu64 " with ret %d and "
                       "host ret %d in snapshot", e->seq, e->ret, e->host_ret);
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
    if (!dirty_load_locked(f, errp)) {
        qemu_mutex_unlock(&lock);
        return false;
    }
    arm_locked();
    qemu_mutex_unlock(&lock);
    if (!wce_load(f, errp)) {
        return false;
    }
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
    .version_id = 13,
    .minimum_version_id = 13,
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
 * The stop at shutdown is after the trace end (see trace_on). A start after
 * a shutdown starts the trace again.
 */
static void state_change(void *opaque, bool running, RunState state)
{
    if (running) {
        shut = false;
    }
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
    if (o->s.eio_read_ppm > PPM || o->s.eio_write_ppm > PPM ||
        o->s.eio_flush_ppm > PPM) {
        error_setg(errp, "vms: vms-aio-model eio-read-ppm, eio-write-ppm and "
                   "eio-flush-ppm must be at most %d", PPM);
        return;
    }
    if (o->s.eio_write_lost_ppm != FATE_SPLIT_UNSET ||
        o->s.eio_write_torn_ppm != FATE_SPLIT_UNSET) {
        /* One of the two set: the other is 0. */
        if (o->s.eio_write_lost_ppm == FATE_SPLIT_UNSET) {
            o->s.eio_write_lost_ppm = 0;
        }
        if (o->s.eio_write_torn_ppm == FATE_SPLIT_UNSET) {
            o->s.eio_write_torn_ppm = 0;
        }
        if (o->s.eio_write_lost_ppm > PPM ||
            o->s.eio_write_torn_ppm > PPM - o->s.eio_write_lost_ppm) {
            error_setg(errp, "vms: vms-aio-model eio-write-lost-ppm plus "
                       "eio-write-torn-ppm must be at most %d", PPM);
            return;
        }
    }
    if (!o->s.atomic_bytes) {
        o->s.atomic_bytes = 512;
    }
    if (o->s.atomic_bytes < 512 || o->s.atomic_bytes > MiB ||
        !is_power_of_2(o->s.atomic_bytes)) {
        error_setg(errp, "vms: vms-aio-model atomic-bytes must be a power of "
                   "two from 512 to %d", (int)MiB);
        return;
    }
    if (!o->s.undo_max_mib) {
        o->s.undo_max_mib = 64;
    }
    if (o->s.undo_max_mib > MAX_UNDO_MIB) {
        error_setg(errp, "vms: vms-aio-model undo-max-mib must be at most %d",
                   MAX_UNDO_MIB);
        return;
    }
    if (!o->s.key_max) {
        o->s.key_max = DEFAULT_KEY_MAX;
    }
    if (o->s.key_max > MAX_KEY_MAX) {
        error_setg(errp, "vms: vms-aio-model key-max must be at most %d",
                   MAX_KEY_MAX);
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
    dirty_count = g_hash_table_new(g_direct_hash, g_direct_equal);
    fault_keys = g_hash_table_new_full(fault_key_hash, fault_key_equal,
                                       g_free, NULL);
    dev_ids = g_hash_table_new_full(g_str_hash, g_str_equal, g_free, NULL);
    strict = o->strict;
    if (o->crash_file && *o->crash_file) {
        crash_file = o->crash_file;
    }
    model = &o->s;
    vms_vring_register();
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
        { "eio-flush-ppm", offsetof(VmsAioModel, eio_flush_ppm) },
        { "atomic-bytes", offsetof(VmsAioModel, atomic_bytes) },
        { "undo-max-mib", offsetof(VmsAioModel, undo_max_mib) },
        { "eio-write-lost-ppm", offsetof(VmsAioModel, eio_write_lost_ppm) },
        { "eio-write-torn-ppm", offsetof(VmsAioModel, eio_write_torn_ppm) },
        { "key-max", offsetof(VmsAioModel, key_max) },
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

static void model_init(Object *obj)
{
    VmsAioModelObject *o = VMS_AIO_MODEL(obj);

    o->s.eio_write_lost_ppm = FATE_SPLIT_UNSET;
    o->s.eio_write_torn_ppm = FATE_SPLIT_UNSET;
}

static const TypeInfo model_info = {
    .name = TYPE_VMS_AIO_MODEL,
    .parent = TYPE_OBJECT,
    .instance_size = sizeof(VmsAioModelObject),
    .instance_init = model_init,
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
