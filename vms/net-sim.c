/*
 * Virtual-time network link to an external controller. See net-sim.h.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include <poll.h>
#include "qemu/timer.h"
#include "qemu/iov.h"
#include "qemu/cutils.h"
#include "qemu/sockets.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qom/object_interfaces.h"
#include "hw/core/qdev.h"
#include "hw/core/cpu.h"
#include "system/runstate.h"
#include "hw/virtio/virtio.h"
#include "migration/vmstate.h"
#include "migration/qemu-file-types.h"
#include "vms/aio-sim.h"
#include "vms/icount-sim.h"
#include "vms/net-sim.h"
#include "vms/timer-sim.h"
#include "vms/vring-sim.h"

enum {
    MSG_HELLO = 1,
    MSG_GO = 2,
    MSG_DONE = 3,
    MSG_BYE = 4,
    MSG_SNAP = 5,
    MSG_SNAPPED = 6,
    MSG_RESTORE = 7,
    VERSION = 5,
    HELLO_RESTORE = 1,
    /* Waits that need no running slice: the first GO, RESTORE, a GO at resume. */
    START_WAIT_MS = 600 * 1000,
    /* A barrier wait is at least this long, and at least this many slices. */
    BARRIER_WAIT_MIN_MS = 60 * 1000,
    BARRIER_WAIT_SLICES = 100,
    /* A wait looks for a host signal at least this often. */
    WAIT_STEP_MS = 100,
    MAX_FRAME = 65536,
    /* Per-slice limits keep DONE well inside its u32 length. */
    MAX_SLICE_FRAMES = 4096,
    MAX_SLICE_BYTES = 16 * 1024 * 1024,
    /* Frames that wait for the NIC: one full receive ring of the largest size. */
    MAX_NIC_FRAMES = VIRTQUEUE_MAX_SIZE,
};

typedef struct Rx {
    int64_t t;
    uint32_t src_vm;
    uint64_t src_seq;
    uint32_t len;
    uint8_t buf[];
} Rx;

/* Set once at object completion, before the hubs exist; never cleared. */
static bool enabled;
static char *sock_path;
static uint32_t vm_id;
static int hub;
static int fd = -1;
static FILE *trace;
static NetClientState *port_nc;
static QEMUTimer *barrier;
static QEMUTimer *rx_timer;
static int64_t until;
static GQueue rx_queue = G_QUEUE_INIT;
static GByteArray *tx_buf;
static uint32_t tx_count;
static uint64_t tx_seq;
static uint64_t tx_dropped;
static bool gone;
static bool restore;
/*
 * restore=on reads the first GO before the snapshot loads the clock. Its
 * clock checks wait for the first start (state_change); go_min_t is the
 * earliest frame time of that GO.
 */
static bool restore_pending;
static int64_t go_min_t;
static uint32_t timeout_ms;
/* Host time of the open slice and the longest slice so far. Only bounds a wait. */
static int64_t slice_wall_start;
static int64_t slice_wall_max;
static bool barrier_wait;
static bool stopped;
/* A new slice opened at this start: start_late orders its barrier. */
static bool opened;
/* A SNAP stopped the VM at this slice end; SNAPPED goes out at the stop. */
static bool snapping;
static int64_t snap_at;
static Notifier shutdown_note;
/* Frames the NIC queued because it could not take them, in queue order. */
static GQueue nic_queue = G_QUEUE_INIT;
/* Frames dropped because nic_queue was full, since the start of the run. */
static uint64_t rx_dropped;

/* A virtio-net tx timer kept while the VM is stopped. */
typedef struct Park {
    char *dev;
    int queue;
    int64_t expire;
} Park;
static GList *parks;

static void put32(GByteArray *b, uint32_t v)
{
    v = cpu_to_le32(v);
    g_byte_array_append(b, (uint8_t *)&v, 4);
}

static void put64(GByteArray *b, uint64_t v)
{
    v = cpu_to_le64(v);
    g_byte_array_append(b, (uint8_t *)&v, 8);
}

/* The longest time the VM waits for the controller for the current read. */
static int64_t wait_limit_ms(void)
{
    if (timeout_ms) {
        return timeout_ms;
    }
    if (!barrier_wait) {
        return START_WAIT_MS;
    }
    return MAX(BARRIER_WAIT_MIN_MS,
               slice_wall_max / SCALE_MS * BARRIER_WAIT_SLICES);
}

static void stall_exit(int64_t limit, bool write)
{
    if (write) {
        error_report("vms: controller %s does not read for %" PRId64
                     " ms (vm=%u)", sock_path, limit, vm_id);
    } else {
        error_report("vms: no data from controller %s for %" PRId64
                     " ms (vm=%u)", sock_path, limit, vm_id);
    }
    if (trace) {
        fprintf(trace, "stall limit_ms=%" PRId64 " write=%d\n", limit, write);
        fflush(trace);
    }
    exit(VMS_NET_EXIT_STALL);
}

/*
 * Waits until the socket can be read (POLLIN) or written (POLLOUT), or the
 * limit passes. The BQL is held, so a controller that does not answer or
 * does not read would block the main loop and every signal for good. A host
 * signal (SIGTERM, SIGINT, SIGHUP) only sets a shutdown request that the
 * main loop cannot act on, so a wait for data also ends QEMU at that request.
 * A wait to write does not: BYE goes out after a host request too.
 */
static void wait_ready(short events)
{
    int64_t limit = wait_limit_ms();
    int64_t end = qemu_clock_get_ns(QEMU_CLOCK_REALTIME) + limit * SCALE_MS;
    struct pollfd p = { .fd = fd, .events = events };

    for (;;) {
        int64_t left = end - qemu_clock_get_ns(QEMU_CLOCK_REALTIME);
        int n;

        if (left <= 0) {
            stall_exit(limit, events == POLLOUT);
        }
        if (events == POLLIN && qemu_force_shutdown_requested()) {
            error_report("vms: host shutdown request while waiting for "
                         "controller %s (vm=%u)", sock_path, vm_id);
            exit(VMS_NET_EXIT_SIGNAL);
        }
        n = poll(&p, 1, MIN((left + SCALE_MS - 1) / SCALE_MS, WAIT_STEP_MS));
        if (n > 0) {
            return;
        }
        if (n < 0 && errno != EINTR) {
            error_report("vms: poll on controller socket %s failed (vm=%u): %s",
                         sock_path, vm_id, strerror(errno));
            exit(1);
        }
    }
}

static void read_full(void *buf, size_t len)
{
    uint8_t *p = buf;

    while (len) {
        ssize_t n;

        wait_ready(POLLIN);
        n = read(fd, p, len);
        if (n < 0 && (errno == EINTR || errno == EAGAIN)) {
            continue;
        }
        if (n <= 0) {
            error_report("vms: controller socket %s closed (vm=%u): %s",
                         sock_path, vm_id, n ? strerror(errno) : "EOF");
            exit(1);
        }
        p += n;
        len -= n;
    }
}

/*
 * Sends one message. The first 5 bytes of msg are kept for the header. The
 * socket is nonblocking, so a controller that does not read ends the VM at
 * the wait limit.
 */
static void send_msg(GByteArray *msg, uint8_t type)
{
    uint32_t len = cpu_to_le32(msg->len - 4);
    const uint8_t *p = msg->data;
    size_t left = msg->len;

    memcpy(msg->data, &len, 4);
    msg->data[4] = type;
    while (left) {
        ssize_t n = send(fd, p, left, MSG_NOSIGNAL);

        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            wait_ready(POLLOUT);
            continue;
        }
        if (n <= 0) {
            error_report("vms: write to controller %s failed (vm=%u): %s",
                         sock_path, vm_id, n ? strerror(errno) : "no progress");
            exit(1);
        }
        p += n;
        left -= n;
    }
}

static GByteArray *new_msg(void)
{
    GByteArray *b = g_byte_array_new();

    g_byte_array_set_size(b, 5);
    return b;
}

/*
 * Inserts after every frame with the same or an earlier time, so frames with
 * equal times keep the controller order. GO frames come in time order, so the
 * walk from the tail is short.
 */
static void rx_insert(Rx *r)
{
    GList *l = rx_queue.tail;

    while (l && ((Rx *)l->data)->t > r->t) {
        l = l->prev;
    }
    g_queue_insert_after(&rx_queue, l, r);
}

/* Reads a message header. Returns the type, and the body length in *len. */
static uint8_t read_head(uint32_t *len)
{
    uint8_t hdr[5];

    read_full(hdr, sizeof(hdr));
    *len = ldl_le_p(hdr);
    if (*len < 1) {
        error_report("vms: empty message from controller (vm=%u)", vm_id);
        exit(1);
    }
    *len -= 1;
    return hdr[4];
}

static void expect(uint8_t got, uint8_t want, uint32_t len, uint32_t min)
{
    if (got != want || len < min) {
        error_report("vms: expected message type %u from controller, got "
                     "type %u with %u bytes (vm=%u)", want, got, len, vm_id);
        exit(1);
    }
}

static void bad_go(uint32_t len)
{
    error_report("vms: GO body of %u bytes does not match its frames (vm=%u)",
                 len, vm_id);
    exit(1);
}

/*
 * The slice end must lie after the clock, else the barrier fires at once.
 * The barrier fires at the last slice end, so the clock is never below it:
 * this also keeps the slice end from going down. A frame must not be before
 * the clock.
 */
static void check_until(uint64_t next, int64_t now, const char *clock)
{
    if (next > INT64_MAX || (int64_t)next <= now) {
        error_report("vms: GO until=%" PRIu64 " is not after %snow=%" PRId64
                     " (vm=%u)", next, clock, now, vm_id);
        exit(1);
    }
}

static void check_frame(uint64_t t, int64_t now, const char *clock)
{
    if (t > INT64_MAX || (int64_t)t < now) {
        error_report("vms: GO frame t=%" PRIu64 " is before %snow=%" PRId64
                     " (vm=%u)", t, clock, now, vm_id);
        exit(1);
    }
}

/*
 * Reads the GO body of "left" bytes. Sets the next slice end and queues its
 * frames. The frames must use the body exactly, else the stream is out of
 * step with the controller.
 */
static void read_go_body(uint32_t left)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint8_t hdr[12];
    uint64_t next;
    uint32_t n;

    /* Before the load the clock is not known: check only the range. */
    if (restore_pending) {
        now = INT64_MIN;
        go_min_t = INT64_MAX;
    }
    read_full(hdr, sizeof(hdr));
    left -= sizeof(hdr);
    next = ldq_le_p(hdr);
    check_until(next, now, "");
    until = next;
    n = ldl_le_p(hdr + 8);
    if (n > left / 24) {
        bad_go(left);
    }
    for (uint32_t i = 0; i < n; i++) {
        uint8_t h[24];
        uint32_t len;
        Rx *r;

        if (left < sizeof(h)) {
            bad_go(left);
        }
        read_full(h, sizeof(h));
        left -= sizeof(h);
        len = ldl_le_p(h + 20);
        if (len > MAX_FRAME) {
            error_report("vms: frame of %u bytes from controller (vm=%u)",
                         len, vm_id);
            exit(1);
        }
        if (len > left) {
            bad_go(left);
        }
        left -= len;
        r = g_malloc(sizeof(*r) + len);
        check_frame(ldq_le_p(h), now, "");
        /*
         * A frame lies inside its slice: rx_queue is not in the snapshot, so
         * it must be empty at every slice end.
         */
        if (ldq_le_p(h) >= next) {
            error_report("vms: GO frame t=%" PRIu64 " is not before until=%"
                         PRIu64 " (vm=%u)", ldq_le_p(h), next, vm_id);
            exit(1);
        }
        r->t = ldq_le_p(h);
        if (restore_pending) {
            go_min_t = MIN(go_min_t, r->t);
        }
        r->src_vm = ldl_le_p(h + 8);
        r->src_seq = ldq_le_p(h + 12);
        r->len = len;
        read_full(r->buf, len);
        rx_insert(r);
    }
    if (left) {
        bad_go(left);
    }
    slice_wall_start = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);
}

static void read_go(void)
{
    uint32_t len;
    uint8_t type;

    /* C does not order argument evaluation, so read the header first. */
    type = read_head(&len);
    expect(type, MSG_GO, len, 12);
    read_go_body(len);
}

/*
 * True from the shutdown request on. The vCPU thread sets the request and the
 * main thread clears it and calls the notifier, each with the BQL held, so
 * code under the BQL sees the request or "gone".
 */
static bool cut(void)
{
    return gone || qemu_shutdown_requested_get();
}

static void arm_rx(void)
{
    Rx *r = g_queue_peek_head(&rx_queue);

    if (r) {
        timer_mod_ns(rx_timer, r->t);
    }
}

/* The NIC took the first queued frame, or the queue was purged. */
static void rx_sent(NetClientState *nc, ssize_t ret)
{
    g_free(g_queue_pop_head(&nic_queue));
}

/*
 * Gives a frame to the NIC. When the NIC cannot take it now, the net layer
 * queues it and the frame stays in nic_queue until rx_sent, so a snapshot
 * can carry it. A frame over the limit of the queue drops. The queue changes
 * only at guest instructions and timers of the virtual clock, so the same
 * frames drop in every run.
 */
static void rx_give(Rx *r)
{
    if (g_queue_get_length(&nic_queue) >= MAX_NIC_FRAMES) {
        rx_dropped++;
        if (trace) {
            fprintf(trace, "rx-drop t=%" PRId64 " src=%u seq=%" PRIu64
                    " len=%u dropped=%" PRIu64 "\n", r->t, r->src_vm,
                    r->src_seq, r->len, rx_dropped);
            fflush(trace);
        }
        g_free(r);
        return;
    }
    if (qemu_send_packet_async(port_nc, r->buf, r->len, rx_sent)) {
        g_free(r);
    } else {
        g_queue_push_tail(&nic_queue, r);
    }
}

static void rx_fire(void *opaque)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    Rx *r;

    if (cut()) {
        return;
    }
    while ((r = g_queue_peek_head(&rx_queue)) && r->t <= now) {
        g_queue_pop_head(&rx_queue);
        if (trace) {
            fprintf(trace, "rx t=%" PRId64 " now=%" PRId64 " src=%u seq=%"
                    PRIu64 " len=%u cpu=%d%s\n", r->t, now, r->src_vm,
                    r->src_seq, r->len, current_cpu != NULL,
                    r->t < now ? " late=1" : "");
            fflush(trace);
        }
        /* A late frame breaks the lookahead rule: no run can use it. */
        if (r->t < now) {
            error_report("vms: frame for t=%" PRId64 " is late at now=%"
                         PRId64 " (vm=%u)", r->t, now, vm_id);
            exit(1);
        }
        rx_give(r);
    }
    arm_rx();
}

/* Sends the frames of the slice that ends at "at" as DONE or BYE. */
static void send_slice(int64_t at, uint8_t type)
{
    g_autoptr(GByteArray) msg = new_msg();

    put64(msg, at);
    put32(msg, tx_count);
    put64(msg, tx_dropped);
    put64(msg, vms_aio_faults(at));
    put64(msg, vms_timer_arms());
    g_byte_array_append(msg, tx_buf->data, tx_buf->len);
    send_msg(msg, type);
    g_byte_array_set_size(tx_buf, 0);
    tx_count = 0;
}

/*
 * Sends the last frames in a BYE for the open slice and stops the link. The
 * cut is the shutdown request, not the BYE: from the request on, frames in
 * both directions drop without a trace line (see cut()). Thus BYE holds the
 * same frames and the same slice end on the barrier path and on the notifier
 * path. "from" names the path for the log, outside the trace.
 */
static void say_bye(const char *from)
{
    Rx *r;

    info_report("vms: BYE from the %s (vm=%u)", from, vm_id);
    if (trace) {
        fprintf(trace, "bye at=%" PRId64 " tx=%u\n", until, tx_count);
        fflush(trace);
    }
    send_slice(until, MSG_BYE);
    gone = true;
    timer_del(barrier);
    timer_del(rx_timer);
    while ((r = g_queue_pop_head(&rx_queue))) {
        g_free(r);
    }
}

/*
 * Runs in the main thread with the BQL held, so it does not overlap a
 * barrier. The guest asks for the shutdown from the vCPU thread with the BQL
 * held, and the main thread clears that request before it calls this. Thus
 * the first slice end after the request sees the request or this notifier.
 */
static void shutdown_notify(Notifier *n, void *data)
{
    if (!gone) {
        say_bye("shutdown notifier");
    }
}

/*
 * Runs in the vCPU thread at the slice end. Sends the frames of the slice,
 * then waits for the next GO. After a shutdown request it sends BYE and does
 * not wait.
 *
 * The BQL stays held while it waits. A release does not help: BYE prevents
 * only the deadlock for a guest shutdown. A host shutdown (signal, monitor)
 * can still come during the wait, and the main thread then waits for the
 * timer list with the BQL held. A release also lets main loop handlers run
 * at a host time while the guest is stopped. Nothing guest visible depends
 * on the main loop in this mode.
 */
static void barrier_fire(void *opaque)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t len;
    uint8_t type;

    if (gone) {
        return;
    }
    if (qemu_shutdown_requested_get()) {
        say_bye("barrier");
        return;
    }
    if (trace) {
        fprintf(trace, "barrier at=%" PRId64 " want=%" PRId64 " tx=%u cpu=%d\n",
                now, until, tx_count, current_cpu != NULL);
        fflush(trace);
    }
    slice_wall_max = MAX(slice_wall_max,
                         qemu_clock_get_ns(QEMU_CLOCK_REALTIME) -
                         slice_wall_start);
    send_slice(now, MSG_DONE);

    barrier_wait = true;
    type = read_head(&len);
    if (type == MSG_SNAP) {
        barrier_wait = false;
        if (len) {
            error_report("vms: SNAP with a body of %u bytes (vm=%u)", len,
                         vm_id);
            exit(1);
        }
        /*
         * vm_stop from the vCPU thread is a request. Timers due at this slice
         * end after the barrier still run, and a tx timer among them can send
         * a frame. Thus SNAPPED waits for the stop (state_change).
         */
        snapping = true;
        snap_at = now;
        stopped = true;
        vms_icount_hold(true);
        vm_stop(RUN_STATE_PAUSED);
        return;
    }
    expect(type, MSG_GO, len, 12);
    read_go_body(len);
    barrier_wait = false;
    arm_rx();
    timer_mod_ns(barrier, until);
}

/*
 * Runs in the main thread with the BQL held. After a stop for a snapshot,
 * the GO of the next slice is read at the start, so the slice starts at the
 * same instruction and virtual time as it would without the stop.
 */
static void state_change(void *opaque, bool running, RunState state)
{
    if (!running && snapping) {
        g_autoptr(GByteArray) msg = new_msg();

        snapping = false;
        put64(msg, tx_seq);
        put64(msg, tx_dropped);
        send_msg(msg, MSG_SNAPPED);
        if (trace) {
            fprintf(trace, "snap at=%" PRId64 " tx_seq=%" PRIu64
                    " aio_kept=%u nic_queued=%u tx=%u\n", snap_at, tx_seq,
                    vms_aio_pending(), g_queue_get_length(&nic_queue),
                    tx_count);
            fflush(trace);
        }
    }
    /*
     * After BYE the VM is out of the run. The stop at shutdown comes at a
     * host-timed point, so its clock value is not traced.
     */
    if (trace && !gone) {
        fprintf(trace, "%s now=%" PRId64 "\n", running ? "resume" : "pause",
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        fflush(trace);
    }
    if (running) {
        vms_icount_hold(false);
        /*
         * A slice counts host time only while the VM runs. A restored VM reads
         * its first GO before the load, and the wait for the start must not
         * raise the barrier wait limit.
         */
        slice_wall_start = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);
    }
    if (running && restore_pending) {
        /* The snapshot has loaded the clock; check the first GO against it. */
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        restore_pending = false;
        opened = true;
        check_until(until, now, "the restored clock ");
        check_frame(go_min_t, now, "the restored clock ");
    }
    if (running && stopped && !gone) {
        stopped = false;
        opened = true;
        read_go();
        arm_rx();
        timer_mod_ns(barrier, until);
    }
}

/*
 * Runs after the devices at a start. Timers of one expire time fire in the
 * order of their arm. With no stop, each timer that a device holds at the start
 * of a slice was armed before the barrier of that slice. A device arms its kept
 * timers again at a start (and at a load), so the barrier goes behind them here.
 * Limit: a timer that fires at a slice end after the barrier, and arms itself
 * again for exactly the next slice end (its period is the slice length), is
 * behind the next barrier with no stop, and in front of it after a stop.
 */
static void start_late(void *opaque, bool running, RunState state)
{
    if (running && opened) {
        opened = false;
        if (!gone) {
            timer_mod_ns(barrier, until);
        }
    }
}

ssize_t vms_net_tx(const struct iovec *iov, int iovcnt)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    size_t len = iov_size(iov, iovcnt);
    size_t off;

    if (cut()) {
        return len;
    }
    /*
     * Drop a frame over the limits and count it. The decision depends only on
     * what the guest sent in the slice, so it is the same in every run.
     */
    if (len > MAX_FRAME || tx_count >= MAX_SLICE_FRAMES ||
        tx_buf->len + 20 + len > MAX_SLICE_BYTES) {
        tx_dropped++;
        if (trace) {
            fprintf(trace, "tx-drop t=%" PRId64 " len=%zu dropped=%" PRIu64
                    "\n", now, len, tx_dropped);
        }
        return len;
    }
    if (trace) {
        fprintf(trace, "tx t=%" PRId64 " seq=%" PRIu64 " len=%zu cpu=%d\n",
                now, tx_seq, len, current_cpu != NULL);
    }
    put64(tx_buf, now);
    put64(tx_buf, tx_seq++);
    put32(tx_buf, len);
    off = tx_buf->len;
    g_byte_array_set_size(tx_buf, off + len);
    iov_to_buf(iov, iovcnt, 0, tx_buf->data + off, len);
    tx_count++;
    return len;
}

void vms_net_tx_park(DeviceState *dev, int queue, QEMUTimer *t)
{
    Park *p;

    if (!enabled || runstate_is_running() || !timer_pending(t)) {
        return;
    }
    p = g_new0(Park, 1);
    p->dev = object_get_canonical_path(OBJECT(dev));
    p->queue = queue;
    p->expire = timer_expire_time_ns(t);
    parks = g_list_append(parks, p);
}

int64_t vms_net_tx_resume(DeviceState *dev, int queue, int64_t dflt)
{
    g_autofree char *path = NULL;

    if (!enabled || !parks) {
        return dflt;
    }
    path = object_get_canonical_path(OBJECT(dev));
    for (GList *l = parks; l; l = l->next) {
        Park *p = l->data;

        if (p->queue == queue && !strcmp(p->dev, path)) {
            dflt = p->expire;
            parks = g_list_delete_link(parks, l);
            g_free(p->dev);
            g_free(p);
            break;
        }
    }
    return dflt;
}

/*
 * Snapshot record: vm u32 and hub u32 of the link, parks count u32, then per
 * park device path (u32 length and bytes), queue u32, expire u64; then NIC
 * queue count u32, then per frame len u32 and bytes; then u8 1 when the NIC
 * takes no frame until it has new buffers (receive_disabled) and the dropped
 * frame count u64; then the frames sent
 * after the last DONE: count u32, bytes u32 and the tx_buf bytes. The link
 * counters are not in it: the controller gives them back in RESTORE.
 */
static bool state_save(QEMUFile *f, void *pv, size_t size,
                       const VMStateField *field, JSONWriter *vmdesc,
                       Error **errp)
{
    qemu_put_be32(f, vm_id);
    qemu_put_be32(f, hub);
    qemu_put_be32(f, g_list_length(parks));
    for (GList *l = parks; l; l = l->next) {
        Park *p = l->data;

        qemu_put_be32(f, strlen(p->dev));
        qemu_put_buffer(f, (uint8_t *)p->dev, strlen(p->dev));
        qemu_put_be32(f, p->queue);
        qemu_put_be64(f, p->expire);
    }
    qemu_put_be32(f, g_queue_get_length(&nic_queue));
    for (GList *l = nic_queue.head; l; l = l->next) {
        Rx *r = l->data;

        qemu_put_be32(f, r->len);
        qemu_put_buffer(f, r->buf, r->len);
    }
    qemu_put_byte(f, port_nc && port_nc->peer &&
                  port_nc->peer->receive_disabled);
    qemu_put_be64(f, rx_dropped);
    qemu_put_be32(f, tx_count);
    qemu_put_be32(f, tx_buf->len);
    qemu_put_buffer(f, tx_buf->data, tx_buf->len);
    if (trace) {
        fprintf(trace, "save tx_parked=%u nic_queued=%u tx=%u\n",
                g_list_length(parks), g_queue_get_length(&nic_queue),
                tx_count);
        fflush(trace);
    }
    return true;
}

static bool state_load(QEMUFile *f, void *pv, size_t size,
                       const VMStateField *field, Error **errp)
{
    uint32_t snap_vm = qemu_get_be32(f);
    uint32_t snap_hub = qemu_get_be32(f);
    uint32_t n;
    bool disabled;

    /* The controller keys the link state by vm and hub. */
    if (snap_vm != vm_id || snap_hub != (uint32_t)hub) {
        error_setg(errp, "vms: snapshot has vms-net-link vm=%u hub=%u, this VM "
                   "has vm=%u hub=%d", snap_vm, snap_hub, vm_id, hub);
        return false;
    }
    n = qemu_get_be32(f);

    for (uint32_t i = 0; i < n; i++) {
        Park *p = g_new0(Park, 1);
        uint32_t len = qemu_get_be32(f);

        if (len > 4096) {
            g_free(p);
            error_setg(errp, "vms: device path of %u bytes in snapshot", len);
            return false;
        }
        p->dev = g_malloc0(len + 1);
        qemu_get_buffer(f, (uint8_t *)p->dev, len);
        p->queue = qemu_get_be32(f);
        p->expire = qemu_get_be64(f);
        parks = g_list_append(parks, p);
    }
    n = qemu_get_be32(f);
    if (n > MAX_NIC_FRAMES || (n && (!port_nc || !port_nc->peer))) {
        error_setg(errp, "vms: %u NIC frames in snapshot", n);
        return false;
    }
    for (uint32_t i = 0; i < n; i++) {
        uint32_t len = qemu_get_be32(f);
        Rx *r;

        if (len > MAX_FRAME) {
            error_setg(errp, "vms: NIC frame of %u bytes in snapshot", len);
            return false;
        }
        r = g_malloc0(sizeof(*r) + len);
        r->len = len;
        qemu_get_buffer(f, r->buf, len);
        rx_give(r);
    }
    disabled = qemu_get_byte(f);
    if (port_nc && port_nc->peer) {
        port_nc->peer->receive_disabled = disabled;
    }
    rx_dropped = qemu_get_be64(f);
    tx_count = qemu_get_be32(f);
    n = qemu_get_be32(f);
    if (tx_count > MAX_SLICE_FRAMES || n > MAX_SLICE_BYTES ||
        n < tx_count * 20) {
        error_setg(errp, "vms: %u tx frames in %u bytes in snapshot",
                   tx_count, n);
        return false;
    }
    g_byte_array_set_size(tx_buf, n);
    qemu_get_buffer(f, tx_buf->data, n);
    if (trace) {
        fprintf(trace, "load tx_parked=%u nic_queued=%u tx=%u\n",
                g_list_length(parks), g_queue_get_length(&nic_queue),
                tx_count);
        fflush(trace);
    }
    return true;
}

static const VMStateInfo state_info = {
    .name = "vms-net-state",
    .load = state_load,
    .save = state_save,
};

static const VMStateDescription vmstate_net = {
    .name = "vms-net",
    .version_id = 4,
    .minimum_version_id = 4,
    .fields = (const VMStateField[]) {
        {
            .name = "state",
            .info = &state_info,
            .flags = VMS_SINGLE,
        },
        VMSTATE_END_OF_LIST()
    },
};

#define TYPE_VMS_NET_LINK "vms-net-link"
OBJECT_DECLARE_SIMPLE_TYPE(VmsNetLinkObject, VMS_NET_LINK)

struct VmsNetLinkObject {
    Object parent_obj;
    char *sock;
    char *trace;
    uint32_t vm;
    uint32_t hub;
    uint32_t timeout_ms;
    bool restore;
    bool done;
};

static bool fixed(VmsNetLinkObject *o, const char *name, Error **errp)
{
    if (o->done) {
        error_setg(errp, "vms: %s is fixed after start", name);
    }
    return o->done;
}

/* The opaque of a number property is its offset in VmsNetLinkObject. */
static void num_get(Object *obj, Visitor *v, const char *name, void *opaque,
                    Error **errp)
{
    uint32_t *p = (void *)((char *)obj + (uintptr_t)opaque);

    visit_type_uint32(v, name, p, errp);
}

static void num_set(Object *obj, Visitor *v, const char *name, void *opaque,
                    Error **errp)
{
    uint32_t *p = (void *)((char *)obj + (uintptr_t)opaque);
    uint32_t n;

    if (fixed(VMS_NET_LINK(obj), name, errp) ||
        !visit_type_uint32(v, name, &n, errp)) {
        return;
    }
    if (n > INT32_MAX) {
        error_setg(errp, "vms: %s=%u is above %d", name, n, INT32_MAX);
        return;
    }
    *p = n;
}

static char *sock_get(Object *obj, Error **errp)
{
    return g_strdup(VMS_NET_LINK(obj)->sock);
}

static void sock_set(Object *obj, const char *value, Error **errp)
{
    VmsNetLinkObject *o = VMS_NET_LINK(obj);

    if (!fixed(o, "sock", errp)) {
        g_free(o->sock);
        o->sock = g_strdup(value);
    }
}

static char *trace_get(Object *obj, Error **errp)
{
    return g_strdup(VMS_NET_LINK(obj)->trace);
}

static void trace_set(Object *obj, const char *value, Error **errp)
{
    VmsNetLinkObject *o = VMS_NET_LINK(obj);

    if (!fixed(o, "trace", errp)) {
        g_free(o->trace);
        o->trace = g_strdup(value);
    }
}

static bool restore_get(Object *obj, Error **errp)
{
    return VMS_NET_LINK(obj)->restore;
}

static void restore_set(Object *obj, bool value, Error **errp)
{
    VmsNetLinkObject *o = VMS_NET_LINK(obj);

    if (!fixed(o, "restore", errp)) {
        o->restore = value;
    }
}

/*
 * The object must exist before the hub ports, so -object items are made
 * before the network clients. The section is registered here, before the
 * devices.
 */
static void link_complete(UserCreatable *uc, Error **errp)
{
    VmsNetLinkObject *o = VMS_NET_LINK(uc);

    if (enabled) {
        error_setg(errp, "vms: only one vms-net-link is allowed");
        return;
    }
    if (phase_check(PHASE_MACHINE_READY)) {
        error_setg(errp, "vms: vms-net-link must be on the command line");
        return;
    }
    if (!o->sock || !*o->sock) {
        error_setg(errp, "vms: vms-net-link needs sock=<path>");
        return;
    }
    if (o->trace && *o->trace) {
        trace = fopen(o->trace, "w");
        if (!trace) {
            error_setg_errno(errp, errno, "vms: open net trace '%s'", o->trace);
            return;
        }
    }
    o->done = true;
    sock_path = o->sock;
    vm_id = o->vm;
    hub = o->hub;
    restore = o->restore;
    timeout_ms = o->timeout_ms;
    enabled = true;
    vmstate_register(NULL, 0, &vmstate_net, &enabled);
    vms_vring_register();
    qemu_add_vm_change_state_handler(state_change, NULL);
    qemu_add_vm_change_state_handler_prio(start_late, NULL, INT_MAX);
}

static bool link_prepare_delete(UserCreatable *uc, Error **errp)
{
    error_setg(errp, "vms: vms-net-link cannot be deleted");
    return false;
}

static void link_class_init(ObjectClass *oc, const void *data)
{
    UserCreatableClass *ucc = USER_CREATABLE_CLASS(oc);

    ucc->complete = link_complete;
    ucc->prepare_delete = link_prepare_delete;
    object_class_property_add_str(oc, "sock", sock_get, sock_set);
    object_class_property_add(oc, "vm", "uint32", num_get, num_set, NULL,
                              (void *)offsetof(VmsNetLinkObject, vm));
    object_class_property_add(oc, "hub", "uint32", num_get, num_set, NULL,
                              (void *)offsetof(VmsNetLinkObject, hub));
    object_class_property_add(oc, "timeout-ms", "uint32", num_get, num_set, NULL,
                              (void *)offsetof(VmsNetLinkObject, timeout_ms));
    object_class_property_add_bool(oc, "restore", restore_get, restore_set);
    object_class_property_add_str(oc, "trace", trace_get, trace_set);
}

static const TypeInfo link_info = {
    .name = TYPE_VMS_NET_LINK,
    .parent = TYPE_OBJECT,
    .instance_size = sizeof(VmsNetLinkObject),
    .class_init = link_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_USER_CREATABLE },
        { }
    },
};

static void register_types(void)
{
    type_register_static(&link_info);
}
type_init(register_types);

bool vms_net_owns(int hub_id)
{
    return enabled && hub_id == hub;
}

bool vms_net_keeps(NetClientState *nc)
{
    return port_nc && (nc == port_nc || nc == port_nc->peer) && !current_cpu;
}

void vms_net_attach(int hub_id, NetClientState *port)
{
    Error *err = NULL;
    g_autoptr(GByteArray) msg = NULL;

    if (!vms_net_owns(hub_id)) {
        return;
    }
    if (port_nc) {
        error_report("vms: hub %d may have only one port", hub_id);
        exit(1);
    }
    port_nc = port;
    fd = unix_connect(sock_path, &err);
    if (fd < 0) {
        error_reportf_err(err, "vms: connect to controller %s (vm=%u): ",
                          sock_path, vm_id);
        exit(1);
    }
    if (!qemu_set_blocking(fd, false, &err)) {
        error_reportf_err(err, "vms: controller socket %s (vm=%u): ",
                          sock_path, vm_id);
        exit(1);
    }
    msg = new_msg();
    put32(msg, vm_id);
    g_byte_array_append(msg, (uint8_t[]){ VERSION, 0 }, 2);
    g_byte_array_append(msg, (uint8_t[]){ restore ? HELLO_RESTORE : 0 }, 1);
    send_msg(msg, MSG_HELLO);
    if (restore) {
        uint8_t body[16];
        uint32_t len;
        uint8_t type;

        type = read_head(&len);
        expect(type, MSG_RESTORE, len, sizeof(body));
        if (len != sizeof(body)) {
            error_report("vms: RESTORE with a body of %u bytes (vm=%u)", len,
                         vm_id);
            exit(1);
        }
        read_full(body, sizeof(body));
        tx_seq = ldq_le_p(body);
        tx_dropped = ldq_le_p(body + 8);
        if (trace) {
            fprintf(trace, "restore tx_seq=%" PRIu64 " tx_dropped=%" PRIu64
                    "\n", tx_seq, tx_dropped);
        }
    }

    restore_pending = restore;
    tx_buf = g_byte_array_new();
    barrier = timer_new_ns(QEMU_CLOCK_VIRTUAL, barrier_fire, NULL);
    rx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rx_fire, NULL);
    shutdown_note.notify = shutdown_notify;
    qemu_register_shutdown_notifier(&shutdown_note);
    read_go();
    arm_rx();
    timer_mod_ns(barrier, until);
}
