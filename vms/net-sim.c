/*
 * Virtual-time network link to an external controller. See net-sim.h.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/iov.h"
#include "qemu/cutils.h"
#include "qemu/sockets.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/core/cpu.h"
#include "system/runstate.h"
#include "migration/vmstate.h"
#include "migration/qemu-file-types.h"
#include "vms/aio-sim.h"
#include "vms/icount-sim.h"
#include "vms/net-sim.h"

enum {
    MSG_HELLO = 1,
    MSG_GO = 2,
    MSG_DONE = 3,
    MSG_BYE = 4,
    MSG_SNAP = 5,
    MSG_SNAPPED = 6,
    MSG_RESTORE = 7,
    VERSION = 2,
    HELLO_RESTORE = 1,
    MAX_FRAME = 65536,
    /* Per-slice limits keep DONE well inside its u32 length. */
    MAX_SLICE_FRAMES = 4096,
    MAX_SLICE_BYTES = 16 * 1024 * 1024,
};

typedef struct Rx {
    int64_t t;
    uint32_t src_vm;
    uint64_t src_seq;
    uint32_t len;
    uint8_t buf[];
} Rx;

static GOnce once = G_ONCE_INIT;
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
static bool stopped;
/* A SNAP stopped the VM at this slice end; SNAPPED goes out at the stop. */
static bool snapping;
static int64_t snap_at;
static Notifier shutdown_note;
/* Frames the NIC queued because it could not take them, in queue order. */
static GQueue nic_queue = G_QUEUE_INIT;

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

static void read_full(void *buf, size_t len)
{
    uint8_t *p = buf;

    while (len) {
        ssize_t n = read(fd, p, len);

        if (n < 0 && errno == EINTR) {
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

/* Sends one message. The first 5 bytes of msg are kept for the header. */
static void send_msg(GByteArray *msg, uint8_t type)
{
    uint32_t len = cpu_to_le32(msg->len - 4);

    memcpy(msg->data, &len, 4);
    msg->data[4] = type;
    if (qemu_write_full(fd, msg->data, msg->len) != msg->len) {
        error_report("vms: write to controller %s failed (vm=%u): %s",
                     sock_path, vm_id, strerror(errno));
        exit(1);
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
 * Reads the GO body of "left" bytes. Sets the next slice end and queues its
 * frames. The frames must use the body exactly, else the stream is out of
 * step with the controller.
 */
static void read_go_body(uint32_t left)
{
    uint8_t hdr[12];
    uint32_t n;

    read_full(hdr, sizeof(hdr));
    left -= sizeof(hdr);
    until = ldq_le_p(hdr);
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
        r->t = ldq_le_p(h);
        r->src_vm = ldl_le_p(h + 8);
        r->src_seq = ldq_le_p(h + 12);
        r->len = len;
        read_full(r->buf, len);
        rx_insert(r);
    }
    if (left) {
        bad_go(left);
    }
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
 * can carry it.
 */
static void rx_give(Rx *r)
{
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
                    PRIu64 " len=%u cpu=%d\n", r->t, now, r->src_vm,
                    r->src_seq, r->len, current_cpu != NULL);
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
    send_slice(now, MSG_DONE);

    type = read_head(&len);
    if (type == MSG_SNAP) {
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
    }
    if (running && stopped && !gone) {
        stopped = false;
        read_go();
        arm_rx();
        timer_mod_ns(barrier, until);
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
 * Snapshot record: parks count u32, then per park device path (u32 length
 * and bytes), queue u32, expire u64; then NIC queue count u32, then per frame
 * len u32 and bytes; then the frames sent after the last DONE: count u32,
 * bytes u32 and the tx_buf bytes. The link counters are not in it: the
 * controller gives them back in RESTORE.
 */
static bool state_save(QEMUFile *f, void *pv, size_t size,
                       const VMStateField *field, JSONWriter *vmdesc,
                       Error **errp)
{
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
    uint32_t n = qemu_get_be32(f);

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
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        {
            .name = "state",
            .info = &state_info,
            .flags = VMS_SINGLE,
        },
        VMSTATE_END_OF_LIST()
    },
};

static void parse_settings(const char *text)
{
    g_auto(GStrv) parts = g_strsplit(text, ",", -1);

    for (char **p = parts; *p; p++) {
        g_auto(GStrv) kv = g_strsplit(*p, "=", 2);
        uint64_t v = 0;

        if (!kv[0] || !kv[1]) {
            error_report("vms: bad VMS_NET item '%s'", *p);
            exit(1);
        }
        if (!strcmp(kv[0], "sock")) {
            sock_path = g_strdup(kv[1]);
            continue;
        }
        if (qemu_strtou64(kv[1], NULL, 0, &v) || v > INT32_MAX) {
            error_report("vms: bad VMS_NET number '%s'", *p);
            exit(1);
        }
        if (!strcmp(kv[0], "restore")) {
            restore = v;
        } else if (!strcmp(kv[0], "vm")) {
            vm_id = v;
        } else if (!strcmp(kv[0], "hub")) {
            hub = v;
        } else {
            error_report("vms: unknown VMS_NET key '%s'", kv[0]);
            exit(1);
        }
    }
    if (!sock_path) {
        error_report("vms: VMS_NET needs sock=<path>");
        exit(1);
    }
}

static gpointer init_once(gpointer unused)
{
    const char *text = getenv("VMS_NET");

    if (text && *text) {
        parse_settings(text);
        if (getenv("VMS_NET_TRACE")) {
            trace = fopen(getenv("VMS_NET_TRACE"), "w");
        }
        enabled = true;
        vmstate_register(NULL, 0, &vmstate_net, &enabled);
        qemu_add_vm_change_state_handler(state_change, NULL);
    }
    return NULL;
}

bool vms_net_owns(int hub_id)
{
    g_once(&once, init_once, NULL);
    return enabled && hub_id == hub;
}

void vms_net_attach(int hub_id, NetClientState *port)
{
    Error *err = NULL;
    g_autoptr(GByteArray) msg = NULL;
    uint8_t mac[6] = { 0 };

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
    msg = new_msg();
    put32(msg, vm_id);
    g_byte_array_append(msg, (uint8_t[]){ VERSION, 0 }, 2);
    g_byte_array_append(msg, mac, sizeof(mac));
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

    tx_buf = g_byte_array_new();
    barrier = timer_new_ns(QEMU_CLOCK_VIRTUAL, barrier_fire, NULL);
    rx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rx_fire, NULL);
    shutdown_note.notify = shutdown_notify;
    qemu_register_shutdown_notifier(&shutdown_note);
    read_go();
    arm_rx();
    timer_mod_ns(barrier, until);
}
