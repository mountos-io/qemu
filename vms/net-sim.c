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
#include "vms/net-sim.h"

enum {
    MSG_HELLO = 1,
    MSG_GO = 2,
    MSG_DONE = 3,
    MSG_BYE = 4,
    VERSION = 1,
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
static Notifier shutdown_note;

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

/* Reads one GO message. Sets the next slice end and queues its frames. */
static void read_go(void)
{
    uint8_t hdr[5 + 12];
    uint32_t n;

    read_full(hdr, sizeof(hdr));
    if (hdr[4] != MSG_GO) {
        error_report("vms: expected GO from controller, got type %u (vm=%u)",
                     hdr[4], vm_id);
        exit(1);
    }
    until = ldq_le_p(hdr + 5);
    n = ldl_le_p(hdr + 13);
    for (uint32_t i = 0; i < n; i++) {
        uint8_t h[24];
        uint32_t len;
        Rx *r;

        read_full(h, sizeof(h));
        len = ldl_le_p(h + 20);
        if (len > MAX_FRAME) {
            error_report("vms: frame of %u bytes from controller (vm=%u)",
                         len, vm_id);
            exit(1);
        }
        r = g_malloc(sizeof(*r) + len);
        r->t = ldq_le_p(h);
        r->src_vm = ldl_le_p(h + 8);
        r->src_seq = ldq_le_p(h + 12);
        r->len = len;
        read_full(r->buf, len);
        rx_insert(r);
    }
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
        qemu_send_packet(port_nc, r->buf, r->len);
        g_free(r);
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

    read_go();
    arm_rx();
    timer_mod_ns(barrier, until);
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
        if (!strcmp(kv[0], "vm")) {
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
    send_msg(msg, MSG_HELLO);

    tx_buf = g_byte_array_new();
    barrier = timer_new_ns(QEMU_CLOCK_VIRTUAL, barrier_fire, NULL);
    rx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rx_fire, NULL);
    shutdown_note.notify = shutdown_notify;
    qemu_register_shutdown_notifier(&shutdown_note);
    read_go();
    arm_rx();
    timer_mod_ns(barrier, until);
}
