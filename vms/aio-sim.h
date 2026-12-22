/*
 * Virtual-time completion of block requests.
 *
 * With the object "-object vms-aio-model,id=<id>,seed=<n>,base-ns=<n>,
 * per-kib-ns=<n>,jitter-ns=<n>[,eio-read-ppm=<n>][,eio-write-ppm=<n>]
 * [,eio-flush-ppm=<n>][,eio-write-lost-ppm=<n>][,eio-write-torn-ppm=<n>]
 * [,atomic-bytes=<n>][,undo-max-mib=<n>][,key-max=<n>][,crash-file=<path>]
 * [,trace=<path>][,strict=on]" present, every request issued
 * through the block backend completes at a deadline on the virtual clock
 * instead of when the host finishes it. The latency of a request depends only
 * on the model settings, its size and its draw key (below), so the guest sees
 * the same completion times in every run.
 *
 * Scope: the model keeps only requests of a virtio-blk device in the main
 * AioContext, with request-merging and ioeventfd off, on a split ring without
 * in-order and without SCSI passthrough. Other requests (IDE, SCSI, NVMe,
 * other AioContexts) complete on the upstream path at host time; the trace
 * shows them as "pass".
 * With strict=on, such a request ends QEMU with status VMS_AIO_EXIT_STRICT.
 * The device id of a kept request is the qdev id of its device (for
 * virtio-blk-pci, the id of the PCI device). With strict=on, a kept request
 * of a device without an id ends QEMU with status VMS_AIO_EXIT_STRICT; else
 * the id is empty, and all devices without an id share their counts.
 * A debug request on a kept backend (HMP qemu-io) is kept too, but a save
 * with such a request kept fails.
 *
 * Overlap: a request that overlaps a kept request of the same backend, when
 * one of the two is not a read, waits at submit until the host has finished
 * the kept one. So the host runs overlapping requests in submit order. Its
 * deadline is the later of its own deadline and the deadlines of all kept
 * requests it overlaps, so at a cut each request over a kept write is kept
 * too. The trace line "overlap" comes directly before its submit line: on=
 * names the overlapped request with the least deadline, then the least seq. A
 * request of 0 bytes (a flush) overlaps nothing.
 *
 * Data: a kept write copies its data at the submit into a private buffer that
 * lives until the last host write of the request ends. So a store of the guest
 * to the buffer of a write in flight does not reach the image, and the image
 * does not depend on host thread timing. The copies are at most undo-max-mib
 * MiB, or one write when it is larger alone: a submit over that waits for the
 * host, and the virtual clock does not move in the wait.
 * Host AIO: use aio=threads, the default. With aio=native or aio=io_uring QEMU
 * can hold a host request back until the device has read its whole queue, so a
 * wait in a submit (for the copy limit or an overlap) can wait for ever. The
 * model does not check this.
 * Not modelled: the host puts the data of a read into guest memory when the
 * host read ends, which is before the completion in virtual time. A guest that
 * looks at the buffer of a read before its completion sees host timing.
 *
 * Drain and host part: a write waits at most once while its backend is
 * drained, at the start of its host part. Then its undo read and all its host
 * writes run with no more wait, and a drain waits for them.
 *
 * Draws: all values below are u64, and each sum and product wraps mod 2^64.
 * x >> k is a logical shift. mix(x) is:
 *   x = x + 0x9e3779b97f4a7c15
 *   x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9
 *   x = (x ^ (x >> 27)) * 0x94d049bb133111eb
 *   mix(x) = x ^ (x >> 31)
 * seed is the seed of the model. kind is the number of the kind below
 * (VMS_AIO_READ 1, VMS_AIO_WRITE 2, VMS_AIO_FLUSH 3).
 *
 * Draw key: a request of a kind with a draw (a fault rate above 0 for the
 * kind, or jitter-ns above 0) gets a key from its device id, its offset and
 * n, the count of requests of that device id, kind and offset before it. So
 * the draws belong to the n-th request of a kind at an offset of a device:
 * one more request on another device, of another kind or at another offset
 * does not move them. A flush has offset 0, so the n-th flush of a device
 * has the key of n. The model keeps one count for each device id, kind and
 * offset that a request used, in memory and in the snapshot. A request at a
 * negative offset has n 0 and keeps no count. n starts at 0. The key is:
 *   h = mix(offset), with offset as two's complement u64
 *   h = mix(h ^ c) for each byte c of the device id, first to last
 *   key = mix(h ^ n)
 * The kind is not in the key; it is in the salt of each draw below.
 * The counts are at most key-max (default 1048576, at most 16777216). A
 * request that needs one more count ends QEMU with status
 * VMS_AIO_EXIT_STRICT and names the limit, with strict=on or not: past the
 * limit no draw keeps the rule above, and the run ends at the same request
 * in each run. A snapshot with more than key-max counts does not load.
 *
 * Jitter: a request completes base-ns + per-kib-ns * (bytes >> 10) + a
 * jitter after its submit (or later, see Overlap). bytes is clamped to 0 and
 * to the largest request of the block layer. The jitter is 0 when jitter-ns
 * is 0, else
 *   mix(mix(seed + 0x6a69747465726b79 + kind) ^ key) % jitter-ns
 *
 * Faults: eio-read-ppm, eio-write-ppm and eio-flush-ppm (0 to 1000000) give
 * the rate of reads, writes and flushes that complete with -EIO. A request of
 * a kind with a rate above 0, at an offset of 0 or more, fails when
 *   mix(mix(seed + 0x6661756c74656971 + kind) ^ key) % 1000000 < rate
 * Other requests draw no fault. The fate of a failed write (below) uses the
 * same key.
 * A failed write has a seeded fate: all its atomic units reach the image
 * (kept), none (lost), or a subset with at least one of each (torn; a write
 * of one unit is kept). eio-write-lost-ppm and eio-write-torn-ppm give the
 * share of failed writes (per million) that are lost and torn; the rest are
 * kept. Their sum must be at most 1000000. With one of them set, the other is
 * 0. With neither set, each fate has one third. The fate draw is
 *   t = mix(mix(seed + 0x6661746577726974) ^ key)
 * with no kind in it. With neither rate set, t % 3 gives kept (0), lost (1)
 * or torn (2). Else p = t % 1000000 gives lost when p < eio-write-lost-ppm,
 * torn when p < eio-write-lost-ppm + eio-write-torn-ppm, else kept. A torn
 * fate of a write of one unit becomes kept.
 * A unit is atomic-bytes (default 512, a power of two from 512 to 1 MiB) of
 * the disk, aligned to the disk start. A write of bytes at offset has the
 * n = (offset + bytes - 1) / atomic-bytes - offset / atomic-bytes + 1 units
 * that it touches; unit j (0 to n - 1) is the j-th of them from the lowest.
 * In a torn write of draw t, unit j keeps the new bytes when bit 0 of
 * mix(t + j) is 1. When these bits keep all n units, all but unit n - 1
 * keep them; when they keep none, only unit 0 keeps them. The other units
 * keep the old bytes. The trace marks
 * each failed request with "fault=eio" on its submit line, the fate of a
 * failed write, and the kind (VMS_AIO_READ, VMS_AIO_WRITE, VMS_AIO_FLUSH or
 * VMS_AIO_OTHER) at the end of that line. Each write also has a line
 * "write seq=<n> offset=<n> fua=<0|1>" right after its submit line, with
 * " draw=<n>" (the fate draw t) when the write failed, and each read has a
 * line "read seq=<n> offset=<n>" right after its submit line. Each request
 * of kind VMS_AIO_OTHER has a line "other seq=<n> offset=<n>" right after
 * its submit line: for a discard, offset is its disk offset; for an ioctl,
 * offset is the ioctl request number and bytes is 0. An other request has
 * no fault draw; with jitter-ns set, its jitter draw uses this offset in
 * its key. So a persistence oracle can replay the requests and check each
 * draw against the seed.
 *
 * Host errors: a request that the host fails (a full host disk, a host EIO)
 * does not replay, also when the model drew a fault for it. With strict=on
 * it ends QEMU with status VMS_AIO_EXIT_HOST_IO. With strict=off, the request
 * gets a "host-error" line in the trace at its release, also after a
 * snapshot load. The guest sees the host error, or the drawn EIO when the
 * model drew a fault. A lost write does not reach the host, so it gets no
 * host error. A failed undo read (below) also ends QEMU with status
 * VMS_AIO_EXIT_HOST_IO.
 *
 * Crash file: with crash-file set, each write reads the bytes it replaces (the
 * undo bytes) in its host part, before the host write. The submit does not
 * wait for that read; the undo limit is checked at the submit. The model is a
 * disk with a volatile write cache: a write that the guest saw complete stays
 * volatile (unflushed) until a flush that the guest submitted after that
 * completion completes without error. A good write with FUA (the guest turned
 * the write cache off) is durable at its completion; it stays in the file only
 * over an older unflushed write. A failed write is in the model only with the
 * bytes that its fate wrote: all of them when kept, none when lost, and each
 * run of kept units when torn. These bytes are volatile even with FUA: only a
 * later good flush makes them durable. So a failed write never keeps the undo
 * of an older write from going under it at a crash. The snapshot keeps the
 * fate of each kept request, so this holds after a load too. A flush that
 * fails leaves the writes it covers stuck, as a cache that may have lost
 * them: no later flush makes them durable, and a crash gives them a seeded
 * fate. A stuck write that newer
 * durable or flushed writes cover in full leaves the model: a crash cannot
 * show its bytes. Each save writes the kept writes and the unflushed writes,
 * with their undo bytes, to that path. A crash restore can then lose or tear
 * each of them on a copy of the disk. Overlapping writes complete in submit
 * order, so a flush that covers a write also covers each older write under it,
 * and the undo of an unflushed write never goes under a newer durable or
 * flushed write. The undo bytes of all kept and unflushed writes are at most
 * undo-max-mib (default 64) MiB; above that QEMU ends with status
 * VMS_AIO_EXIT_STRICT and names the limit.
 *
 * Not modelled: a flush that the error policy ignores (werror=ignore) is a
 * failed flush to the model, though the guest sees success. A write that
 * completed before the guest turns the write cache off stays volatile until a
 * flush, as in QEMU, which does not flush at that change.
 *
 * Drain: after the backend is quiesced, a drain while the VM runs releases the
 * kept requests of that backend only, and waits for the host to finish them.
 * With strict=on, such a drain that the device did not start (a host
 * blk_drain from a block job or a QMP block command, for example HMP
 * drive_del) ends QEMU with status VMS_AIO_EXIT_STRICT when it finds a kept
 * request. The device marks its own drains (virtio-blk reset, unrealize and
 * the stop of its ioeventfd).
 * A drain of all backends while the VM is stopped releases nothing. A drain of
 * one backend (blk_drain: a device reset or unplug, or blk_remove_bs before
 * the root goes) releases in every run state. A cancel releases the request
 * now; with strict=on it ends QEMU with status VMS_AIO_EXIT_STRICT. The trace
 * marks each release before the deadline with "early=<reason>".
 *
 * Snapshot: section "vms-aio" (version 13) holds the model settings (with the
 * fault rates), next_seq, the fault count, the draw key counts per device
 * id, the kept requests with their deadlines, the unflushed writes and the
 * write cache mode of each virtio-blk disk, so a restored VM completes them at
 * the same virtual times, draws the same faults and jitters, a later cut keeps
 * them, and a write of a guest that turned the write cache off stays durable
 * at its completion. A load under other model settings or of another version
 * fails.
 * In a build with vms-test-hooks, VMS_AIO_SAVE_SKIP set writes no kept
 * requests, VMS_AIO_HOLD_ANY keeps the requests of any device,
 * VMS_AIO_READY_DELAY_MS=<n> marks the host part of each write finished n ms
 * of host time later, VMS_AIO_HOLD_FIFO=<path> holds the host part of the
 * first write until a byte comes on the FIFO at path (the trace gets "hook"
 * lines at the hold, at the overlap wait, at the backend write and at the
 * release), VMS_AIO_UNCOUNTED counts no fault as after a shutdown
 * request, VMS_AIO_REPORTED marks each deadline as reported at submit, and
 * VMS_AIO_SHUTDOWN_SEQ=<n> makes a guest shutdown request after the submit of
 * seq n and releases each kept request before the main loop takes it
 * (negative tests only). Such a build also adds "steps=<n>" to the save line
 * of the trace: the steps of the unflushed-write list scans so far.
 * The trace ends at the shutdown request: between the request and the stop
 * the VM runs for a host time, so no line is written in that window. When the
 * VM runs again (shutdown action pause, then a reset and cont), the trace
 * starts again.
 * The trace is a test artifact. It is not in the snapshot or in a digest,
 * and it has no end line. A save is the last line of a run that stops at a
 * cut; a run to the shutdown request has no last line of its own, and the
 * requests after the request are not in it. An oracle that reads the trace
 * must find the end by other means (the save line, or a count of requests
 * from the guest) and must treat a missing tail or a last line with no
 * newline as a failure, not as a run with no more requests.
 *
 * Shutdown window: the replay guarantee ends at the guest shutdown request.
 * Serial output and disk content that the VM makes between the request and
 * the stop depend on host time, so they are outside the guarantee. A guest
 * that ends through an exit device has no such window.
 *
 * Exit paths: a strict refusal, a stall exit and a protocol error call exit()
 * directly, with the big lock held. They skip the QEMU shutdown. A state file
 * that QEMU writes at that time can be cut short, so a controller must verify
 * the hash of a state file before it restores from it.
 *
 * The object must be on the command line and only one is allowed. Its
 * settings cannot change after start. The worst-case latency of the largest
 * request must be at most 1000 s.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#ifndef VMS_AIO_SIM_H
#define VMS_AIO_SIM_H

#include "qemu/aiocb.h"
#include "block/block-common.h"

/*
 * Exit status for a request that strict=on refuses. It is even, so the guest
 * exit device (odd values only) cannot give it.
 */
#define VMS_AIO_EXIT_STRICT 122

/*
 * Exit status for a host I/O error under strict=on: a request that the host
 * failed, with or without a model fault, or a failed undo read. A full or
 * failing host disk is a host fault, not a model limit, so it has its own
 * even status.
 */
#define VMS_AIO_EXIT_HOST_IO 118

/* Kind of a block request. */
#define VMS_AIO_OTHER 0
#define VMS_AIO_READ 1
#define VMS_AIO_WRITE 2
#define VMS_AIO_FLUSH 3

/*
 * Registers a request before it starts. Call it from the issuing thread.
 * kind is VMS_AIO_READ, VMS_AIO_WRITE, VMS_AIO_FLUSH or VMS_AIO_OTHER
 * (a discard, or an ioctl with offset the request number). fua: a write
 * that is durable at its completion.
 */
void vms_aio_submit(void *acb, int64_t offset, int64_t bytes, int kind,
                    bool fua, BlockBackend *blk,
                    void (*cb)(void *opaque, int ret), void *opaque);

/*
 * The host write of the block backend, called inside its in-flight count and,
 * for a kept write, between blk_co_start_counted and blk_end_counted.
 */
typedef int coroutine_fn VmsAioWriteFn(BlockBackend *blk, int64_t offset,
                                       int64_t bytes, QEMUIOVector *qiov,
                                       size_t qiov_offset,
                                       BdrvRequestFlags flags);

/*
 * Does the host part of the write acb with wr: "bytes" bytes of qiov (or
 * none, for a zero write) at offset of blk. A failed write of the model
 * writes only the units that its fate keeps, one call of wr for each run of
 * them. Gives the first error. Call it right after the submit: it copies qiov
 * before its first yield.
 */
int coroutine_fn vms_aio_write(void *acb, BlockBackend *blk, int64_t offset,
                               int64_t bytes, QEMUIOVector *qiov,
                               BdrvRequestFlags flags, VmsAioWriteFn *wr);

/*
 * Called when the host finishes a request with result ret. Returns true when
 * the model keeps the request. Then the caller drops its in-flight count, and
 * the model calls cb(opaque, ret) and drops the acb at the deadline.
 */
bool vms_aio_hold(void *acb, int ret);

/*
 * Releases the kept requests of blk now, in deadline order, when the VM runs
 * or "device" is true (the end of blk_drain, so none is left when the root of
 * blk goes). Call it after blk is quiesced.
 */
void vms_aio_drain(BlockBackend *blk, bool device);

/*
 * Drops the unflushed writes of blk at its delete (the device is gone, so the
 * guest cannot flush them). They leave the crash file and the snapshot. Call
 * it after the drain of blk, so no kept request of blk is left.
 */
void vms_aio_forget(BlockBackend *blk);

/*
 * Marks the next blk_drain of blk as a drain by its device (virtio-blk reset,
 * unrealize and ioeventfd stop); NULL, at the end of blk_drain, ends it. The
 * drain of the quiesce inside it is a drain by the device too, and strict=on
 * allows it.
 * The quiesce of a blk_drain without the mark is a host drain: while the VM
 * runs, strict=on ends QEMU when it finds a kept request.
 */
void vms_aio_device_drain(BlockBackend *blk);

/* The cancel_async of a block backend request. */
void vms_aio_cancel_async(BlockAIOCB *acb);

/*
 * Requests with a fault that complete at or before the virtual time "at",
 * since the start of the run (a snapshot keeps the count). Requests that the
 * guest submits after its shutdown request are not counted.
 */
uint64_t vms_aio_faults(int64_t at);

/* Number of kept requests. */
unsigned vms_aio_pending(void);

#endif
