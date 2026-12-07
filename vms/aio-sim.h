/*
 * Virtual-time completion of block requests.
 *
 * With the object "-object vms-aio-model,id=<id>,seed=<n>,base-ns=<n>,
 * per-kib-ns=<n>,jitter-ns=<n>[,eio-read-ppm=<n>][,eio-write-ppm=<n>]
 * [,crash-file=<path>][,trace=<path>][,strict=on]" present, every request issued
 * through the block backend completes at a deadline on the virtual clock
 * instead of when the host finishes it. The deadline depends only on the model settings and the request
 * order, so the guest sees the same completion times in every run.
 *
 * Scope: the model keeps only requests of a virtio-blk device in the main
 * AioContext, with request-merging and ioeventfd off, on a split ring without
 * in-order and without SCSI passthrough. Other requests (IDE, SCSI, NVMe, other AioContexts)
 * complete on the upstream path at host time; the trace shows them as "pass".
 * With strict=on, such a request ends QEMU with status VMS_AIO_EXIT_STRICT.
 * A debug request on a kept backend (HMP qemu-io) is kept too, but a save
 * with such a request kept fails.
 *
 * Overlap: a request that overlaps a kept request of the same backend, when
 * one of the two is not a read, waits at submit until the host has finished
 * the kept one. So the host runs overlapping requests in submit order, and
 * the data does not depend on host thread timing. The trace line "overlap"
 * names both requests. Such a request also completes no earlier than the
 * kept requests it overlaps, so at a cut each request over a kept write is
 * kept too.
 *
 * Faults: eio-read-ppm and eio-write-ppm (0 to 1000000) give the rate of
 * reads and writes that complete with -EIO. The draw uses the seed and the
 * request seq, with a salt that the jitter draw does not use, so the same
 * requests fail in every run. A failed write still reaches the image (the
 * data of a failed write is not known). A flush never fails. The trace marks
 * each failed request with "fault=eio" on its submit line, and the kind
 * (VMS_AIO_READ, VMS_AIO_WRITE or VMS_AIO_OTHER) at the end of that line.
 *
 * Crash file: with crash-file set, each write reads the bytes it replaces
 * (the undo bytes) before it starts, and each save writes the kept writes
 * with their undo bytes to that path. A crash restore can then lose or tear
 * a kept write on a copy of the disk. The undo bytes of all kept writes are
 * at most 64 MiB; above that QEMU ends with status VMS_AIO_EXIT_STRICT.
 *
 * Drain: after the backend is quiesced, a drain while the VM runs releases the
 * kept requests of that backend only, and waits for the host to finish them.
 * With strict=on, such a drain that the device did not start (a host
 * blk_drain from a block job or a QMP block command) ends QEMU with status
 * VMS_AIO_EXIT_STRICT when it finds a kept request.
 * A drain of all backends while the VM is stopped releases nothing. A drain of
 * one backend by its device (blk_drain: reset, unplug) releases in every run
 * state. A cancel releases the request now; with strict=on it ends QEMU with
 * status VMS_AIO_EXIT_STRICT. The trace marks
 * each release before the deadline with "early=<reason>".
 *
 * Snapshot: section "vms-aio" holds the model settings (with the fault
 * rates), next_seq, the fault count and the kept
 * requests with their deadlines, so a restored VM completes them at the same
 * virtual times. A load under other model settings fails.
 * In a build with vms-test-hooks, VMS_AIO_SAVE_SKIP set writes no kept
 * requests, VMS_AIO_HOLD_ANY keeps the requests of any device,
 * VMS_AIO_READY_DELAY_MS=<n> marks the host part of each write finished n ms
 * of host time later, VMS_AIO_UNCOUNTED counts no fault as after a shutdown
 * request, VMS_AIO_REPORTED marks each deadline as reported at submit, and
 * VMS_AIO_SHUTDOWN_SEQ=<n> makes a guest shutdown request after the submit of
 * seq n and releases each kept request before the main loop takes it
 * (negative tests only).
 * The trace ends at the shutdown request: between the request and the stop
 * the VM runs for a host time, so no line is written in that window.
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

/*
 * Exit status for a request that strict=on refuses. It is even, so the guest
 * exit device (odd values only) cannot give it.
 */
#define VMS_AIO_EXIT_STRICT 122

/* Kind of a block request. */
#define VMS_AIO_OTHER 0
#define VMS_AIO_READ 1
#define VMS_AIO_WRITE 2

/*
 * Registers a request before it starts. Call it from the issuing thread.
 * kind is VMS_AIO_READ, VMS_AIO_WRITE or VMS_AIO_OTHER (flush, discard, ioctl).
 */
void vms_aio_submit(void *acb, int64_t offset, int64_t bytes, int kind,
                    BlockBackend *blk, void (*cb)(void *opaque, int ret),
                    void *opaque);

/*
 * Called when the host finishes a request with result ret. Returns true when
 * the model keeps the request. Then the caller drops its in-flight count, and
 * the model calls cb(opaque, ret) and drops the acb at the deadline.
 */
bool vms_aio_hold(void *acb, int ret);

/*
 * Releases the kept requests of blk now, in deadline order, when the VM runs
 * or "device" is true (a drain of blk alone). Call it after blk is quiesced.
 */
void vms_aio_drain(BlockBackend *blk, bool device);

/*
 * Marks blk_drain of blk (NULL ends it). The drain of the quiesce inside it
 * is a drain by the device, and strict=on allows it.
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
