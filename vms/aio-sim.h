/*
 * Virtual-time completion of block requests.
 *
 * With the object "-object vms-aio-model,id=<id>,seed=<n>,base-ns=<n>,
 * per-kib-ns=<n>,jitter-ns=<n>[,trace=<path>]" present, every request issued
 * through the block backend completes at a deadline on the virtual clock
 * instead of when the host finishes it. The deadline depends only on the model settings and the request
 * order, so the guest sees the same completion times in every run.
 *
 * Scope: requests that complete in the main AioContext under the BQL. The
 * release runs in the thread that fires the virtual-clock timer, so devices on
 * their own iothread are not supported. A drain while the VM runs releases
 * every kept request, not only those of one backend, and waits for the host
 * to finish them. A drain while the VM is stopped releases nothing.
 *
 * Snapshot: section "vms-aio" holds next_seq and the kept requests with their
 * deadlines, so a restored VM completes them at the same virtual times. Only
 * virtio-blk with request-merging=off on a split ring is supported.
 * In a build with vms-test-hooks, VMS_AIO_SAVE_SKIP set writes no kept
 * requests (a negative test only).
 *
 * The object must be on the command line and only one is allowed. Its
 * settings cannot change after start. The worst-case latency of the largest
 * request must be at most 1000 s.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#ifndef VMS_AIO_SIM_H
#define VMS_AIO_SIM_H

/* Registers a request before it starts. Call it from the issuing thread. */
void vms_aio_submit(void *acb, int64_t bytes, BlockBackend *blk,
                    void (*cb)(void *opaque, int ret), void *opaque);

/*
 * Called when the host finishes a request with result ret. Returns true when
 * the model keeps the request. Then the caller drops its in-flight count, and
 * the model calls cb(opaque, ret) and drops the acb at the deadline.
 */
bool vms_aio_hold(void *acb, int ret);

/* Releases every kept request now, in deadline order. For drain points. */
void vms_aio_drain(void);

/* Number of kept requests. */
unsigned vms_aio_pending(void);

#endif
