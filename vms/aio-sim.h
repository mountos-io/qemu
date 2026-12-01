/*
 * Virtual-time completion of block requests.
 *
 * With the model object present, every request issued through the block
 * backend completes at a deadline on the virtual clock instead of when the host
 * finishes it. The deadline depends only on the model settings and the request
 * order, so the guest sees the same completion times in every run.
 *
 * Scope: requests that complete in the main AioContext under the BQL. The
 * release runs in the thread that fires the virtual-clock timer, so devices on
 * their own iothread are not supported. Drain releases every kept request, not
 * only those of one backend, and waits for the host to finish them.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#ifndef VMS_AIO_SIM_H
#define VMS_AIO_SIM_H

/* Registers a request before it starts. Call it from the issuing thread. */
void vms_aio_submit(void *acb, int64_t bytes);

/*
 * Called when the host finishes a request. Returns true when the model keeps
 * the request and will call complete(acb) at its deadline.
 */
bool vms_aio_hold(void *acb, void (*complete)(void *acb));

/* Releases every kept request now, in deadline order. For drain points. */
void vms_aio_drain(void);

#endif
