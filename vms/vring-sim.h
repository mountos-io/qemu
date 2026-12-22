/*
 * Interrupt and notification state of the virtio queues in a snapshot.
 *
 * With VIRTIO_RING_F_EVENT_IDX, a device decides on an interrupt from the used
 * index at its last decision (signalled_used). The virtio sections do not
 * carry it: after a load the first completion of each queue always interrupts,
 * also where a run with no cut sends none. A device also turns the
 * notification of a queue off while it polls the queue, for example while a
 * virtio-net tx timer is pending. After a load it is on: the device then asks
 * for a kick at each buffer it takes, and the guest kicks where a run with no
 * cut does not. Section "vms-vring" holds signalled_used, signalled_used_valid
 * and notification of each queue in use of each virtio-blk and virtio-net
 * device, the devices that a run uses. It loads after the devices, because
 * their load resets the state. The load does not write to the ring: the guest
 * memory of the snapshot has the event index already.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#ifndef VMS_VRING_SIM_H
#define VMS_VRING_SIM_H

/*
 * Registers the section. Each vms object that holds device state calls it, and
 * only the first call registers.
 */
void vms_vring_register(void);

#endif
