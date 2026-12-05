/*
 * Virtual-time network link to an external controller.
 *
 * With a vms-net-link object, one hub becomes a link to a controller process over a
 * Unix stream socket. The vCPU stops at every slice end on the virtual clock
 * and waits for the controller. Frames the guest sends leave at the slice end,
 * stamped with their virtual send time. Frames from the controller enter the
 * guest at the virtual times the controller gives. The guest sees no host
 * timing.
 *
 * "-object vms-net-link,id=<id>,sock=<path>,vm=<id>,hub=<hub id>" sets the
 * link. restore=on is for a VM that starts from a snapshot (-incoming).
 * trace=<path> writes a trace of each barrier, sent frame and received frame.
 * The object must be on the command line, only one is allowed, and its
 * settings cannot change after start.
 *
 * Messages, little endian, each "u32 len | u8 type | body" (len counts type
 * and body). Protocol version 2:
 *   HELLO (VM to controller): vm u32, version u16, mac[6], flags u8
 *     (bit 0: restore)
 *   RESTORE (controller to VM, only after a HELLO with restore): tx_seq u64,
 *     tx_dropped u64. Sets the link counters of the snapshot slice end.
 *   GO (controller to VM): until_ns u64, n u32, then n times
 *     t_ns u64, src_vm u32, src_seq u64, len u32, bytes
 *   DONE (VM to controller): at_ns u64, n u32, then n times
 *     t_ns u64, seq u64, len u32, bytes
 *   SNAP (controller to VM, empty, in place of a GO): stop at this slice end
 *     for a snapshot. The VM stops at the same instruction and then sends
 *     SNAPPED. At the next start it reads the GO of the next slice.
 *   SNAPPED (VM to controller): tx_seq u64, tx_dropped u64, with the frames
 *     that timers due at the slice end sent after the DONE. Those frames go
 *     in the DONE of the next slice.
 *   BYE (VM to controller): same body as DONE. The last message of a VM.
 *     It replaces the DONE of the open slice after a shutdown request, so
 *     frames sent before the poweroff reach the controller. From the request
 *     on, the link drops frames in both directions.
 *
 * Snapshot: section "vms-net" holds the virtio-net tx timers kept at the stop,
 * the frames queued in the NIC and the frames sent after the last DONE.
 * Pending controller frames and the link counters stay with the controller.
 *
 * Rules: virtio-net needs ioeventfd=off and tx=timer, so that all sends and
 * receives occur in the vCPU thread. Use -icount with sleep=off.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#ifndef VMS_NET_SIM_H
#define VMS_NET_SIM_H

#include "net/net.h"

/* Returns true when hub_id is the hub that links to the controller. */
bool vms_net_owns(int hub_id);

/* Called for each new hub port. Connects to the controller for the owned hub. */
void vms_net_attach(int hub_id, NetClientState *port);

/* Keeps a frame the guest sent until the next slice end. Returns its size. */
ssize_t vms_net_tx(const struct iovec *iov, int iovcnt);

/*
 * virtio-net tx timer of a queue at a device stop. With the link set and the
 * VM stopped, keeps the expire time of a pending timer.
 */
void vms_net_tx_park(DeviceState *dev, int queue, QEMUTimer *t);

/*
 * Expire time for the tx timer at a device start: the kept time, so a stop
 * does not move the flush, or dflt when none is kept.
 */
int64_t vms_net_tx_resume(DeviceState *dev, int queue, int64_t dflt);

#endif
