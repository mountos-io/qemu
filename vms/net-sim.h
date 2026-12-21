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
 * timeout-ms=<n> is the longest wait for data from the controller, and for
 * the controller to read a message the VM sends. When it passes, QEMU exits with status VMS_NET_EXIT_STALL. Zero (the default) gives
 * 10 minutes for the start waits (first GO, RESTORE, GO at resume) and, at a
 * barrier, 100 times the longest slice so far in host time while the VM
 * runs, at least 1 minute. A host signal (SIGTERM, SIGINT, SIGHUP) during a
 * wait for controller data ends QEMU with status 1, also while a vCPU holds
 * the big lock.
 * The object must be on the command line, only one is allowed, and its
 * settings cannot change after start.
 *
 * Messages, little endian, each "u32 len | u8 type | body" (len counts type
 * and body). Protocol version 5:
 *   HELLO (VM to controller): vm u32, version u16, flags u8
 *     (bit 0: restore)
 *   RESTORE (controller to VM, only after a HELLO with restore): tx_seq u64,
 *     tx_dropped u64. Sets the link counters of the snapshot slice end.
 *   GO (controller to VM): until_ns u64, n u32, then n times
 *     t_ns u64, src_vm u32, src_seq u64, len u32, bytes
 *     until_ns must lie after the virtual clock and after the last until_ns.
 *     A frame must have t_ns at or after the virtual clock and before
 *     until_ns. Else the VM exits with status 1. On restore=on the clock
 *     checks of the first GO use the clock that the snapshot loads.
 *   DONE (VM to controller): at_ns u64, n u32, tx_dropped u64,
 *     blk_faults u64, timer_arms u64, then n times t_ns u64, seq u64,
 *     len u32, bytes
 *     tx_dropped counts the frames the link dropped for its limits (a frame
 *     over 64 KiB, over 4096 frames or 16 MiB in a slice) since the start.
 *     blk_faults counts the block requests with a fault that completed at or
 *     before at_ns since the start (vms_aio_faults). timer_arms counts the
 *     LAPIC timer arms by the guest that the timer model moved since the
 *     start of the run (vms_timer_arms); a restored VM continues the count
 *     of its snapshot.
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
 * NIC queue: a frame that finds no receive buffer waits for the NIC, as
 * upstream. At most 1024 frames wait, a full receive ring of the largest size
 * that virtio-net can have, so a guest that takes no frames holds a bounded
 * memory. A frame over that drops with a trace line
 * "rx-drop t=<ns> src=<vm> seq=<n> len=<n> dropped=<count since the start>".
 *
 * Snapshot: section "vms-net" (version 4) holds the virtio-net tx timers kept
 * at the stop, the frames queued in the NIC, the state "takes no frame until
 * it has new buffers" of the NIC, the count of dropped frames and the frames
 * sent after the last DONE. A load of another version fails.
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

/*
 * Exit status of a VM whose controller sent no data within the wait limit. It
 * is even, so the guest exit device (odd values only) cannot give it.
 */
#define VMS_NET_EXIT_STALL 124

/*
 * Exit status of a VM that got a host shutdown request (for example SIGTERM)
 * while it waited for the controller. It is even for the same reason.
 */
#define VMS_NET_EXIT_SIGNAL 120

/* Returns true when hub_id is the hub that links to the controller. */
bool vms_net_owns(int hub_id);

/* Called for each new hub port. Connects to the controller for the owned hub. */
void vms_net_attach(int hub_id, NetClientState *port);

/*
 * True in the main thread for the port of the owned hub and its NIC: a stop or
 * a start of the VM must not flush or purge the frames that wait for the NIC.
 * The upstream flush at a stop drops them, and the one at a start delivers
 * them before the guest asks for frames, so a cut would change what the guest
 * gets. A status write of the guest comes from a vCPU and flushes as upstream.
 */
bool vms_net_keeps(NetClientState *nc);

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
