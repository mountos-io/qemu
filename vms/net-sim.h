/*
 * Virtual-time network link to an external controller.
 *
 * With VMS_NET set, one hub becomes a link to a controller process over a
 * Unix stream socket. The vCPU stops at every slice end on the virtual clock
 * and waits for the controller. Frames the guest sends leave at the slice end,
 * stamped with their virtual send time. Frames from the controller enter the
 * guest at the virtual times the controller gives. The guest sees no host
 * timing.
 *
 * VMS_NET="sock=<path>,vm=<id>,hub=<hub id>". VMS_NET_TRACE=<path> writes a
 * trace of each barrier, sent frame and received frame.
 *
 * Messages, little endian, each "u32 len | u8 type | body" (len counts type
 * and body):
 *   HELLO (VM to controller): vm u32, version u16, mac[6]
 *   GO (controller to VM): until_ns u64, n u32, then n times
 *     t_ns u64, src_vm u32, src_seq u64, len u32, bytes
 *   DONE (VM to controller): at_ns u64, n u32, then n times
 *     t_ns u64, seq u64, len u32, bytes
 *   BYE (VM to controller): same body as DONE. The last message of a VM.
 *     It replaces the DONE of the open slice after a shutdown request, so
 *     frames sent before the poweroff reach the controller. From the request
 *     on, the link drops frames in both directions.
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

#endif
