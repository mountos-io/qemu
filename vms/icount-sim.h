/*
 * Exact idle warp of the icount clock.
 *
 * With -icount sleep=off, the main loop moves the virtual clock to the next
 * timer deadline when all vCPUs are idle. A vCPU is idle as soon as its HLT
 * sets "halted", but the instructions of that run enter the shared icount
 * only when the vCPU thread accounts them after the run. A warp in that
 * window reads a clock that is short by those instructions, and the next
 * timer then fires late by the same count. The main loop must not warp while
 * a vCPU has an open budget. The vCPU thread wakes the main loop again after
 * it accounts the run, so the warp occurs later from an exact clock.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#ifndef VMS_ICOUNT_SIM_H
#define VMS_ICOUNT_SIM_H

/* Returns true while a vCPU has executed instructions not yet in icount. */
bool vms_icount_open_run(void);

#endif
