/*
 * Exact idle warp of the icount clock.
 *
 * With -icount sleep=off, the main loop moves the virtual clock to the next
 * timer deadline when all vCPUs are idle. A vCPU is idle as soon as its HLT
 * sets "halted", but the instructions of that run enter the shared icount
 * only when the vCPU thread accounts them after the run. A warp in that
 * window reads a clock that is short by those instructions, and the next
 * timer then fires late by the same count. The main loop must not warp while
 * a vCPU has an open budget. A budget check after the deadline read is not
 * sufficient: the vCPU thread can account the run and clear its budget
 * between the read and the check. Thus the warp takes the icount before the
 * deadline read and adds the deadline only when, under the clock write lock,
 * the icount did not move and no run is open. The vCPU thread wakes the main
 * loop again after it accounts the run, so the warp occurs later from an
 * exact clock.
 *
 * A stop requested from the vCPU thread (a snapshot at a slice end) takes
 * effect later in the main loop. An idle guest would warp the clock in that
 * window, so the stop would not be at the requested virtual time. The
 * requester holds the warp until the VM starts again.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#ifndef VMS_ICOUNT_SIM_H
#define VMS_ICOUNT_SIM_H

/*
 * Returns true while the idle warp must wait: a vCPU has executed
 * instructions not yet in icount, or a hold is set. In a build with
 * vms-test-hooks, VMS_ICOUNT_RACE_US=<n> sleeps n microseconds first, to
 * widen the window that vms_icount_moved closes.
 */
bool vms_icount_no_warp(void);

/*
 * In a build with vms-test-hooks and VMS_ICOUNT_RACE_US set, a halted vCPU
 * wakes the main loop and sleeps before it accounts its run, so the warp runs
 * while the run is open. Without the hooks it is empty and has no cost.
 */
#ifdef CONFIG_VMS_TEST_HOOKS
void vms_icount_race(CPUState *cpu);
#else
static inline void vms_icount_race(CPUState *cpu)
{
}
#endif

/* Returns the icount that the warp deadline read must contain. */
int64_t vms_icount_seen(void);

/*
 * Returns true when the warp must not add its deadline: the icount differs
 * from "seen" or a run is open. Call with the clock write lock held.
 */
bool vms_icount_moved(int64_t seen);

/* Sets or clears the hold on the idle warp. Call with the BQL held. */
void vms_icount_hold(bool on);

#endif
