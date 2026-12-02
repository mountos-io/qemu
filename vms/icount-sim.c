/*
 * Exact idle warp of the icount clock. See icount-sim.h.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "qemu/atomic.h"
#include "hw/core/cpu.h"
#include "vms/icount-sim.h"

static bool held;

void vms_icount_hold(bool on)
{
    qatomic_store_release(&held, on);
}

/*
 * The vCPU thread sets icount_budget before a run and sets it to zero after
 * it adds the run to icount (after the seqlock write barrier). Thus a zero
 * budget read here means icount holds all executed instructions.
 */
bool vms_icount_no_warp(void)
{
    CPUState *cpu;

    if (qatomic_load_acquire(&held)) {
        return true;
    }
    CPU_FOREACH(cpu) {
        if (qatomic_load_acquire(&cpu->icount_budget)) {
            return true;
        }
    }
    return false;
}
