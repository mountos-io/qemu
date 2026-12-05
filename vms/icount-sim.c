/*
 * Exact idle warp of the icount clock. See icount-sim.h.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "qemu/atomic.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qemu/main-loop.h"
#include "qemu/seqlock.h"
#include "qemu/timer.h"
#include "hw/core/cpu.h"
#include "system/cpu-timers-internal.h"
#include "vms/icount-sim.h"

static bool held;

#ifdef CONFIG_VMS_TEST_HOOKS
static uint64_t race_us;

static gpointer race_init(gpointer unused)
{
    const char *v = getenv("VMS_ICOUNT_RACE_US");

    if (v && *v && (qemu_strtou64(v, NULL, 0, &race_us) || race_us > 100000)) {
        error_report("vms: bad VMS_ICOUNT_RACE_US '%s' (0 to 100000)", v);
        exit(1);
    }
    return NULL;
}

static uint64_t race(void)
{
    static GOnce once = G_ONCE_INIT;

    g_once(&once, race_init, NULL);
    return race_us;
}

void vms_icount_race(CPUState *cpu)
{
    if (cpu->halted && race()) {
        qemu_notify_event();
        g_usleep(race_us);
    }
}
#endif

void vms_icount_hold(bool on)
{
    qatomic_store_release(&held, on);
}

static bool open_run(void)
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

int64_t vms_icount_seen(void)
{
    return qatomic_read(&timers_state.qemu_icount);
}

bool vms_icount_no_warp(void)
{
#ifdef CONFIG_VMS_TEST_HOOKS
    if (race()) {
        g_usleep(race_us);
    }
#endif
    return open_run();
}

/*
 * The vCPU thread adds a run to qemu_icount under the clock write lock that
 * the caller holds, so a finished update is visible here. An unchanged count
 * and no open run prove that the deadline read after "seen" saw every
 * executed instruction.
 */
bool vms_icount_moved(int64_t seen)
{
    return qatomic_read(&timers_state.qemu_icount) != seen || open_run();
}
