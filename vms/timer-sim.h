/*
 * Seeded jitter of the guest LAPIC timer.
 *
 * With the object "-object vms-timer-model,id=<id>,seed=<n>,jitter-ns=<n>
 * [,trace=<path>]" present and jitter-ns above 0, each LAPIC timer fires a
 * seeded time after its deadline: at = max(due + J, now), where due is the
 * true deadline, now is the virtual time of the arm and J is a draw below
 * jitter-ns. With -icount shift=0, J is an offset in guest instructions. A
 * search with other seeds then sees other orders of the timer interrupts and
 * the guest work.
 *
 * Draw key: J = mix(mix(mix(seed + salt) ^ APIC id) ^ due) % B. It uses no
 * host time and no count, so the same seed gives the same fire times in each
 * run, and a re-arm of the same deadline fires at the same time. A one-shot
 * timer has B = jitter-ns. A periodic timer of period P = (initial count + 1)
 * << count shift has B = min(jitter-ns, P / 2), and J = 0 when B is 0. The
 * fire then comes before the next deadline (due + P), so its re-arm is never
 * at now and gives no catch-up fire, and two fires are more than P / 2
 * apart: at least P - B + 1. The draw reads P from the APIC registers at
 * the arm and at a reseed. A guest write of the divide configuration while a
 * periodic timer is pending changes P without a re-arm; the pending fire
 * keeps its draw, and the re-arm after the fire draws with the new P. When
 * the new P is less than the draw, deadlines of the new period pass before
 * that fire, and the re-arms after it fire at once until one is after now.
 *
 * Rules: a timer never fires before its deadline or before its arm time. The
 * APIC keeps the true deadline (next_time, timer_expiry), so a periodic timer
 * stays on its period grid, the current count register reads the true count,
 * and the saved APIC state is the upstream state. Only the expire time of the
 * QEMU timer moves. A guest write of the initial count or of the timer LVT
 * between due and the fire first delivers the pending timer interrupt (with
 * the old LVT), as the hardware did at due, and then arms the new timer.
 * This uses only the saved true deadline, so it is the same after a load.
 *
 * Scope: the LAPIC timer of the TCG APIC (one-shot and periodic). TCG has no
 * TSC-deadline mode. The PIT, the HPET, the RTC and the ACPI PM timer do not
 * change.
 *
 * Snapshot: section "vms-timer" (version 4) holds the start seed, the seed
 * in use, jitter-ns, the guest arm count and, for each pending LAPIC timer,
 * the APIC id, the true deadline, the fire time and the period of its draw.
 * A load refuses versions 1 to 3, and fails unless the start seed and
 * jitter-ns are those of the command line and each fire time is at or
 * after its deadline. The seed in use then applies, so a cut taken after a
 * reseed runs with the seed of its branch. The section priority is above
 * the APIC priority, so the section loads before the APICs in each
 * registration order. The APIC load arms the timer from the saved true
 * deadline at the saved fire time, max(at, now), with no draw: a cut never
 * changes a fire time, also after a guest write of the divide
 * configuration. A save fails when an APIC has a deadline and no pending
 * timer. A load refuses more pending timers than LAPIC timers. Section
 * "vms-timer-end" (no data) loads after the APICs and fails the load when
 * an APIC deadline has no saved fire time (that timer then holds its true
 * deadline until the load ends), when a saved fire time has no APIC
 * deadline, or, with jitter-ns above 0, when the snapshot has no vms-timer
 * section. Only a run with the object saves the two sections. A snapshot
 * from a run with no object has neither: with jitter-ns above 0, the check
 * at the end of each load (vms_timer_load_check) fails it, and with jitter
 * off it loads.
 *
 * Reseed: a set of "seed" (qom-set) while the VM is stopped after start
 * gives the seed of a search branch. Each pending timer then fires at the
 * draw of the new seed: max(due + J, now). A set after a load replaces the
 * loaded seed.
 *
 * Trace (text, one line per event, at most one object): "arm apic=<id>
 * now=<ns> due=<ns> at=<ns>" for each arm, with " per=<P>" at the end for
 * a periodic timer, "fire apic=<id> now=<ns>
 * due=<ns>" for each fire, "late apic=<id> now=<ns> due=<ns>" for each
 * delivery by a guest write, "del apic=<id>" for each delete of a pending
 * timer by a guest write (no clock read), "load ..." (as arm, with the
 * saved fire time and the period of its draw) for each timer armed by a
 * load, "reseed seed=<n>" for each seed set after start and
 * "seed ..." (as arm) for each timer armed by it. The trace ends at the guest
 * shutdown request.
 *
 * jitter-ns 0 or no object: the hooks return the upstream value and do
 * nothing else. The object must be on the command line; its settings cannot
 * change after start. jitter-ns is at most VMS_TIMER_MAX_JITTER_NS.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#ifndef VMS_TIMER_SIM_H
#define VMS_TIMER_SIM_H

#include "qemu/timer.h"

#define VMS_TIMER_MAX_JITTER_NS 10000000ULL

/*
 * Returns the expire time for the LAPIC timer of APIC id with the true
 * deadline due. "load" marks an arm by a snapshot load (trace only).
 */
int64_t vms_timer_at(uint32_t id, int64_t due, bool load);

/*
 * True when the LAPIC timer of APIC id with true deadline due (-1: none) is
 * due and its seeded fire has not come. The caller then delivers it before a
 * guest write replaces it. Always false with jitter off.
 */
bool vms_timer_late(uint32_t id, int64_t due);

/*
 * Registers the LAPIC timer of APIC id, with its true deadline at *due
 * (-1: none), for the re-arm after a seed set. lvt, count and shift are the
 * LVT timer, initial count and count shift registers that give the period.
 */
void vms_timer_add(QEMUTimer *timer, uint32_t id, const int64_t *due,
                   const uint32_t *lvt, const uint32_t *count,
                   const int *shift);

/* Removes a timer that vms_timer_add registered. */
void vms_timer_remove(QEMUTimer *timer);

/* Records the fire of the LAPIC timer of APIC id at its true deadline due. */
void vms_timer_fire(uint32_t id, int64_t due);

/*
 * Records the delete of the LAPIC timer of APIC id before the caller deletes
 * timer. Writes a line only when timer is pending.
 */
void vms_timer_del(QEMUTimer *timer, uint32_t id);

/*
 * The LAPIC timer arms by the guest that the model moved since the start of
 * the run: a loaded snapshot gives its count, and a reseed keeps it. Load and
 * reseed arms do not count. Always 0 with jitter off.
 */
uint64_t vms_timer_arms(void);

/* Starts a snapshot load (incoming migration or loadvm). */
void vms_timer_load_begin(void);

/*
 * Ends a snapshot load whose sections all loaded. With jitter-ns above 0,
 * fails unless the vms-timer-end section of this load passed, so the load
 * of a snapshot from a run with no object fails before the guest runs.
 */
bool vms_timer_load_check(Error **errp);

/*
 * With jitter-ns above 0, fails a load ("what": postcopy, COLO) that does not
 * end through vms_timer_load_check. Call it before the load reads a section.
 */
bool vms_timer_load_refuse(const char *what, Error **errp);

#endif
