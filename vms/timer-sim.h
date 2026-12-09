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
 * Draw key: J = mix(mix(mix(seed + salt) ^ APIC id) ^ due) % jitter-ns. It
 * uses no host time and no count, so the same seed gives the same fire times
 * in each run, and a re-arm of the same deadline fires at the same time.
 *
 * Rules: a timer never fires before its deadline or before its arm time. The
 * APIC keeps the true deadline (next_time, timer_expiry), so a periodic timer
 * stays on its period grid, the current count register reads the true count,
 * and the saved APIC state is the upstream state. Only the expire time of the
 * QEMU timer moves. A guest write of the initial count or of the timer LVT
 * between due and the fire replaces the pending fire, as on a host whose
 * timer fires late.
 *
 * Scope: the LAPIC timer of the TCG APIC (one-shot and periodic). TCG has no
 * TSC-deadline mode. The PIT, the HPET, the RTC and the ACPI PM timer do not
 * change.
 *
 * Snapshot: the draw is a pure function, so it has no state. Section
 * "vms-timer" holds seed and jitter-ns, and a load under other settings
 * fails. The APIC load arms the timer again from the saved true deadline with
 * the same draw.
 *
 * Trace (text, one line per event, at most one object): "arm apic=<id>
 * now=<ns> due=<ns> at=<ns>" for each arm, "fire apic=<id> now=<ns>
 * due=<ns>" for each fire, "load apic=<id> due=<ns> at=<ns>" for each timer
 * armed by a load. The trace ends at the guest shutdown request.
 *
 * jitter-ns 0 or no object: the hooks return the upstream value and do
 * nothing else. The object must be on the command line; its settings cannot
 * change after start. jitter-ns is at most VMS_TIMER_MAX_JITTER_NS.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#ifndef VMS_TIMER_SIM_H
#define VMS_TIMER_SIM_H

#define VMS_TIMER_MAX_JITTER_NS 10000000ULL

/*
 * Returns the expire time for the LAPIC timer of APIC id with the true
 * deadline due. "load" marks an arm by a snapshot load (trace only).
 */
int64_t vms_timer_at(uint32_t id, int64_t due, bool load);

/* Records the fire of the LAPIC timer of APIC id at its true deadline due. */
void vms_timer_fire(uint32_t id, int64_t due);

#endif
