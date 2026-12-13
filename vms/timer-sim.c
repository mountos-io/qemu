/*
 * Seeded jitter of the guest LAPIC timer. See timer-sim.h.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qom/object.h"
#include "qom/object_interfaces.h"
#include "hw/core/qdev.h"
#include "system/runstate.h"
#include "migration/vmstate.h"
#include "vms/timer-sim.h"

#define TIMER_SALT 0x74696d65726a6974ULL
/* LVT timer mode bit 17: periodic (Intel SDM, local APIC timer). */
#define LVT_PERIODIC (1U << 17)

/*
 * A pending LAPIC timer in a snapshot: APIC id, true deadline, fire time
 * and the period that gave the bound of its draw (0: one-shot).
 */
typedef struct VmsTimerPend {
    uint32_t id;
    int64_t due;
    int64_t at;
    uint64_t per;
} VmsTimerPend;

/*
 * Settings of the vms-timer-model object. start is the seed at start (the
 * command line, or the start seed of a loaded snapshot); seed is the seed
 * in use, which a reseed changes. arms counts the guest arms since the start
 * of the run; a load sets it from the snapshot and a reseed keeps it.
 * npend and pend are the pending timers of a snapshot; only the snapshot
 * copy (wire) uses them.
 */
typedef struct VmsTimerModel {
    uint64_t start;
    uint64_t seed;
    uint64_t jitter_ns;
    uint64_t arms;
    int32_t npend;
    VmsTimerPend *pend;
} VmsTimerModel;

/*
 * A registered LAPIC timer: its QEMU timer, APIC id, true deadline, the
 * registers that give its period, and the period of its last draw.
 */
typedef struct VmsTimerRef {
    QEMUTimer *timer;
    uint32_t id;
    const int64_t *due;
    const uint32_t *lvt;
    const uint32_t *count;
    const int *shift;
    uint64_t per;
} VmsTimerRef;

/* The object settings; NULL without the object. */
static VmsTimerModel *model;
/* The settings in a snapshot: copied at save, compared at load. */
static VmsTimerModel wire;
/*
 * Load state: loaded is set when the vms-timer section loads, nload counts
 * the saved fire times that the APIC loads used, and load_err holds the
 * first APIC load that found no saved fire time.
 */
static bool loaded;
static int32_t nload;
static Error *load_err;
/* Set when the vms-timer-end section of the current load passes. */
static bool ended;
static GSList *refs;
static FILE *trace;
static bool shut;

static uint64_t mix(uint64_t x)
{
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}

/*
 * The vCPU thread sets the shutdown request and the main loop clears it
 * before the notifier sets "shut", each with the BQL held, so no line is
 * written after the request.
 */
static bool trace_on(void)
{
    return trace && !shut && !qemu_shutdown_requested_get();
}

static bool on(void)
{
    return model && model->jitter_ns;
}

/* The period of the timer of r in ns, or 0 when it is one-shot. */
static uint64_t period(const VmsTimerRef *r)
{
    if (!r || !(*r->lvt & LVT_PERIODIC)) {
        return 0;
    }
    return ((uint64_t)*r->count + 1) << *r->shift;
}

static VmsTimerRef *ref_of(uint32_t id)
{
    for (GSList *l = refs; l; l = l->next) {
        VmsTimerRef *r = l->data;

        if (r->id == id) {
            return r;
        }
    }
    return NULL;
}

static void trace_arm(const char *kind, uint32_t id, int64_t now,
                      int64_t due, int64_t at, uint64_t p)
{
    if (!trace_on()) {
        return;
    }
    fprintf(trace, "%s apic=%" PRIu32 " now=%" PRId64 " due=%" PRId64
            " at=%" PRId64, kind, id, now, due, at);
    if (p) {
        fprintf(trace, " per=%" PRIu64, p);
    }
    fputc('\n', trace);
    fflush(trace);
}

/* The seeded fire time of the timer of r with true deadline due. */
static int64_t fire_at(VmsTimerRef *r, uint32_t id, int64_t due,
                       const char *kind)
{
    uint64_t p = period(r);
    uint64_t b = p ? MIN(model->jitter_ns, p / 2) : model->jitter_ns;
    int64_t now, at;
    uint64_t j = 0;

    if (b) {
        j = mix(mix(mix(model->seed + TIMER_SALT) ^ id) ^ (uint64_t)due) % b;
    }
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    at = MAX(due + (int64_t)j, now);
    if (r) {
        r->per = p;
    }
    trace_arm(kind, id, now, due, at, p);
    return at;
}

/*
 * The saved fire time of the pending timer of r in the loaded snapshot,
 * with no draw. The snapshot holds the timer exactly when the APIC holds a
 * deadline, so a missing or other entry is a broken snapshot: the true
 * deadline then applies, and the section "vms-timer-end" fails the load.
 */
static int64_t load_at(VmsTimerRef *r, uint32_t id, int64_t due)
{
    const VmsTimerPend *e = NULL;
    int64_t now, at;

    for (int32_t i = 0; i < wire.npend; i++) {
        if (wire.pend[i].id == id) {
            e = &wire.pend[i];
            break;
        }
    }
    if (!loaded || !e || e->due != due) {
        if (!load_err) {
            error_setg(&load_err, "vms: the snapshot has no fire time for "
                       "the LAPIC timer of APIC %" PRIu32 " with deadline %"
                       PRId64, id, due);
        }
        return due;
    }
    nload++;
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    at = MAX(e->at, now);
    if (r) {
        r->per = e->per;
    }
    trace_arm("load", id, now, due, at, e->per);
    return at;
}

int64_t vms_timer_at(uint32_t id, int64_t due, bool load)
{
    if (!on()) {
        return due;
    }
    if (load) {
        return load_at(ref_of(id), id, due);
    }
    model->arms++;
    return fire_at(ref_of(id), id, due, "arm");
}

uint64_t vms_timer_arms(void)
{
    return model ? model->arms : 0;
}

bool vms_timer_late(uint32_t id, int64_t due)
{
    int64_t now;

    if (!on() || due == -1) {
        return false;
    }
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (due > now) {
        return false;
    }
    if (trace_on()) {
        fprintf(trace, "late apic=%" PRIu32 " now=%" PRId64 " due=%" PRId64
                "\n", id, now, due);
        fflush(trace);
    }
    return true;
}

void vms_timer_add(QEMUTimer *timer, uint32_t id, const int64_t *due,
                   const uint32_t *lvt, const uint32_t *count,
                   const int *shift)
{
    VmsTimerRef *r = g_new(VmsTimerRef, 1);

    *r = (VmsTimerRef) { .timer = timer, .id = id, .due = due, .lvt = lvt,
                         .count = count, .shift = shift };
    refs = g_slist_append(refs, r);
}

void vms_timer_remove(QEMUTimer *timer)
{
    for (GSList *l = refs; l; l = l->next) {
        VmsTimerRef *r = l->data;

        if (r->timer == timer) {
            refs = g_slist_delete_link(refs, l);
            g_free(r);
            return;
        }
    }
}

/* Sets the seed and moves each pending fire to its draw under that seed. */
static void reseed(uint64_t seed)
{
    model->seed = seed;
    if (!on()) {
        return;
    }
    if (trace_on()) {
        fprintf(trace, "reseed seed=%" PRIu64 "\n", seed);
        fflush(trace);
    }
    for (GSList *l = refs; l; l = l->next) {
        VmsTimerRef *r = l->data;

        if (*r->due != -1) {
            timer_mod(r->timer, fire_at(r, r->id, *r->due, "seed"));
        }
    }
}

void vms_timer_fire(uint32_t id, int64_t due)
{
    if (!on() || !trace_on()) {
        return;
    }
    fprintf(trace, "fire apic=%" PRIu32 " now=%" PRId64 " due=%" PRId64 "\n",
            id, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), due);
    fflush(trace);
}

/* Reads no clock, so it is safe in each context of a timer delete. */
void vms_timer_del(QEMUTimer *timer, uint32_t id)
{
    if (!on() || !trace_on() || !timer_pending(timer)) {
        return;
    }
    fprintf(trace, "del apic=%" PRIu32 "\n", id);
    fflush(trace);
}

static void wire_clear(void)
{
    g_free(wire.pend);
    wire.pend = NULL;
    wire.npend = 0;
}

/*
 * Saves the settings and the fire time of each pending LAPIC timer. A
 * deadline with no pending timer is a broken APIC state: the save fails.
 */
static int timer_pre_save(void *opaque)
{
    wire_clear();
    wire = *model;
    wire.pend = g_new0(VmsTimerPend, g_slist_length(refs));
    if (!on()) {
        return 0;
    }
    for (GSList *l = refs; l; l = l->next) {
        VmsTimerRef *r = l->data;

        if (*r->due == -1) {
            continue;
        }
        if (!timer_pending(r->timer)) {
            error_report("vms: the LAPIC timer of APIC %" PRIu32 " has "
                         "deadline %" PRId64 " and no pending fire", r->id,
                         *r->due);
            wire_clear();
            return -1;
        }
        wire.pend[wire.npend++] = (VmsTimerPend) {
            .id = r->id, .due = *r->due,
            .at = timer_expire_time_ns(r->timer), .per = r->per };
    }
    return 0;
}

static void timer_post_save(void *opaque)
{
    wire_clear();
}

static int timer_pre_load(void *opaque)
{
    wire_clear();
    error_free(load_err);
    load_err = NULL;
    loaded = false;
    nload = 0;
    return 0;
}

/* The array has at most one entry for each registered LAPIC timer. */
static bool npend_ok(void *opaque, int version_id)
{
    return wire.npend >= 0 && (guint)wire.npend <= g_slist_length(refs);
}

/*
 * A snapshot loads only under its start seed and jitter-ns. Its seed in use
 * (a branch reseed) then applies, before the APIC load arms its timer with
 * the saved fire time. A saved fire time is never before its deadline.
 */
static bool timer_post_load(void *opaque, int version_id, Error **errp)
{
    if (version_id < 4) {
        error_setg(errp, "vms: the vms-timer section has version %d, which "
                   "has no fire times of pending timers; this build loads "
                   "only version 4", version_id);
        return false;
    }
    for (int32_t i = 0; i < wire.npend; i++) {
        const VmsTimerPend *e = &wire.pend[i];

        if (e->due < 0 || e->at < e->due) {
            error_setg(errp, "vms: the snapshot has fire time %" PRId64
                       " for deadline %" PRId64 " of APIC %" PRIu32,
                       e->at, e->due, e->id);
            return false;
        }
        for (int32_t k = 0; k < i; k++) {
            if (wire.pend[k].id == e->id) {
                error_setg(errp, "vms: the snapshot has two pending timers "
                           "of APIC %" PRIu32, e->id);
                return false;
            }
        }
    }
    if (wire.start != model->start || wire.jitter_ns != model->jitter_ns) {
        error_setg(errp, "vms: vms-timer-model has seed %" PRIu64 " jitter-ns %"
                   PRIu64 ", the snapshot has seed %" PRIu64 " jitter-ns %"
                   PRIu64, model->start, model->jitter_ns, wire.start,
                   wire.jitter_ns);
        return false;
    }
    model->seed = wire.seed;
    model->arms = wire.arms;
    loaded = true;
    return true;
}

/*
 * After the APIC loads: each APIC deadline used a saved fire time and each
 * saved fire time was used. With jitter on, the snapshot must have the
 * vms-timer section.
 */
static bool end_post_load(void *opaque, int version_id, Error **errp)
{
    bool ok = true;

    if (on() && !loaded) {
        error_setg(errp, "vms: the snapshot has no vms-timer section");
        ok = false;
    } else if (load_err) {
        error_propagate(errp, load_err);
        load_err = NULL;
        ok = false;
    } else if (nload != wire.npend) {
        error_setg(errp, "vms: the snapshot has %" PRId32 " fire times for "
                   "%" PRId32 " LAPIC timer deadlines", wire.npend, nload);
        ok = false;
    }
    error_free(load_err);
    load_err = NULL;
    loaded = false;
    nload = 0;
    wire_clear();
    ended = ok;
    return ok;
}

void vms_timer_load_begin(void)
{
    ended = false;
}

bool vms_timer_load_check(Error **errp)
{
    if (on() && !ended) {
        error_setg(errp, "vms: vms-timer-model has seed %" PRIu64 " jitter-ns %"
                   PRIu64 ", the snapshot is from a run with no "
                   "vms-timer-model", model->start, model->jitter_ns);
        return false;
    }
    return true;
}

bool vms_timer_load_refuse(const char *what, Error **errp)
{
    if (!on()) {
        return true;
    }
    error_setg(errp, "vms: vms-timer-model has jitter-ns %" PRIu64 ", a %s "
               "load is refused: the timer check at the end of the load does "
               "not run", model->jitter_ns, what);
    return false;
}

static const VMStateDescription vmstate_pend = {
    .name = "vms-timer-pend",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(id, VmsTimerPend),
        VMSTATE_INT64(due, VmsTimerPend),
        VMSTATE_INT64(at, VmsTimerPend),
        VMSTATE_UINT64(per, VmsTimerPend),
        VMSTATE_END_OF_LIST()
    },
};

/*
 * Versions 1 (no start seed) and 2 (no arm count) are refused by the
 * minimum version, version 3 (no fire times) by the post load. A priority
 * above the APIC priority puts this section before the APICs in the stream,
 * so the APIC load finds the saved fire times and the loaded seed.
 * MIG_PRI_APIC + 1 is the GICv3 ITS priority, which no x86 device uses.
 */
QEMU_BUILD_BUG_ON(MIG_PRI_APIC + 1 > MIG_PRI_MAX);
static const VMStateDescription vmstate_timer = {
    .name = "vms-timer",
    .version_id = 4,
    .minimum_version_id = 3,
    .priority = MIG_PRI_APIC + 1,
    .pre_save = timer_pre_save,
    .post_save = timer_post_save,
    .pre_load = timer_pre_load,
    .post_load_errp = timer_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64(start, VmsTimerModel),
        VMSTATE_UINT64(seed, VmsTimerModel),
        VMSTATE_UINT64(jitter_ns, VmsTimerModel),
        VMSTATE_UINT64(arms, VmsTimerModel),
        VMSTATE_INT32_V(npend, VmsTimerModel, 4),
        VMSTATE_VALIDATE("npend at most the LAPIC timer count", npend_ok),
        VMSTATE_STRUCT_VARRAY_ALLOC(pend, VmsTimerModel, npend, 4,
                                    vmstate_pend, VmsTimerPend),
        VMSTATE_END_OF_LIST()
    },
};

/*
 * No data. The default priority puts this section after the APICs, so its
 * post load sees the result of each APIC load.
 */
static const VMStateDescription vmstate_timer_end = {
    .name = "vms-timer-end",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load_errp = end_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_END_OF_LIST()
    },
};

static void shutdown_notify(Notifier *n, void *data)
{
    shut = true;
}

static Notifier shutdown_notifier = { .notify = shutdown_notify };

#define TYPE_VMS_TIMER_MODEL "vms-timer-model"
OBJECT_DECLARE_SIMPLE_TYPE(VmsTimerModelObject, VMS_TIMER_MODEL)

struct VmsTimerModelObject {
    Object parent_obj;
    VmsTimerModel s;
    char *trace;
    bool done;
};

/* The opaque of a number property is its offset in VmsTimerModel. */
static void prop_get(Object *obj, Visitor *v, const char *name, void *opaque,
                     Error **errp)
{
    uint64_t *p = (void *)((char *)&VMS_TIMER_MODEL(obj)->s +
                           (uintptr_t)opaque);

    visit_type_uint64(v, name, p, errp);
}

static void prop_set(Object *obj, Visitor *v, const char *name, void *opaque,
                     Error **errp)
{
    VmsTimerModelObject *o = VMS_TIMER_MODEL(obj);
    uint64_t *p = (void *)((char *)&o->s + (uintptr_t)opaque);

    if (o->done) {
        error_setg(errp, "vms: %s is fixed after start", name);
        return;
    }
    visit_type_uint64(v, name, p, errp);
}

/*
 * After start the seed changes only while the VM is stopped and not loading,
 * so the new draws start at a fixed virtual time. The start seed does not
 * change.
 */
static void seed_set(Object *obj, Visitor *v, const char *name, void *opaque,
                     Error **errp)
{
    VmsTimerModelObject *o = VMS_TIMER_MODEL(obj);
    uint64_t seed;

    if (!visit_type_uint64(v, name, &seed, errp)) {
        return;
    }
    if (!o->done) {
        o->s.seed = seed;
        return;
    }
    if (runstate_is_running() || runstate_check(RUN_STATE_INMIGRATE)) {
        error_setg(errp, "vms: seed changes only while the VM is stopped");
        return;
    }
    reseed(seed);
}

static char *trace_get(Object *obj, Error **errp)
{
    return g_strdup(VMS_TIMER_MODEL(obj)->trace);
}

static void trace_set(Object *obj, const char *value, Error **errp)
{
    VmsTimerModelObject *o = VMS_TIMER_MODEL(obj);

    if (o->done) {
        error_setg(errp, "vms: trace is fixed after start");
        return;
    }
    g_free(o->trace);
    o->trace = g_strdup(value);
}

/*
 * The section must exist before an incoming snapshot loads, so it is
 * registered here, before the devices.
 */
static void model_complete(UserCreatable *uc, Error **errp)
{
    VmsTimerModelObject *o = VMS_TIMER_MODEL(uc);

    if (model) {
        error_setg(errp, "vms: only one vms-timer-model is allowed");
        return;
    }
    if (phase_check(PHASE_MACHINE_READY)) {
        error_setg(errp, "vms: vms-timer-model must be on the command line");
        return;
    }
    if (o->s.jitter_ns > VMS_TIMER_MAX_JITTER_NS) {
        error_setg(errp, "vms: vms-timer-model jitter-ns must be at most %llu",
                   VMS_TIMER_MAX_JITTER_NS);
        return;
    }
    if (o->trace && *o->trace) {
        trace = fopen(o->trace, "w");
        if (!trace) {
            error_setg_errno(errp, errno, "vms: open timer trace '%s'",
                             o->trace);
            return;
        }
    }
    o->done = true;
    o->s.start = o->s.seed;
    model = &o->s;
    vmstate_register(NULL, 0, &vmstate_timer, &wire);
    vmstate_register(NULL, 0, &vmstate_timer_end, &wire);
    qemu_register_shutdown_notifier(&shutdown_notifier);
}

static bool model_prepare_delete(UserCreatable *uc, Error **errp)
{
    error_setg(errp, "vms: vms-timer-model cannot be deleted");
    return false;
}

static void model_class_init(ObjectClass *oc, const void *data)
{
    UserCreatableClass *ucc = USER_CREATABLE_CLASS(oc);

    ucc->complete = model_complete;
    ucc->prepare_delete = model_prepare_delete;
    object_class_property_add(oc, "seed", "uint64", prop_get, seed_set, NULL,
                              (void *)offsetof(VmsTimerModel, seed));
    object_class_property_add(oc, "jitter-ns", "uint64", prop_get, prop_set,
                              NULL, (void *)offsetof(VmsTimerModel, jitter_ns));
    object_class_property_add_str(oc, "trace", trace_get, trace_set);
}

static const TypeInfo model_info = {
    .name = TYPE_VMS_TIMER_MODEL,
    .parent = TYPE_OBJECT,
    .instance_size = sizeof(VmsTimerModelObject),
    .class_init = model_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_USER_CREATABLE },
        { }
    },
};

static void register_types(void)
{
    type_register_static(&model_info);
}
type_init(register_types);
