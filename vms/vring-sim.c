/*
 * State of the virtio queues in a snapshot. See vring-sim.h.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/core/boards.h"
#include "hw/virtio/virtio.h"
#include "hw/virtio/virtio-blk.h"
#include "hw/virtio/virtio-net.h"
#include "migration/vmstate.h"
#include "migration/qemu-file-types.h"
#include "vms/vring-sim.h"

/* Adds the QOM path of each virtio-blk and virtio-net device to a list. */
static int add_path(Object *obj, void *opaque)
{
    if (object_dynamic_cast(obj, TYPE_VIRTIO_BLK) ||
        object_dynamic_cast(obj, TYPE_VIRTIO_NET)) {
        g_ptr_array_add(opaque, object_get_canonical_path(obj));
    }
    return 0;
}

static gint path_cmp(gconstpointer a, gconstpointer b)
{
    return strcmp(*(char *const *)a, *(char *const *)b);
}

/*
 * Record: count u32, per device in path order the path (u32 length and bytes)
 * and the queue count u32, then per queue signalled_used u16,
 * signalled_used_valid u8 and notification u8. The queues in use are the first ones of a device.
 */
static bool vring_save(QEMUFile *f, void *pv, size_t size,
                       const VMStateField *field, JSONWriter *vmdesc,
                       Error **errp)
{
    g_autoptr(GPtrArray) paths = g_ptr_array_new_with_free_func(g_free);

    object_child_foreach_recursive(qdev_get_machine(), add_path, paths);
    g_ptr_array_sort(paths, path_cmp);
    qemu_put_be32(f, paths->len);
    for (guint i = 0; i < paths->len; i++) {
        const char *path = g_ptr_array_index(paths, i);
        VirtIODevice *vdev = VIRTIO_DEVICE(object_resolve_path(path, NULL));
        uint32_t n = virtio_get_num_queues(vdev);

        qemu_put_be32(f, strlen(path));
        qemu_put_buffer(f, (const uint8_t *)path, strlen(path));
        qemu_put_be32(f, n);
        for (uint32_t q = 0; q < n; q++) {
            uint16_t used;
            bool valid = virtio_queue_get_signalled_used(vdev, q, &used);

            qemu_put_be16(f, used);
            qemu_put_byte(f, valid);
            qemu_put_byte(f, virtio_queue_get_notification(
                                 virtio_get_queue(vdev, q)));
        }
    }
    return true;
}

static bool vring_load(QEMUFile *f, void *pv, size_t size,
                       const VMStateField *field, Error **errp)
{
    uint32_t count = qemu_get_be32(f);

    for (uint32_t i = 0; i < count; i++) {
        uint32_t len = qemu_get_be32(f), n;
        g_autofree char *path = NULL;
        Object *obj;

        if (len > 4096) {
            error_setg(errp, "vms: device path of %u bytes in snapshot", len);
            return false;
        }
        path = g_malloc0(len + 1);
        qemu_get_buffer(f, (uint8_t *)path, len);
        n = qemu_get_be32(f);
        obj = object_resolve_path_type(path, TYPE_VIRTIO_DEVICE, NULL);
        if (!obj || n != virtio_get_num_queues(VIRTIO_DEVICE(obj))) {
            error_setg(errp, "vms: %u queues of '%s' in snapshot", n, path);
            return false;
        }
        for (uint32_t q = 0; q < n; q++) {
            uint16_t used = qemu_get_be16(f);
            bool valid = qemu_get_byte(f);

            virtio_queue_set_signalled_used(VIRTIO_DEVICE(obj), q, used, valid);
            virtio_queue_load_notification(VIRTIO_DEVICE(obj), q,
                                           qemu_get_byte(f));
        }
    }
    return true;
}

static const VMStateInfo vring_info = {
    .name = "vms-vring-state",
    .load = vring_load,
    .save = vring_save,
};

static const VMStateDescription vmstate_vring = {
    .name = "vms-vring",
    .version_id = 1,
    .minimum_version_id = 1,
    .priority = MIG_PRI_LOW,
    .fields = (const VMStateField[]) {
        {
            .name = "state",
            .info = &vring_info,
            .flags = VMS_SINGLE,
        },
        VMSTATE_END_OF_LIST()
    },
};

void vms_vring_register(void)
{
    static bool registered;

    if (!registered) {
        registered = true;
        vmstate_register(NULL, 0, &vmstate_vring, &registered);
    }
}
