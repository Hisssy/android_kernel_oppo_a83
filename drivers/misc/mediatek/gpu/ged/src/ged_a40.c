/* SPDX-License-Identifier: GPL-2.0 */
/* The A.40 graphics allocator passes GED handles as native-handle integers. */
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/random.h>
#include <linux/slab.h>

#include "ged_base.h"
#include "ged_bridge.h"
#include "ged_a40.h"

#define A40_GE_MAX_REGIONS 64
#define A40_GE_MAX_ENTRIES 1024
#define A40_GE_MAX_BYTES (64 * 1024)

struct a40_ge_entry {
	int handle;
	int refs;
	unsigned int region_count;
	unsigned int offsets[A40_GE_MAX_REGIONS + 1];
	u32 data[];
};

struct a40_ge_ref {
	struct list_head link;
	struct a40_ge_entry *entry;
	int count;
};

struct a40_ge_client {
	GED_FILE_PRIVATE_BASE base;
	struct list_head refs;
};

/* Protects the registry, references and metadata. */
static DEFINE_MUTEX(a40_ge_lock);
static DEFINE_IDR(a40_ge_entries);
static unsigned int a40_ge_entry_count;

static struct a40_ge_ref *a40_ge_find_ref(struct a40_ge_client *client, int handle)
{
	struct a40_ge_ref *ref;

	if (client)
		list_for_each_entry(ref, &client->refs, link)
			if (ref->entry->handle == handle)
				return ref;
	return NULL;
}

static int a40_ge_drop(struct a40_ge_ref *ref, int count)
{
	struct a40_ge_entry *entry = ref->entry;
	int remaining = entry->refs - count;

	ref->count -= count;
	if (!ref->count) {
		list_del(&ref->link);
		kfree(ref);
	}
	entry->refs = remaining;
	if (!remaining) {
		idr_remove(&a40_ge_entries, entry->handle);
		a40_ge_entry_count--;
		kfree(entry);
	}
	return remaining;
}

static void a40_ge_close(void *data)
{
	struct a40_ge_client *client = data;
	struct a40_ge_ref *ref, *next;

	mutex_lock(&a40_ge_lock);
	list_for_each_entry_safe(ref, next, &client->refs, link)
		a40_ge_drop(ref, ref->count);
	mutex_unlock(&a40_ge_lock);
	kfree(client);
}

static int a40_ge_retain(struct file *file, struct a40_ge_entry *entry)
{
	struct a40_ge_client *client = file->private_data;
	struct a40_ge_ref *ref;

	if (entry->refs == INT_MAX)
		return -EOVERFLOW;

	if (!client) {
		client = kzalloc(sizeof(*client), GFP_KERNEL);
		if (!client)
			return -ENOMEM;
		client->base.free_func = a40_ge_close;
		INIT_LIST_HEAD(&client->refs);
		file->private_data = client;
	}

	ref = a40_ge_find_ref(client, entry->handle);
	if (!ref) {
		ref = kzalloc(sizeof(*ref), GFP_KERNEL);
		if (!ref)
			return -ENOMEM;
		ref->entry = entry;
		list_add(&ref->link, &client->refs);
	}
	ref->count++;
	return ++entry->refs;
}

static int a40_ge_alloc(struct file *file, const GED_BRIDGE_IN_GE_ALLOC *input,
			size_t input_size)
{
	struct a40_ge_entry *entry;
	unsigned int i, bytes = 0;
	int ret, attempts;

	if (input->region_num <= 0 || input->region_num > A40_GE_MAX_REGIONS ||
	    input->region_num > (input_size - sizeof(*input)) / sizeof(u32))
		return -EINVAL;

	for (i = 0; i < input->region_num; i++) {
		u32 size = input->region_sizes[i];

		if (size % sizeof(u32) || size > A40_GE_MAX_BYTES - bytes)
			return -EINVAL;
		bytes += size;
	}

	if (a40_ge_entry_count >= A40_GE_MAX_ENTRIES)
		return -ENOMEM;

	entry = kzalloc(sizeof(*entry) + bytes, GFP_KERNEL);
	if (!entry)
		return -ENOMEM;
	entry->region_count = input->region_num;
	for (i = 0; i < entry->region_count; i++)
		entry->offsets[i + 1] = entry->offsets[i] +
			input->region_sizes[i] / sizeof(u32);

	/* Userspace treats the positive handle as opaque. Keep it nonsequential. */
	for (attempts = 0; attempts < 4; attempts++) {
		int handle = (get_random_int() & 0x3fffffff) + 1;

		ret = idr_alloc(&a40_ge_entries, entry, handle, handle + 1, GFP_KERNEL);
		if (ret != -ENOSPC)
			break;
	}
	if (ret < 0)
		goto free_entry;

	entry->handle = ret;
	ret = a40_ge_retain(file, entry);
	if (ret < 0) {
		idr_remove(&a40_ge_entries, entry->handle);
		goto free_entry;
	}
	a40_ge_entry_count++;
	return entry->handle;

free_entry:
	kfree(entry);
	return ret;
}

static int a40_ge_transfer(struct file *file, bool write, const int *input,
			   size_t input_size, u32 *output, size_t output_size)
{
	struct a40_ge_ref *ref;
	struct a40_ge_entry *entry;
	int region = input[1], offset = input[2], words = input[3];
	unsigned int begin, length;
	size_t payload;

	payload = write ? input_size - 4 * sizeof(int) : output_size - sizeof(int);
	if (words < 0 || words > payload / sizeof(u32) || offset < 0)
		return -EINVAL;

	ref = a40_ge_find_ref(file->private_data, input[0]);
	if (!ref)
		return -ENOENT;
	entry = ref->entry;
	if (region < 0 || region >= entry->region_count)
		return -EINVAL;
	begin = entry->offsets[region];
	length = entry->offsets[region + 1] - begin;
	if (offset > length || words > length - offset)
		return -EINVAL;

	if (write)
		memcpy(entry->data + begin + offset, input + 4, words * sizeof(u32));
	else
		memcpy(output + 1, entry->data + begin + offset, words * sizeof(u32));
	return 0;
}

void ged_a40_ge_undo_ref(struct file *file, int handle)
{
	struct a40_ge_ref *ref;

	mutex_lock(&a40_ge_lock);
	ref = a40_ge_find_ref(file->private_data, handle);
	if (ref)
		a40_ge_drop(ref, 1);
	mutex_unlock(&a40_ge_lock);
}

int ged_a40_ge_dispatch(struct file *file, unsigned int command,
			const void *input, size_t input_size,
			void *output, size_t output_size)
{
	const int *args = input;
	int *result = output;
	struct a40_ge_entry *entry;
	struct a40_ge_ref *ref;
	int ret;

	/* The legacy timestamp reply only contains eError. */
	if (command == GED_A40_GPU_TIMESTAMP) {
		GED_BRIDGE_OUT_GPU_TIMESTAMP timestamp = { 0 };

		if (input_size < sizeof(GED_BRIDGE_IN_GPU_TIMESTAMP) ||
		    output_size < sizeof(*result))
			return -EINVAL;
		ret = ged_bridge_gpu_timestamp((void *)input, &timestamp);
		*result = timestamp.eError;
		return ret;
	}

	if (input_size < sizeof(*args) || output_size < sizeof(*result))
		return -EINVAL;
	if (command <= GED_A40_GE_RELEASE && output_size < 2 * sizeof(*result))
		return -EINVAL;
	if (command >= GED_A40_GE_GET && input_size < 4 * sizeof(*args))
		return -EINVAL;

	mutex_lock(&a40_ge_lock);
	switch (command) {
	case GED_A40_GE_ALLOC:
		ret = a40_ge_alloc(file, input, input_size);
		result[0] = ret > 0 ? ret : 0;
		result[1] = ret > 0 ? GED_OK : GED_ERROR_OOM;
		break;
	case GED_A40_GE_RETAIN:
		entry = idr_find(&a40_ge_entries, *args);
		ret = entry ? a40_ge_retain(file, entry) : -ENOENT;
		result[0] = ret;
		result[1] = ret < 0 ? GED_ERROR_INVALID_PARAMS : GED_OK;
		break;
	case GED_A40_GE_RELEASE:
		ref = a40_ge_find_ref(file->private_data, *args);
		ret = ref ? a40_ge_drop(ref, 1) : -ENOENT;
		result[0] = ret;
		result[1] = ret < 0 ? GED_ERROR_INVALID_PARAMS : GED_OK;
		break;
	default:
		*result = a40_ge_transfer(file, command == GED_A40_GE_SET,
					  args, input_size, output, output_size);
		break;
	}
	mutex_unlock(&a40_ge_lock);
	return 0;
}
