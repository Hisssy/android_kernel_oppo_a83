/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __GED_A40_H__
#define __GED_A40_H__

#define GED_A40_GE_ALLOC 100
#define GED_A40_GE_RETAIN 101
#define GED_A40_GE_RELEASE 102
#define GED_A40_GE_GET 103
#define GED_A40_GE_SET 104
#define GED_A40_GPU_TIMESTAMP 105
#define GED_A40_BRIDGE_MAX (64 * 1024 + 16)

int ged_a40_ge_dispatch(struct file *file, unsigned int command,
			const void *input, size_t input_size,
			void *output, size_t output_size);
void ged_a40_ge_undo_ref(struct file *file, int handle);

#endif
