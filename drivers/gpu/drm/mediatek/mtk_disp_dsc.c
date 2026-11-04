// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>

#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <drm/display/drm_dsc.h>

#include "mtk_disp_dsc.h"

/* MT6853 single-port RGB DSC 1.1, checked against the PECM30 LK registers. */
int mtk_dsc_build_regs(const struct drm_dsc_config *dsc, struct mtk_dsc_regs *regs)
{
	u32 slice_rows, init_delay, bytes_per_line;
	unsigned int i;

	if (!dsc || dsc->dsc_version_major != 1 || dsc->dsc_version_minor != 1 ||
	    dsc->bits_per_component != 8 || dsc->bits_per_pixel != 8 << 4 ||
	    dsc->line_buf_depth != 9 || !dsc->convert_rgb ||
	    dsc->simple_422 || dsc->native_422 || dsc->native_420 || dsc->vbr_enable ||
	    !dsc->pic_width || !dsc->pic_height || !dsc->slice_width || !dsc->slice_height ||
	    (dsc->slice_count != 1 && dsc->slice_count != 2) ||
	    dsc->slice_width * dsc->slice_count != dsc->pic_width ||
	    dsc->pic_height % dsc->slice_height ||
	    dsc->slice_chunk_size != dsc->slice_width ||
	    dsc->initial_xmit_delay > 0x3ff || dsc->initial_scale_value > 0x3f ||
	    dsc->scale_decrement_interval > 0xfff)
		return -EINVAL;

	memset(regs, 0, sizeof(*regs));
	slice_rows = dsc->pic_height / dsc->slice_height;
	bytes_per_line = dsc->slice_chunk_size * dsc->slice_count;
	regs->pic_w = (DIV_ROUND_UP(dsc->pic_width, 3) - 1) << 16 | dsc->pic_width;
	regs->pic_h = (u32)(dsc->pic_height - 1) << 16 | (dsc->pic_height - 1);
	regs->slice_w = (DIV_ROUND_UP(dsc->slice_width, 3) - 1) << 16 | dsc->slice_width;
	regs->slice_h = (u32)(dsc->slice_width % 3) << 30 |
			(slice_rows - 1) << 16 | (dsc->slice_height - 1);
	regs->chunk_size = dsc->slice_chunk_size;
	regs->buf_size = dsc->slice_chunk_size * dsc->slice_height;
	/* Pipeline fill in lines; BOE's 170-pixel transmit delay requires two. */
	init_delay = DIV_ROUND_UP((128 + DIV_ROUND_UP(dsc->initial_xmit_delay, 3)) * 3,
				dsc->slice_width);
	regs->mode = (dsc->slice_count - 1) | min(init_delay, 15U) << 8;
	regs->cfg = 0x22;
	regs->pad = DIV_ROUND_UP(bytes_per_line, 3) * 3 - bytes_per_line;
	if (regs->pad)
		regs->pad |= BIT(2);

	regs->pps[0] = dsc->line_buf_depth | dsc->bits_per_component << 4 |
		       dsc->bits_per_pixel << 8 | dsc->convert_rgb << 18 |
		       dsc->block_pred_enable << 19;
	regs->pps[1] = dsc->initial_xmit_delay | dsc->initial_dec_delay << 16;
	regs->pps[2] = dsc->initial_scale_value | dsc->scale_increment_interval << 16;
	regs->pps[3] = dsc->scale_decrement_interval | dsc->first_line_bpg_offset << 16;
	regs->pps[4] = dsc->nfl_bpg_offset | dsc->slice_bpg_offset << 16;
	regs->pps[5] = dsc->initial_offset | dsc->final_offset << 16;
	regs->pps[6] = dsc->flatness_min_qp | dsc->flatness_max_qp << 8 |
		       dsc->rc_model_size << 16;
	regs->pps[7] = dsc->rc_edge_factor | dsc->rc_quant_incr_limit0 << 8 |
		       dsc->rc_quant_incr_limit1 << 16 | dsc->rc_tgt_offset_high << 24 |
		       (u32)dsc->rc_tgt_offset_low << 28;
	for (i = 0; i < DSC_NUM_BUF_RANGES - 1; i++) {
		if (dsc->rc_buf_thresh[i] > 0xff)
			return -EINVAL;
		regs->pps[8 + i / 4] |= (u32)dsc->rc_buf_thresh[i] << (i % 4 * 8);
	}
	for (i = 0; i < DSC_NUM_BUF_RANGES; i++) {
		const struct drm_dsc_rc_range_parameters *range = &dsc->rc_range_params[i];
		u32 value;

		if (range->range_min_qp > 31 || range->range_max_qp > 31 ||
		    range->range_min_qp > range->range_max_qp || range->range_bpg_offset > 63)
			return -EINVAL;
		value = range->range_min_qp | range->range_max_qp << 5 |
			range->range_bpg_offset << 10;
		regs->pps[12 + i / 2] |= value << (i % 2 * 16);
	}
	return 0;
}
