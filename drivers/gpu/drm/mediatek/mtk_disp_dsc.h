// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>

#ifndef __MTK_DISP_DSC_H__
#define __MTK_DISP_DSC_H__

#include <linux/types.h>

struct drm_dsc_config;

struct mtk_dsc_regs {
	u32 pic_w;
	u32 pic_h;
	u32 slice_w;
	u32 slice_h;
	u32 chunk_size;
	u32 buf_size;
	u32 mode;
	u32 cfg;
	u32 pad;
	u32 pps[20];
};

int mtk_dsc_build_regs(const struct drm_dsc_config *dsc, struct mtk_dsc_regs *regs);

#endif
