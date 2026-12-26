# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_VIDEO_MEDIATEK_MT6853_VCU) += mtk-vcu.o mtk-vcodec-vcu-dec.o mtk-vcodec-vcu-enc.o

mtk-vcu-y := mtk_vcu.o mtk_vcodec_mem.o

mtk-vcodec-vcu-dec-y := \
	mtk_vcodec_util.o \
	mtk_vcodec_intr.o \
	mtk_vcodec_dec_pm.o \
	vdec_vcu_if.o \
	vdec_drv_if.o \
	vdec_common_if.o \
	mtk_vcodec_dec.o \
	mtk_vcodec_dec_drv.o

mtk-vcodec-vcu-enc-y := \
	mtk_vcodec_enc_pm.o \
	venc_vcu_if.o \
	venc_drv_if.o \
	venc_common_if.o \
	mtk_vcodec_enc.o \
	mtk_vcodec_enc_drv.o
