# SPDX-License-Identifier: GPL-2.0

obj-$(CONFIG_MTK_WIFI_CONSYS) += mtk_wlan_consys.o

# WMT entry points the vendored gen4m driver links against. Only built when
# the driver source has been dropped in next to us.
ifneq ($(wildcard $(src)/../wlan_drv_gen4m/Makefile),)
obj-$(CONFIG_MTK_WIFI_CONSYS) += mtk_wmt_shim.o

ccflags-y += -I$(src)/../compat/include
ccflags-y += -I$(src)/../wlan_adaptor
else
ccflags-y += -I$(src)/../compat/include
endif
