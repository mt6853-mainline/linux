# SPDX-License-Identifier: GPL-2.0

obj-$(CONFIG_MTK_WIFI_CONSYS) += wlan_consys/
obj-$(CONFIG_MTK_GPS_STP) += gps_stp/

#
# Vendored gen4m Wi-Fi driver (PECM30 / MT6853).
#
# The source is not in this tree yet: it is MediaTek's gen4m driver, taken from
# the MT6895 mainline port (6.18-mt6895-xiaomi-xaga) and adapted here. Drop the
# vendor directories next to this Makefile and the build picks them up without
# further edits; without them everything above still builds.
#
#   wlan_drv_gen4m/   chips/ common/ mgmt/ nic/ nan/ os/ include/ ...
#   wlan_adaptor/     wifi_pwr_on.c, wmt_cdev_wifi.c, wlan_ring.c
#   connadp/          connectivity_build_in_adapter, WMT build-in adapter
#   connfem/          FEM/ANTSEL tables + DT parser
#
# conninfra/ is deliberately NOT part of this port: on MT6853 the CONNSYS side
# is mtk-consys.c plus wlan_consys/ above.
#
WLAN_VENDOR_DIR := $(src)

# Helpers mainline dropped but the vendor sources still use (strncpy(), ...).
subdir-ccflags-y += -include $(src)/mtk_kbuild_compat.h

ifneq ($(wildcard $(WLAN_VENDOR_DIR)/wlan_drv_gen4m/Makefile),)

# Same knobs the MT6895 port sets in its connectivity/Makefile. The chip
# flavour is soc2_2x2: the vendor .ko for this handset carries the
# WIFI_RAM_CODE_soc2_0 firmware name, which only the soc2_2x2 table lists.
export CONFIG_MTK_COMBO_WIFI_HIF := axi
export CONNAC_VER := 2_0
# Must be the bare flavour name: the vendor Makefile selects the chip table
# with $(filter SOC2_2X2,...), which only matches a whole word.
export MTK_COMBO_CHIP := SOC2_2X2
export WLAN_CHIP_ID := 6853
export MTK_ANDROID_WMT := y
export MTK_ANDROID_EMI := y
# MT6853 uses CONNSYS IP set 3: the firmware name is built as
# WIFI_RAM_CODE_soc2_0_<IP_SET><flavor>_1.bin, i.e. "3c" or "3d".
export WIFI_IP_SET := 3
export MTK_WLAN_SERVICE := yes
export MODULE_NAME := wlan_drv_gen4m_6853

# Same as the MT6895 port: "user" turns BUILD_QA_DBG off, which compiles the
# vendor ASSERT() macro into nothing.  During bring-up a BUG() from a
# transient MCU timeout would hide the logs that explain it, so match the
# reference build instead of the default (asserts on).
export TARGET_BUILD_VARIANT := user

# Do not let the vendor tree define cfg80211/mac80211 shims that mainline
# already provides (is_world_regdom and friends).
export KBUILD_SUBDIR_CCFLAGS += MTK_WCN_REMOVE_KERNEL_MODULE

obj-y += wlan_adaptor/
obj-y += wlan_drv_gen4m/

ifneq ($(wildcard $(WLAN_VENDOR_DIR)/connadp/Kbuild),)
obj-y += connadp/
endif
ifneq ($(wildcard $(WLAN_VENDOR_DIR)/connfem/Kbuild),)
obj-y += connfem/
endif

endif # vendored wlan_drv_gen4m present
