/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Force-included into every translation unit of the vendored gen4m driver.
 *
 * The MediaTek sources are written against 4.19/5.10 kernels. Mainline has
 * since dropped a few of the helpers they use; keep the driver source as close
 * to the vendor drop as possible and shim the gaps here instead.
 */
#ifndef __MTK_CONNECTIVITY_KBUILD_COMPAT_H__
#define __MTK_CONNECTIVITY_KBUILD_COMPAT_H__

#include <linux/string.h>
#include <linux/types.h>

/*
 * strncpy() was removed from mainline string.h. The vendor code only relies on
 * the zero-padding behaviour, never on truncation-not-NUL-terminating, so
 * map it onto a bounded copy that always NUL terminates.
 */
static inline char *mtk_compat_strncpy(char *dest, const char *src, size_t n)
{
	size_t len;

	if (!n)
		return dest;

	len = strnlen(src, n - 1);
	memcpy(dest, src, len);
	memset(dest + len, 0, n - len);

	return dest;
}
#define strncpy(dest, src, n) mtk_compat_strncpy((dest), (src), (n))

#endif /* __MTK_CONNECTIVITY_KBUILD_COMPAT_H__ */
