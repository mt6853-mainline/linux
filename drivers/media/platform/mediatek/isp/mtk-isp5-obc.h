#ifndef __MTK_ISP5_OBC_H
#define __MTK_ISP5_OBC_H

#include <linux/kernel.h>
#include <linux/v4l2-controls.h>

#define V4L2_CID_MTK_ISP5_RB_BLACK	(V4L2_CID_USER_BASE + 0x1245)
#define ISP5_RB_BLACK_NAME		"Raw Red Blue Black Level Q2"
#define ISP5_BLACK_Q2			256

static inline u32 isp5_obc_gain(u16 black_q2)
{
	return DIV_ROUND_CLOSEST(512 * 4096, 4096 - black_q2);
}

static inline u32 isp5_obc_offset(u16 black_q2)
{
	return BIT(22) - black_q2;
}

#endif
