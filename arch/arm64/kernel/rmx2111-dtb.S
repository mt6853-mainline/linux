/* SPDX-License-Identifier: GPL-2.0 */
/*
 * RMX2111 (MT6853) board DTB linked into the kernel image.
 *
 * Stock MTK LK applies the dtbo partition onto the DTB in boot.img; passing
 * a mainline DTB directly causes ufdt_overlay_do_fixups() to fail (lk_crash).
 * Keep the stock DTB in boot.img so LK is happy, and swap in our board DTB
 * in setup_arch() right after setup_machine_fdt().
 */
	.section .rodata, "a"
	.balign 8
	.global _binary_rmx2111_board_dtb_start
	.global _binary_rmx2111_board_dtb_end
_binary_rmx2111_board_dtb_start:
	.incbin "arch/arm64/kernel/rmx2111-board.dtb"
_binary_rmx2111_board_dtb_end:
