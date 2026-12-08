/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * The Vita's boot loader calls U-Boot with r2 = its boot information, a
 * flattened device tree (board/sony/vita/vita.c). Kept in .data: .bss is
 * not usable before the relocation.
 */

#include <linux/linkage.h>

ENTRY(save_boot_params)
	ldr	ip, =vita_boot_info
	str	r2, [ip]
	b	save_boot_params_ret
ENDPROC(save_boot_params)

	.data
	.align	2
	.global	vita_boot_info
vita_boot_info:
	.word	0
