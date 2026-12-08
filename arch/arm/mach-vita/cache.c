// SPDX-License-Identifier: GPL-2.0+
/*
 * The PL310 L2 (16 ways, 32-byte lines), which the Vita OS leaves enabled and set up from
 * the secure side. Non-secure code may run its maintenance by way and by address, not
 * write its control. A plain invalidate by way would also drop the secure world's dirty
 * lines, so "invalidate all" cleans as well, as the boot loader's l2_clean_inv_all does.
 * By-address operations act on non-secure lines only.
 */

#include <asm/armv7.h>
#include <asm/io.h>
#include <linux/types.h>

#define L2C_BASE		0x1A002000
#define L2C_CACHE_SYNC		(L2C_BASE + 0x730)
#define L2C_INV_PA		(L2C_BASE + 0x770)
#define L2C_CLEAN_INV_PA	(L2C_BASE + 0x7F0)
#define L2C_CLEAN_INV_WAY	(L2C_BASE + 0x7FC)
#define L2C_WAYS		0xFFFF
#define L2C_LINE		32

static void l2c_sync(void)
{
	writel(0, L2C_CACHE_SYNC);
	while (readl(L2C_CACHE_SYNC) & 1)
		;
}

void v7_outer_cache_flush_all(void)
{
	writel(L2C_WAYS, L2C_CLEAN_INV_WAY);
	while (readl(L2C_CLEAN_INV_WAY) & L2C_WAYS)
		;
	l2c_sync();
}

void v7_outer_cache_inval_all(void)
{
	v7_outer_cache_flush_all();
}

void v7_outer_cache_flush_range(u32 start, u32 end)
{
	for (u32 a = start & ~(L2C_LINE - 1); a < end; a += L2C_LINE)
		writel(a, L2C_CLEAN_INV_PA);
	l2c_sync();
}

/* Partial lines at either end are cleaned too: their other bytes are not the caller's */
void v7_outer_cache_inval_range(u32 start, u32 end)
{
	if (start & (L2C_LINE - 1)) {
		start &= ~(L2C_LINE - 1);
		writel(start, L2C_CLEAN_INV_PA);
		start += L2C_LINE;
	}
	if (end & (L2C_LINE - 1)) {
		end &= ~(L2C_LINE - 1);
		writel(end, L2C_CLEAN_INV_PA);
	}
	for (u32 a = start; a < end; a += L2C_LINE)
		writel(a, L2C_INV_PA);
	l2c_sync();
}
