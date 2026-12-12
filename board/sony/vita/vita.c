// SPDX-License-Identifier: GPL-2.0+
/*
 * PlayStation Vita. U-Boot is the second stage of the bare-metal boot loader
 * (LineageOS device/sony/vita/bootloader), which the Vita OS starts and which
 * sets up the clocks, the display and the memory card. It calls U-Boot with
 * r2 = a flattened device tree of what U-Boot needs from it:
 *
 *   /memory reg		the DRAM U-Boot may use (base, size)
 *   /chosen vita,return	where vitaboot hands the boot back to it
 *   /framebuffer		the display it set up, if any (simple-framebuffer)
 *
 * fastboot's `boot` (vitaandroid ram) starts Linux from here instead (vita_direct):
 * ft_board_setup copies into the kernel's DTB what the boot loader would patch, taken
 * from the boot information.
 * vitafastboot is fastboot on the multi-connector's USB (drivers/usb/gadget/vita_udc.c),
 * flashing emmc's partitions through msif 1.
 *
 * U-Boot runs with its caches on (enable_caches) and returns there with them off,
 * cleaned to the DRAM through the L2 (mach-vita/cache.c), and r0 = the mode: vitaboot's
 * Android, recovery or fastboot, which the boot loader boots as it would
 * have itself, a reset or power-off, which it carries out (a reset after fastboot rewrote
 * a card file restarts the Vita OS, whose loader maps the files again), or a kernel
 * bootz set up (extlinux), r1 = where (struct vita_linux), which the boot
 * loader boots with the DTB patches and hardware hand-over it gives Android.
 */

#include <android_image.h>
#include <bcb.h>
#include <blk.h>
#include <button.h>
#include <command.h>
#include <console.h>
#include <dm.h>
#include <env.h>
#include <cpu_func.h>
#include <errno.h>
#include <fastboot.h>
#include <fdt_support.h>
#include <g_dnl.h>
#include <hang.h>
#include <image.h>
#include <init.h>
#include <lmb.h>
#include <malloc.h>
#include <part.h>
#include <video.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/system.h>
#include <linux/libfdt.h>
#include <linux/usb/gadget.h>

DECLARE_GLOBAL_DATA_PTR;

extern ulong vita_boot_info;	/* mach-vita/lowlevel.S */

/* The boot loader's power/restart choices, in its numbering */
enum { VITA_REBOOT = 3, VITA_POWER_OFF = 4, VITA_RESTART_OS = 6 };

/* Whether fastboot rewrote a card file (fastboot.c): the handed-over extents are stale */
__weak bool vita_files_rewritten(void)
{
	return false;
}

__weak int vita_ux0_file_extents(const char *path, u32 *cells, int max_extents)
{
	return 0;
}

static bool vita_extents_stale(void)
{
	if (!vita_files_rewritten())
		return false;
	printf("The card's files changed (fastboot): restart, so the loader maps them again\n");
	return true;
}

/* Unused; U-Boot boots Android, recovery, Linux, and fastboot directly */

/*
 * Linux's own layout, as the boot loader checks it: the zImage decompresses the kernel to
 * 0x41008000 (its page tables from LINUX_PHYS) and needs ZIMAGE_WORK past its end
 */
#define LINUX_PHYS		0x41004000
#define ZIMAGE_WORK		0x100000
#define ZIMAGE_MAGIC		0x016F2818
#define DTB_MAX_SIZE		0x100000
#define VITA_ANDROID_ADDR	0x50000000	/* a boot image as read from its partition */
#define DMAC5_TRNG		0xE041003C
#define RNG_SEED_WORDS		16

static const void *vita_info(void)
{
	const void *fdt = (const void *)vita_boot_info;

	if (!fdt || fdt_check_header(fdt)) {
		printf("No boot information from the Vita's boot loader (r2 %08lx): start "
		       "U-Boot from it\n", vita_boot_info);
		return NULL;
	}
	return fdt;
}

static int vita_info_u32(const char *path, const char *prop, int n, u32 *val)
{
	const void *fdt = vita_info();
	const fdt32_t *cell;
	int node, len, i;

	if (!fdt)
		return -EINVAL;
	node = fdt_path_offset(fdt, path);
	cell = node < 0 ? NULL : fdt_getprop(fdt, node, prop, &len);
	if (!cell || len != n * 4) {
		printf("The boot information has no %s %s of %d cells\n", path, prop, n);
		return -EINVAL;
	}
	for (i = 0; i < n; i++)
		val[i] = fdt32_to_cpu(cell[i]);
	return 0;
}

/* A string of the boot information's /chosen, or NULL */
static const char *vita_chosen(const char *prop)
{
	const void *info = vita_info();
	int chosen = info ? fdt_path_offset(info, "/chosen") : -1;

	return chosen < 0 ? NULL : fdt_getprop(info, chosen, prop, NULL);
}

/* The console model's root compatible, as the boot loader names it */
static const char *vita_model(void)
{
	const char *compat = vita_chosen("vita,compatible");

	if (!compat)
		printf("The boot information names no model (vita,compatible)\n");
	return compat;
}

int dram_init(void)
{
	u32 reg[2];
	int ret;

	ret = vita_info_u32("/memory", "reg", 2, reg);
	if (ret)
		return ret;
	gd->ram_base = reg[0];
	gd->ram_size = reg[1];
	return 0;
}

int board_init(void)
{
	return 0;
}

/*
 * The DRAM write-back. The framebuffer write-through, which the A9's L1 treats as
 * uncached: stores merge in the write buffer and reach the display without a flush.
 * The I-cache may hold lines from before the boot loader turned it off.
 */
void enable_caches(void)
{
	const void *info = vita_info();
	const fdt32_t *reg;
	int fb, len;

	invalidate_icache_all();
	icache_enable();
	dcache_enable();
	fb = info ? fdt_path_offset(info, "/framebuffer") : -1;
	reg = fb < 0 ? NULL : fdt_getprop(info, fb, "reg", &len);
	if (reg && len == 8)
		mmu_set_region_dcache_behaviour(fdt32_to_cpu(reg[0]), fdt32_to_cpu(reg[1]),
						DCACHE_WRITETHROUGH);
}

/* The children of info's node src, with all their properties, under fdt's node dst */
static int vita_copy_children(void *fdt, int dst, const void *info, int src)
{
	int child, prop, node, len, err;

	fdt_for_each_subnode(child, info, src) {
		node = fdt_add_subnode(fdt, dst, fdt_get_name(info, child, NULL));
		if (node < 0)
			return node;
		fdt_for_each_property_offset(prop, info, child) {
			const char *name;
			const void *val = fdt_getprop_by_offset(info, prop, &name, &len);

			err = val ? fdt_setprop(fdt, node, name, val, len) : len;
			if (err)
				return err;
		}
	}
	return 0;
}

/*
 * The boot loader's card and disks for vita_msif: /msif's properties (vita,card, vita,ux0,
 * vita,sd-*) and children (label, vita,extents, read-only) onto the card's node. The room
 * is the DTB's padding (SYS_DTC_PAD_BYTES).
 */
static int vita_fix_disks(void *fdt, const void *info)
{
	int src, dst, prop, len;

	src = fdt_path_offset(info, "/msif");
	dst = fdt_node_offset_by_compatible(fdt, -1, "vita,msif");
	if (src < 0 || dst < 0) {
		printf("The boot information has no disks: update vita-android-bootloader.bin\n");
		return -EINVAL;
	}
	fdt_for_each_property_offset(prop, info, src) {
		const char *name;
		const void *val = fdt_getprop_by_offset(info, prop, &name, &len);

		if (!val)
			return len;
		if (strncmp(name, "vita,", 5))
			continue;
		if (fdt_setprop(fdt, dst, name, val, len)) {
			printf("U-Boot's device tree has no room for the boot loader's card: raise "
			       "CONFIG_SYS_DTC_PAD_BYTES\n");
			return -ENOSPC;
		}
	}
	if (vita_copy_children(fdt, dst, info, src)) {
		printf("U-Boot's device tree has no room for the boot loader's disks: raise "
		       "CONFIG_SYS_DTC_PAD_BYTES\n");
		return -ENOSPC;
	}
	return 0;
}

/* The framebuffer node takes the boot loader's, same-sized cells */
int board_fix_fdt(void *fdt)
{
	static const char *const props[] = { "reg", "width", "height", "stride" };
	const void *info = vita_info();
	int src, dst, i, len, ret;

	if (!info)
		return -EINVAL;
	ret = vita_fix_disks(fdt, info);
	if (ret)
		return ret;
	dst = fdt_path_offset(fdt, "/framebuffer");
	if (dst < 0)
		return dst;
	src = fdt_path_offset(info, "/framebuffer");
	if (src < 0)
		return 0;
	for (i = 0; i < ARRAY_SIZE(props); i++) {
		const void *val = fdt_getprop(info, src, props[i], &len);
		int dst_len, err;

		if (!val || !fdt_getprop(fdt, dst, props[i], &dst_len) || len != dst_len) {
			printf("The boot information's framebuffer %s does not fit\n", props[i]);
			return -EINVAL;
		}
		err = fdt_setprop_inplace(fdt, dst, props[i], val, len);
		if (err)
			return err;
	}
	return fdt_setprop_string(fdt, dst, "status", "okay");
}

/* The disks, the model and why the boot loader started, from the boot information */
static void vita_info_show(void)
{
	const void *fdt = vita_info();
	const char *model, *restart, *card;
	int msif, chosen, node, len;

	if (!fdt)
		return;
	chosen = fdt_path_offset(fdt, "/chosen");
	msif = fdt_path_offset(fdt, "/msif");
	if (chosen < 0 || msif < 0) {
		printf("The boot information has no disks: update vita-android-bootloader.bin\n");
		return;
	}
	card = fdt_getprop(fdt, msif, "vita,card", NULL);
	printf("Card: %s\n", !card ? "unknown" : !strcmp(card, "sd") ?
	       "an SD card in the game card slot" : "the memory card");
	fdt_for_each_subnode(node, fdt, msif) {
		const fdt32_t *ext = fdt_getprop(fdt, node, "vita,extents", &len);
		u64 sectors = 0;

		for (int i = 0; ext && i + 1 < len / 4; i += 2)
			sectors += fdt32_to_cpu(ext[i + 1]);
		printf("Disk %s: %d extents, %llu MiB%s\n", fdt_get_name(fdt, node, NULL),
		       ext ? len / 8 : 0, sectors >> 11,
		       fdt_getprop(fdt, node, "read-only", NULL) ? ", read only" : "");
	}
	model = fdt_getprop(fdt, chosen, "vita,compatible", NULL);
	restart = fdt_getprop(fdt, chosen, "vita,restart", NULL);
	printf("Model: %s; %s%s\n", model ? model : "unknown",
	       restart ? "restarted for " : "the first start", restart ? restart : "");
}

/* 1 when @key stands on its own in the card's cmdline.txt (vita,cmdline) */
static bool vita_cmdline_has(const char *key)
{
	const char *line = vita_chosen("vita,cmdline"), *p;
	size_t n = strlen(key);

	for (p = line; p && (p = strstr(p, key)); p += n)
		if ((p == line || p[-1] == ' ') &&
		    (!p[n] || p[n] == ' ' || p[n] == '\n' || p[n] == '\r'))
			return true;
	return false;
}

static bool vita_button_held(const char *label)
{
	struct udevice *dev;

	if (button_get_by_label(label, &dev)) {
		printf("No '%s' button: the DT's syscon buttons are missing\n", label);
		return false;
	}
	return button_get_state(dev) == BUTTON_ON;
}

/*
 * What boots, first match wins; the boot loader only passes a restart's reason. A restart's
 * reason counts before cmdline.txt, which only decides a first start:
 *   fastboot  a restart into the boot loader, vita.fastboot, Down held, or misc's
 *             bootloader message "bootonce-bootloader" (Android's init and fastboot's
 *             reboot-bootloader write it; cleared here when fastboot starts)
 *   recovery  a restart into recovery, vita.recovery, Up held, or "boot-recovery"
 *             (recovery clears it when it is done)
 *   the menu  Triangle held (no countdown)
 *   Android   otherwise, via the 5-second boot menu (first entry)
 */
static void vita_pick_boot(void)
{
	const char *restart = vita_chosen("vita,restart");
	const char *cmd = NULL, *why = NULL;
	bool bcb_bootloader = false, bcb_recovery = false;
	char misc[] = "misc", msg[33];

	if (bcb_find_partition_and_load("msif", 1, misc)) {
		printf("misc: no bootloader message: emmc.img needs a misc partition (mkemmc.py)\n");
	} else if (bcb_get(BCB_FIELD_COMMAND, msg, sizeof(msg))) {
		printf("misc: the bootloader message has no command field\n");
	} else {
		bcb_bootloader = !strcmp(msg, "bootonce-bootloader");
		bcb_recovery = !strcmp(msg, "boot-recovery");
		if (msg[0] && !bcb_bootloader && !bcb_recovery)
			printf("misc: command '%s' is not for the boot loader\n", msg);
	}

	if (restart && !strcmp(restart, "bootloader")) {
		cmd = "vitafastboot";
		why = "restarted into the boot loader";
	} else if (restart && !strcmp(restart, "recovery")) {
		cmd = "vitaandroid recovery";
		why = "restarted into recovery";
	} else if (!restart && vita_cmdline_has("vita.fastboot")) {
		cmd = "vitafastboot";
		why = "vita.fastboot in cmdline.txt";
	} else if (vita_button_held("down")) {
		cmd = "vitafastboot";
		why = "Down held";
	} else if (bcb_bootloader) {
		cmd = "vitafastboot";
		why = "misc: bootonce-bootloader";
	} else if (!restart && vita_cmdline_has("vita.recovery")) {
		cmd = "vitaandroid recovery";
		why = "vita.recovery in cmdline.txt";
	} else if (!restart && vita_cmdline_has("vita.linux")) {
		cmd = "sysboot msif ${vita_ux0} any ${scriptaddr} /data/linux/extlinux.conf";
		why = "vita.linux in cmdline.txt";
	} else if (vita_button_held("up")) {
		cmd = "vitaandroid recovery";
		why = "Up held";
	} else if (vita_button_held("triangle")) {
		cmd = "bootmenu -1";
		why = "Triangle held";
	} else if (bcb_recovery) {
		cmd = "vitaandroid recovery";
		why = "misc: boot-recovery";
	}

	/* fastboot consumes bootonce-bootloader, whatever picked it; flashing misc fixes a failure */
	if (cmd && !strcmp(cmd, "vitafastboot") && bcb_bootloader) {
		if (bcb_set(BCB_FIELD_COMMAND, "") || bcb_store())
			printf("misc: clearing bootonce-bootloader failed: flash misc.img in full\n");
		else
			printf("misc: bootonce-bootloader cleared\n");
	}
	bcb_reset();
	if (!cmd)
		return;
	printf("Boot mode: %s (%s)\n", cmd, why);
	env_set("preboot", cmd);
}

/* The screen joins the UART when the boot loader set one up; fastboot's serial is its */
/*
 * The menu's ux0 (vita_ux0, msif 0's): the memory card's SCE partition, or an SD card's
 * exFAT over the whole card (StorageMgr's layout)
 */
static void vita_set_ux0(void)
{
	const void *fdt = vita_info();
	const char *card;
	u32 ux0;

	card = fdt ? fdt_getprop(fdt, fdt_path_offset(fdt, "/msif"), "vita,card", NULL) : NULL;
	if (!card || vita_info_u32("/msif", "vita,ux0", 1, &ux0))
		return;
	if (strcmp(card, "sd")) {
		env_set("vita_ux0", "0#ux0");
	} else if (!ux0) {
		env_set("vita_ux0", "0");
	} else {
		env_set("vita_ux0", NULL);
		printf("ux0 starts at the SD card's sector %u: Linux from ux0:data/linux needs "
		       "exFAT over the whole card\n", ux0);
	}
}

int board_late_init(void)
{
	const char *serial = vita_chosen("vita,serial");
	struct video_priv *priv;
	struct udevice *dev;
	int ret;

	vita_info_show();
	vita_set_ux0();
	if (serial && *serial)
		env_set("serial#", serial);
	vita_pick_boot();

	ret = uclass_first_device_err(UCLASS_VIDEO, &dev);
	if (ret) {
		printf("Screen: none (%d)\n", ret);
		return 0;
	}
	priv = dev_get_uclass_priv(dev);
	printf("Screen: %ux%u at %p\n", priv->xsize, priv->ysize, priv->fb);
	if (env_set("stdout", "serial,vidconsole") || env_set("stderr", "serial,vidconsole"))
		printf("Screen: not taken as the console (stdout %s)\n", env_get("stdout"));
	return 0;
}

/* U-Boot boots all targets directly */

struct vita_region {
	const char *name;
	ulong start, size;
};

/* Each region in the DRAM and none sharing a byte with another */
static int vita_regions_ok(const struct vita_region *r, int n)
{
	ulong ram_end = gd->ram_base + gd->ram_size;

	for (int i = 0; i < n; i++) {
		if (r[i].size && (r[i].start < gd->ram_base || r[i].start >= ram_end ||
				  r[i].size > ram_end - r[i].start)) {
			printf("%s at %08lx (+%lx) is outside the DRAM\n", r[i].name, r[i].start,
			       r[i].size);
			return -EINVAL;
		}
		for (int j = i + 1; j < n; j++) {
			if (!r[i].size || !r[j].size || r[i].start + r[i].size <= r[j].start ||
			    r[j].start + r[j].size <= r[i].start)
				continue;
			printf("Overlap: %s at %08lx-%08lx and %s at %08lx-%08lx; move them apart "
			       "(mkbootimg offsets, extlinux addresses)\n", r[i].name, r[i].start,
			       r[i].start + r[i].size - 1, r[j].name, r[j].start,
			       r[j].start + r[j].size - 1);
			return -EINVAL;
		}
	}
	return 0;
}

/* The boot loader's own region, reserved in the boot information */
static int vita_bootloader_region(struct vita_region *r)
{
	const void *info = vita_info();
	const fdt32_t *reg;
	int node, len;

	node = info ? fdt_path_offset(info, "/reserved-memory") : -1;
	node = node < 0 ? node : fdt_first_subnode(info, node);
	reg = node < 0 ? NULL : fdt_getprop(info, node, "reg", &len);
	if (!reg || len != 8) {
		printf("The boot information reserves no boot loader region\n");
		return -EINVAL;
	}
	r->name = "the boot loader";
	r->start = fdt32_to_cpu(reg[0]);
	r->size = fdt32_to_cpu(reg[1]);
	return 0;
}

/* The DTB in the boot image's second area whose root compatible is this model's */
static int vita_pick_dtb(const u8 *list, ulong size, void *dst)
{
	const char *compat = vita_model();
	const u8 *p = list, *end = list + size;

	if (!compat)
		return -EINVAL;
	while (end - p >= sizeof(struct fdt_header)) {
		struct fdt_header h;
		u32 total;

		memcpy(&h, p, sizeof(h));
		total = fdt32_to_cpu(h.totalsize);
		if (fdt32_to_cpu(h.magic) != FDT_MAGIC || total < sizeof(h) || total > end - p ||
		    total + CONFIG_SYS_FDT_PAD > DTB_MAX_SIZE)
			break;
		memcpy(dst, p, total);
		if (!fdt_check_header(dst) && !fdt_node_check_compatible(dst, 0, compat)) {
			const char *model = fdt_getprop(dst, 0, "model", NULL);

			printf("DTB for %s: %s\n", compat, model ? model : "?");
			return 0;
		}
		p += total;
	}
	printf("No DTB for %s in the boot image\n", compat);
	return -ENOENT;
}

/*
 * The Android boot image v0 (device/sony/vita bootimg.mk) at VITA_ANDROID_ADDR, checked
 * as the boot loader's load_android checks it: the header against limit, the image's size
 * and the pieces against each other and the boot loader. *size: the whole image.
 */
static int vita_android_check(const char *what, u64 limit, u32 *size)
{
	struct andr_boot_img_hdr_v0 *hdr = (void *)VITA_ANDROID_ADDR;
	struct vita_region r[6];
	u32 page;

	if (!is_android_boot_image_header(hdr) || hdr->header_version) {
		printf("%s holds no Android boot image (v0)\n", what);
		return -EINVAL;
	}
	page = hdr->page_size;
	if (page < 2048 || (page & (page - 1)) || !android_image_get_bootimg_size(hdr, size) ||
	    *size > limit) {
		printf("%s: page size %u, or the image is larger than its %llu bytes\n", what,
		       page, limit);
		return -EINVAL;
	}
	if (hdr->kernel_addr < LINUX_PHYS) {
		printf("zImage at %08x is below the decompressed kernel at %08x\n",
		       hdr->kernel_addr, LINUX_PHYS);
		return -EINVAL;
	}
	r[0] = (struct vita_region){ "the decompressed kernel", LINUX_PHYS,
				     hdr->kernel_addr - LINUX_PHYS };
	r[1] = (struct vita_region){ "the zImage", hdr->kernel_addr,
				     hdr->kernel_size + ZIMAGE_WORK };
	r[2] = (struct vita_region){ "the ramdisk", hdr->ramdisk_addr, hdr->ramdisk_size };
	r[3] = (struct vita_region){ "the DTB", hdr->second_addr, DTB_MAX_SIZE };
	r[4] = (struct vita_region){ "the boot image", VITA_ANDROID_ADDR, *size };
	if (vita_bootloader_region(&r[5]) || vita_regions_ok(r, ARRAY_SIZE(r)) ||
	    lmb_read_check(hdr->second_addr, DTB_MAX_SIZE) ||
	    (hdr->ramdisk_size && lmb_read_check(hdr->ramdisk_addr, hdr->ramdisk_size)))
		return -EINVAL;
	return 0;
}

static bool vita_booting_android;

/*
 * The checked image at VITA_ANDROID_ADDR: this model's DTB put at the header's second_addr,
 * then bootm, which moves the zImage and the ramdisk to the header's addresses
 */
static int vita_android_start(void)
{
	struct andr_boot_img_hdr_v0 *hdr = (void *)VITA_ANDROID_ADDR;
	ulong second, second_len;

	if (android_image_get_second(hdr, &second, &second_len) ||
	    vita_pick_dtb((const u8 *)second, second_len, (void *)(ulong)hdr->second_addr))
		return -ENOENT;

	env_set("bootargs", NULL);
	vita_booting_android = true;
	run_commandf("bootm %x %x %x", VITA_ANDROID_ADDR, VITA_ANDROID_ADDR, hdr->second_addr);
	vita_booting_android = false;
	return -EIO;
}

static int vita_boot_android_part(const char *part)
{
	struct blk_desc *desc;
	struct disk_partition info;
	u32 size;
	unsigned long hdr_blks, total_blks;

	if (vita_extents_stale())
		return -ESTALE;
	if (blk_get_device_by_str("msif", "1", &desc) < 0 ||
	    part_get_info_by_name(desc, part, &info) < 0) {
		printf("No '%s' partition on msif 1\n", part);
		return -ENOENT;
	}
	hdr_blks = DIV_ROUND_UP(sizeof(struct andr_boot_img_hdr_v0), info.blksz);
	if (hdr_blks > info.size ||
	    blk_dread(desc, info.start, hdr_blks, (void *)VITA_ANDROID_ADDR) != hdr_blks) {
		printf("Reading header of '%s' failed\n", part);
		return -EIO;
	}
	if (vita_android_check(part, (u64)info.size * info.blksz, &size))
		return -EINVAL;
	total_blks = DIV_ROUND_UP(size, info.blksz);
	if (total_blks > hdr_blks &&
	    blk_dread(desc, info.start + hdr_blks, total_blks - hdr_blks,
		      (void *)(VITA_ANDROID_ADDR + hdr_blks * info.blksz)) !=
	    total_blks - hdr_blks) {
		printf("Reading '%s' (%u bytes) failed\n", part, size);
		return -EIO;
	}
	return vita_android_start();
}

/* fastboot's `boot`: the download is where a partition's image would be read */
#if CONFIG_FASTBOOT_BUF_ADDR != VITA_ANDROID_ADDR
#error "CONFIG_FASTBOOT_BUF_ADDR must be VITA_ANDROID_ADDR"
#endif

static bool vita_ram_boot_tried;

static int vita_boot_android_ram(void)
{
	ulong len = env_get_hex("filesize", 0);
	u32 size;

	vita_ram_boot_tried = true;
	if (vita_extents_stale())
		return -ESTALE;
	if (!len) {
		printf("Nothing downloaded: fastboot boot an image\n");
		return -ENOENT;
	}
	if (vita_android_check("fastboot's download", len, &size))
		return -EINVAL;
	return vita_android_start();
}

static int do_vitaandroid(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	if (argc != 2)
		return CMD_RET_USAGE;
	if (!strcmp(argv[1], "ram"))
		return vita_boot_android_ram() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	return vita_boot_android_part(argv[1]) ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(vitaandroid, 2, 0, do_vitaandroid,
	   "boot an Android boot image from a GPT partition or fastboot RAM", "boot|recovery|ram");

/*
 * fastboot on USB until the host's `continue` (true) or Circle (ESC on the UART too) pressed
 * (false): `fastboot usb 0`'s loop, which tells neither apart from the other
 */
static bool vita_fastboot_usb(void)
{
	struct udevice *udc;
	bool left = false;
	int ret;

	fastboot_init(NULL, 0);
	ret = udc_device_get_by_index(0, &udc);
	if (ret) {
		printf("fastboot: no USB device controller (%d)\n", ret);
		return false;
	}
	g_dnl_clear_detach();
	ret = g_dnl_register("usb_dnl_fastboot");
	if (ret) {
		printf("fastboot: the gadget does not register (%d)\n", ret);
		udc_device_put(udc);
		return false;
	}
	/* keys typed before (the menu's Cross repeating) do not count */
	while (tstc())
		getchar();
	printf("fastboot: waiting for the host; Circle leaves\n");
	while (!g_dnl_detach()) {
		if (tstc() && getchar() == 0x1b) {
			printf("fastboot: left with Circle\n");
			left = true;
			break;
		}
		schedule();
		dm_usb_gadget_handle_interrupts(udc);
	}
	udc_device_put(udc);
	g_dnl_unregister();
	g_dnl_clear_detach();
	return !left;
}

/*
 * U-Boot's fastboot on the multi-connector (bus 2) until a `continue`, which has the boot
 * loader start Android; Circle leaves it
 */
static int do_vitafastboot(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	const char *model = vita_model();

	if (!model)
		return CMD_RET_FAILURE;
	if (!strcmp(model, "sony,vte-1000")) {
		printf("The PlayStation TV has no multi-connector USB port\n");
		return CMD_RET_FAILURE;
	}
	if (strcmp(model, "sony,vita-devkit")) {
		printf("U-Boot's fastboot does not drive the %s's USB GPIOs\n", model);
		return CMD_RET_FAILURE;
	}
	vita_ram_boot_tried = false;
	if (!vita_fastboot_usb() || vita_ram_boot_tried)
		return CMD_RET_FAILURE;
	return run_command("vitaandroid boot", 0) ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(vitafastboot, 1, 0, do_vitafastboot,
	   "fastboot on the multi-connector's USB, then the card's boot partition", "");

/* Android's command line: the boot image's, then cmdline.txt, as the boot loader's */
const char *board_fdt_chosen_bootargs(const struct fdt_property *fdt_ba)
{
	static char line[ANDR_BOOT_ARGS_SIZE + ANDR_BOOT_EXTRA_ARGS_SIZE + 512];
	const char *args = env_get("bootargs"), *txt = NULL;
	const void *info;
	int chosen;

	info = vita_info();
	chosen = info ? fdt_path_offset(info, "/chosen") : -1;
	if (chosen >= 0)
		txt = fdt_getprop(info, chosen, "vita,cmdline", NULL);
	if (!txt || !*txt)
		return args;
	snprintf(line, sizeof(line), "%s%s%s", args ? args : "", args ? " " : "", txt);
	return line;
}

/* 64 bytes from DMAC5's generator: a word that is zero or repeats stops the boot */
static int vita_rng_seed(void *fdt, int chosen)
{
	u32 seed[RNG_SEED_WORDS];

	for (int i = 0; i < RNG_SEED_WORDS; i++) {
		int j = 0;

		seed[i] = readl(DMAC5_TRNG);
		while (j < i && seed[j] != seed[i])
			j++;
		if (!seed[i] || j < i) {
			printf("DMAC5's random number generator repeats or reads zero\n");
			return -FDT_ERR_BADVALUE;
		}
	}
	return fdt_setprop(fdt, chosen, "rng-seed", seed, sizeof(seed));
}

/* SceSdif1's node, the game card slot's host (0xE0C00000) */
static int vita_game_card_slot_node(const void *fdt)
{
	int node = -1;

	while ((node = fdt_node_offset_by_compatible(fdt, node, "vita,sdhci")) >= 0) {
		const fdt32_t *reg = fdt_getprop(fdt, node, "reg", NULL);

		if (reg && fdt32_to_cpu(reg[0]) == 0xE0C00000)
			return node;
	}
	return node;
}

/*
 * What the boot loader's patch_chosen adds, from the boot information: its reserved
 * region and entry, the msif/sdif1 disks, the HDMI mirror, the MPCore timers' clock, a random
 * seed. The memory node is arch_fixup_fdt's (gd's DRAM is the boot information's), the
 * initrd and bootargs fdt_chosen's. Without vita_direct the boot loader patches.
 */
int ft_board_setup(void *fdt, struct bd_info *bd)
{
	const void *info = vita_info();
	const fdt32_t *steps;
	const char *card;
	u32 val;
	int src, dst, slot, chosen, err, len;

	if (!info)
		return -FDT_ERR_NOTFOUND;

	src = fdt_path_offset(info, "/reserved-memory");
	dst = fdt_path_offset(fdt, "/reserved-memory");
	if (src < 0 || dst < 0) {
		printf("No /reserved-memory in the %s\n", src < 0 ? "boot information" : "DTB");
		return -FDT_ERR_NOTFOUND;
	}
	err = vita_copy_children(fdt, dst, info, src);
	if (err)
		return err;

	src = fdt_path_offset(info, "/msif");
	dst = fdt_node_offset_by_compatible(fdt, -1, "vita,msif");
	slot = vita_game_card_slot_node(fdt);
	if (src < 0 || dst < 0) {
		printf("No msif node in the %s\n", src < 0 ? "boot information" : "DTB");
		return -FDT_ERR_NOTFOUND;
	}
	card = fdt_getprop(info, src, "vita,card", NULL);
	if (card && !strcmp(card, "sd")) {
		int card_node;

		if (slot < 0) {
			printf("No game card slot (sdif1) node in the DTB\n");
			return -FDT_ERR_NOTFOUND;
		}
		err = fdt_setprop_string(fdt, dst, "status", "disabled");
		if (!err)
			err = fdt_setprop_string(fdt, vita_game_card_slot_node(fdt),
						 "status", "okay");
		if (!err)
			err = fdt_setprop_empty(fdt, vita_game_card_slot_node(fdt),
						"non-removable");
		if (!err)
			err = fdt_setprop_u32(fdt, vita_game_card_slot_node(fdt),
					      "#address-cells", 1);
		if (!err)
			err = fdt_setprop_u32(fdt, vita_game_card_slot_node(fdt),
					      "#size-cells", 0);
		if (err)
			return err;
		card_node = fdt_add_subnode(fdt, vita_game_card_slot_node(fdt), "card@0");
		if (card_node < 0)
			return card_node;
		err = fdt_setprop_string(fdt, card_node, "compatible", "vita,sd-disks");
		if (!err)
			err = fdt_setprop_u32(fdt, card_node, "reg", 0);
		if (err)
			return err;
		dst = card_node;
	} else if (slot >= 0) {
		err = fdt_setprop_string(fdt, slot, "status", "disabled");
		if (err)
			return err;
		dst = fdt_node_offset_by_compatible(fdt, -1, "vita,msif");
	}
	err = vita_copy_children(fdt, dst, info, src);
	if (err)
		return err;
	if (!vita_booting_android) {
		static fdt32_t bcells[2 * 1024];
		int bn = vita_ux0_file_extents("data/linux/batocera.img", bcells, 1024);

		if (bn > 0) {
			int parent = (card && !strcmp(card, "sd"))
				? fdt_subnode_offset(fdt, vita_game_card_slot_node(fdt), "card@0")
				: fdt_node_offset_by_compatible(fdt, -1, "vita,msif");
			int bnode = parent >= 0 ? fdt_add_subnode(fdt, parent, "batocera") : parent;

			if (bnode >= 0) {
				err = fdt_setprop_string(fdt, bnode, "label", "batocera");
				if (!err)
					err = fdt_setprop(fdt, bnode, "vita,extents", bcells,
							  bn * 2 * sizeof(fdt32_t));
				if (err)
					return err;
				printf("Disk batocera: %d extents\n", bn);
			}
		}
	}

	src = fdt_path_offset(info, "/chosen");
	steps = fdt_getprop(info, src, "vita,hdmi-mirror", &len);
	if (steps) {
		dst = fdt_node_offset_by_compatible(fdt, -1, "sony,vita-display");
		err = dst < 0 ? dst : fdt_setprop(fdt, dst, "sony,hdmi-mirror", steps, len);
	} else {
		/* no DSI1 host for the ADV7533's driver, which would defer for ever */
		dst = fdt_node_offset_by_compatible(fdt, -1, "adi,adv7533");
		err = dst < 0 ? 0 : fdt_setprop_string(fdt, dst, "status", "disabled");
	}
	if (err)
		return err;

	dst = fdt_path_offset(fdt, "/periphclk");
	if (dst >= 0 && !vita_info_u32("/chosen", "vita,periphclk", 1, &val)) {
		err = fdt_setprop_u32(fdt, dst, "clock-frequency", val);
		if (err)
			return err;
	}

	err = vita_info_u32("/chosen", "vita,bootloader-entry", 1, &val);
	chosen = fdt_path_offset(fdt, "/chosen");
	if (err || chosen < 0)
		return -FDT_ERR_NOTFOUND;
	err = fdt_setprop_u32(fdt, chosen, "vita,bootloader-entry", val);
	if (!err) {
		const void *fw = fdt_getprop(info, src, "vita,firmware", &len);
		if (fw)
			err = fdt_setprop(fdt, chosen, "vita,firmware", fw, len);
	}
	if (!err) {
		const void *fwn = fdt_getprop(info, src, "vita,firmware-names", &len);
		if (fwn)
			err = fdt_setprop(fdt, chosen, "vita,firmware-names", fwn, len);
	}
	return err ? err : vita_rng_seed(fdt, chosen);
}

/*
 * After fastboot rewrote a card file, a restart goes through the Vita OS (whose loader maps
 * the files again) and nothing boots with the stale extents
 */
static void vita_hand_back(int mode)
{
	u32 ret_addr;

	if (mode == VITA_REBOOT && vita_files_rewritten())
		mode = VITA_RESTART_OS;
	else if (mode != VITA_POWER_OFF && vita_extents_stale())
		return;

	if (vita_info_u32("/chosen", "vita,return", 1, &ret_addr))
		return;
	cleanup_before_linux();
	((void (*)(int, const void *))ret_addr)(mode, NULL);
}

/*
 * A zImage and the pieces it starts with, checked as the boot loader checks its own
 * (load_android, load_uboot_linux) before Linux runs from here
 */
static int vita_linux_check(struct bootm_headers *images)
{
	const u32 *zimage = (const u32 *)images->ep;
	struct vita_region r[5];

	if (images->ep < LINUX_PHYS || zimage[9] != ZIMAGE_MAGIC || zimage[11] < zimage[10]) {
		printf("The kernel at %08lx is no zImage above %08x\n", images->ep, LINUX_PHYS);
		return -EINVAL;
	}
	r[0] = (struct vita_region){ "the decompressed kernel", LINUX_PHYS,
				     images->ep - LINUX_PHYS };
	r[1] = (struct vita_region){ "the zImage", images->ep,
				     zimage[11] - zimage[10] + ZIMAGE_WORK };
	r[2] = (struct vita_region){ "the initrd", images->initrd_start,
				     images->initrd_end - images->initrd_start };
	r[3] = (struct vita_region){ "the DTB", (ulong)images->ft_addr, images->ft_len };
	return vita_bootloader_region(&r[4]) ?: vita_regions_ok(r, ARRAY_SIZE(r));
}

/* U-Boot boots Linux directly */
void board_prep_linux(struct bootm_headers *images)
{
	if (vita_extents_stale() || vita_linux_check(images))
		panic("Linux not started\n");
	printf("Starting Linux at %08lx, DTB at %08lx\n", images->ep,
	       (ulong)images->ft_addr);
}

void reset_cpu(void)
{
	vita_hand_back(VITA_REBOOT);
	hang();
}

int do_poweroff(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	vita_hand_back(VITA_POWER_OFF);
	return CMD_RET_FAILURE;
}
