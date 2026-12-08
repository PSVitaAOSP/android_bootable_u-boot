# SPDX-License-Identifier: GPL-2.0+

obj-y += vita.o
# exfat.[ch] and sparse_store.[ch]: the boot loader's (LineageOS device/sony/vita/bootloader/src),
# kept equal to them; their exfat_* names are U-Boot's fs/exfat's too, so they get a prefix here
obj-$(CONFIG_FASTBOOT_FLASH_BLOCK) += fastboot.o exfat.o sparse_store.o
ccflags-y += $(foreach f,mount lookup file_read file_write file_card_sector file_extents allocate extend \
	commit release set_dirty,-Dexfat_$(f)=vita_exfat_$(f))
