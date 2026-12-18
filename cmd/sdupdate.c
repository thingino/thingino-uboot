// SPDX-License-Identifier: GPL-2.0+
/*
 * sdupdate: flash an image from the SD card's first FAT partition, as
 * Thingino's own U-Boot does (its 2013.07 cmd_sdupdate.c; the card side
 * is documented in thingino-firmware's docs/firmware/camera-recovery.md):
 *
 *   autoupdate-uboot.bin   written over the boot area (CONFIG_SDUPDATE_BOOT_SIZE)
 *   autoupdate-full.bin    written over the whole chip, which is erased first
 *
 * After a full write the unit's ethaddr is put into the image's env.
 * After a write the matching autoupdate-*.done is written to the card, and
 * a file whose .done exists is skipped, so the card can stay in. The board
 * resets after a full update.
 *
 * Unlike the 2013.07 command, an image is checked before anything is
 * erased: it must fit the area it goes to, and on SigmaStar it must carry
 * the IPL's flash-chip record at 0x9000, which every boot container has.
 * A file that fails a check is reported and left alone.
 *
 * CONFIG_SDUPDATE_KEEP bytes at the start of the chip are never erased or
 * written: a board whose IPL and partition table must stay as the unit has
 * them (the vendor's own, which this U-Boot is loaded by) keeps them, and an
 * image's bytes there are skipped. Both areas then start past them.
 */

#include <command.h>
#include <dm.h>
#include <env.h>
#include <mapmem.h>
#include <spi_flash.h>
#include <stdio.h>
#include <vsprintf.h>
#include <linux/string.h>
#include <net.h>

#define AU_UBOOT	"autoupdate-uboot.bin"
#define AU_FULL		"autoupdate-full.bin"

#define SSTAR_SFDCIS_OFF	0x9000
#define SSTAR_SFDCIS_MAGIC	"MSTARSEMIUSFDCIS"

static ulong sdu_addr(void)
{
	return env_get_hex("baseaddr", CONFIG_SYS_LOAD_ADDR);
}

static ulong sdu_flash_size(void)
{
	struct udevice *dev;
	struct spi_flash *flash;
	ulong len = env_get_hex("flash_len", 0);

	if (len)
		return len;
	if (uclass_get_device(UCLASS_SPI_FLASH, 0, &dev))
		return 0;
	flash = dev_get_uclass_priv(dev);
	return flash ? flash->size : 0;
}

/* a legacy uImage header (its magic, big-endian) where the IPL loads U-Boot */
static bool sdu_uimage_at(ulong addr)
{
	const u8 *p = map_sysmem(addr, 4);
	bool ok = p[0] == 0x27 && p[1] == 0x05 && p[2] == 0x19 && p[3] == 0x56;

	unmap_sysmem(p);
	return ok;
}

static int sdu_run(const char *fmt, ...)
{
	char cmd[128];
	va_list args;

	va_start(args, fmt);
	vsnprintf(cmd, sizeof(cmd), fmt, args);
	va_end(args);
	return run_command(cmd, 0);
}

static int sdu_check(ulong addr, ulong size, ulong room)
{
	if (size > room) {
		printf("SDU:   image is 0x%lx bytes, the area 0x%lx; not written\n",
		       size, room);
		return -1;
	}
	if (IS_ENABLED(CONFIG_ARCH_SSTAR)) {
		const char *p = map_sysmem(addr + SSTAR_SFDCIS_OFF, 16);
		int bad = size < SSTAR_SFDCIS_OFF + 16 ||
			  memcmp(p, SSTAR_SFDCIS_MAGIC, 16);

		unmap_sysmem(p);
		if (bad) {
			printf("SDU:   no flash-chip record at 0x%x: not a boot image; not written\n",
			       SSTAR_SFDCIS_OFF);
			return -1;
		}
	}
	return 0;
}

/* 0: nothing to do, 1: written, -1: failed */
/*
 * After a full image: its env is what boots next, but it does not know the
 * unit. Load it from the image in RAM and put the unit's ethaddr back, so a
 * card recovery keeps the address the unit had (a board with no fallback
 * MAC would otherwise come up without one).
 */
static void sdu_keep_ethaddr(ulong addr, ulong size)
{
#ifdef CONFIG_ENV_IS_IN_SPI_FLASH
	const char *e = env_get("ethaddr");
	char mac[ARP_HLEN_ASCII + 1];

	if (!e || size < CONFIG_ENV_OFFSET + CONFIG_ENV_SIZE)
		return;
	strlcpy(mac, e, sizeof(mac));
	if (sdu_run("env import -d -c %lx %x", addr + CONFIG_ENV_OFFSET,
		    CONFIG_ENV_SIZE)) {
		printf("SDU:   the image has no env; the unit's is kept as it was\n");
		return;
	}
	if (sdu_run("setenv -f ethaddr %s", mac) || sdu_run("saveenv"))
		printf("SDU:   cannot keep ethaddr %s\n", mac);
	else
		printf("SDU:   the image's env, with ethaddr %s kept\n", mac);
#endif
}

static int sdu_flash(const char *file, const char *done, ulong room)
{
	const uint keep = CONFIG_SDUPDATE_KEEP;
	ulong addr = sdu_addr(), size;

	if (done && !sdu_run("fatload mmc 0:1 %lx %s 1", addr, done)) {
		printf("SDU:   %s exists, %s skipped\n", done, file);
		return 0;
	}
	if (sdu_run("fatload mmc 0:1 %lx %s 1", addr, file))
		return 0;

	printf("SDU:   loading %s\n", file);
	if (sdu_run("fatload mmc 0:1 %lx %s", addr, file)) {
		printf("SDU:   cannot load %s\n", file);
		return -1;
	}
	size = env_get_hex("filesize", 0);
	if (sdu_check(addr, size, room))
		return -1;
	if (size <= keep) {
		printf("SDU:   image ends inside the kept 0x%x bytes; not written\n",
		       keep);
		return -1;
	}
	if (keep && !sdu_uimage_at(addr + keep)) {
		printf("SDU:   no U-Boot image at 0x%x, where it is loaded from; not written\n",
		       keep);
		return -1;
	}

	printf("SDU:   erasing 0x%lx bytes of flash at 0x%x\n", room - keep, keep);
	if (sdu_run("sf probe 0") ||
	    sdu_run("sf erase %x %lx", keep, room - keep)) {
		printf("SDU:   erase failed\n");
		return -1;
	}
	printf("SDU:   writing 0x%lx bytes at 0x%x\n", size - keep, keep);
	if (sdu_run("sf write %lx %x %lx", addr + keep, keep, size - keep)) {
		printf("SDU:   write failed\n");
		return -1;
	}
	if (done && sdu_run("fatwrite mmc 0:1 %lx %s 1", addr, done))
		printf("SDU:   cannot write %s; the update will run again\n", done);
	printf("SDU:   %s written\n", file);
	if (room > CONFIG_SDUPDATE_BOOT_SIZE)
		sdu_keep_ethaddr(addr, size);
	return 1;
}

static int do_sdupdate(struct cmd_tbl *cmdtp, int flag, int argc,
		       char *const argv[])
{
	ulong chip = sdu_flash_size();
	int ret;

	if (!chip) {
		printf("SDU:   no SPI flash\n");
		return CMD_RET_FAILURE;
	}
	/* one card init, as the 2013.07 command does it */
	if (sdu_run("mmc rescan"))
		return CMD_RET_FAILURE;

	if (argc > 1) {
		if (!strcmp(argv[1], "0"))
			ret = sdu_flash(AU_UBOOT, "autoupdate-uboot.done",
					CONFIG_SDUPDATE_BOOT_SIZE);
		else if (!strcmp(argv[1], "1"))
			ret = sdu_flash(AU_FULL, "autoupdate-full.done", chip);
		else
			ret = sdu_flash(argv[1], NULL, chip);
		return ret < 0 ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}

	ret = sdu_flash(AU_UBOOT, "autoupdate-uboot.done",
			CONFIG_SDUPDATE_BOOT_SIZE);
	if (ret < 0)
		return CMD_RET_FAILURE;
	ret = sdu_flash(AU_FULL, "autoupdate-full.done", chip);
	if (ret > 0) {
		printf("SDU:   full update done, resetting\n");
		run_command("reset", 0);
	}
	return ret < 0 ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(
	sdupdate, 2, 0, do_sdupdate,
	"flash an image from the SD card",
	"         - " AU_UBOOT " to the boot area, then " AU_FULL " to the chip\n"
	"sdupdate 0       - " AU_UBOOT " only\n"
	"sdupdate 1       - " AU_FULL " only\n"
	"sdupdate <file>  - <file> to the chip, with no .done flag"
);
