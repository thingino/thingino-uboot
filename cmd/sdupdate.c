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
 * the IPL's flash-chip record at 0x9000, which every boot container has,
 * and a whole U-Boot uImage where the IPL's partition table says U-Boot
 * is. Where the IPL and IPL_CUST are written too, they must be whole and
 * must know the unit's flash chip. A full image must also hold a whole Linux
 * uImage, and a squashfs that ends inside the file.
 * A file that fails a check is reported and not written.
 *
 * With both files on the card the full image goes first, and alone: it has a
 * U-Boot of its own. If it is refused, autoupdate-uboot.bin is written. Either
 * may bring a U-Boot that does not check, so the other file is marked done
 * before the erase; if the card does not keep the mark, nothing is written.
 *
 * CONFIG_SDUPDATE_KEEP bytes at the start of the chip are never erased or
 * written: a board whose IPL and partition table must stay as the unit has
 * them (the vendor's own, which this U-Boot is loaded by) keeps them, and an
 * image's bytes there are skipped. Both areas then start past them, and the
 * partition table that counts is the chip's.
 */

#include <command.h>
#include <dm.h>
#include <env.h>
#include <image.h>
#include <mapmem.h>
#include <spi_flash.h>
#include <stdio.h>
#include <vsprintf.h>
#include <asm/unaligned.h>
#include <linux/bitops.h>
#include <linux/kernel.h>
#include <linux/mtd/spi-nor.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <net.h>
#include <u-boot/crc.h>

#define AU_UBOOT	"autoupdate-uboot.bin"
#define AU_FULL		"autoupdate-full.bin"

#define SSTAR_SFDCIS_OFF	0x9000
#define SSTAR_SFDCIS_MAGIC	"MSTARSEMIUSFDCIS"
#define SSTAR_SFDCIS_ID		0x10	/* the ID's length, then the ID */
#define SSTAR_SFDCIS_CHIP	0x2c	/* the chip's size */
#define SSTAR_SFDCIS_READ	0x100	/* its read command */
#define SSTAR_SFDCIS_PROG	0x110	/* its program command */
#define SSTAR_SFDCIS_CRC	0x12c	/* CRC-32 of what is before it, or 0 */
#define SSTAR_SFDCIS_LIST	0xb000	/* the records of the chips it knows */
#define SSTAR_SFDCIS_END	0x10000UL
#define SSTAR_SFDCIS_SIZE	0x140

/*
 * The partition table the IPL and IPL_CUST load by: the magic, the byte sum
 * of what follows it, the size of the entries, then the entries, each a
 * 16-byte name, a word of flags, the offset, the size and one more word.
 */
#define SSTAR_PT_OFF		0xa000
#define SSTAR_PT_MAGIC		"SSTARSEMICIS0001"
#define SSTAR_PT_ENTRIES	0x18
#define SSTAR_PT_ENTRY		0x20

/*
 * The IPL and IPL_CUST start with a branch over their header and a name, then
 * the length and a CRC-16 of what follows the 16 bytes. The IPL checks the
 * IPL_CUST by it, and nothing checks the branch, so compare that as well.
 */
#define SSTAR_IPL_MAGIC		"\x0a\x00\x00\xeaIPL_"
#define SSTAR_IPL_CUST_MAGIC	"\x06\x00\x00\xeaIPLN"
#define SSTAR_IPL_HDR		16

#define SQUASHFS_MAGIC		0x73717368
#define SQUASHFS_BYTES_USED	0x28
#define SQUASHFS_SUPER_SIZE	0x60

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

/* what is wrong with the legacy uImage at off, which must end by end */
static const char *sdu_uimage_fault(ulong addr, ulong off, ulong end)
{
	const struct legacy_img_hdr *hdr = map_sysmem(addr + off, sizeof(*hdr));
	const char *fault = NULL;

	if (end < sizeof(*hdr) || off > end - sizeof(*hdr) ||
	    !image_check_magic(hdr))
		fault = "missing";
	else if (!image_check_hcrc(hdr))
		fault = "damaged (header CRC)";
	else if (image_get_data_size(hdr) > end - off - sizeof(*hdr))
		fault = "cut short or too big";
	else if (!image_check_dcrc(hdr))
		fault = "damaged (data CRC)";
	unmap_sysmem(hdr);
	return fault;
}

static int sdu_refuse(const char *what, const char *fault)
{
	if (!fault)
		return 0;
	printf("SDU:   the image's %s is %s; not written\n", what, fault);
	return -1;
}

/* what is wrong with the IPL or IPL_CUST at off, which must end by end */
static const char *sdu_ipl_fault(ulong addr, ulong off, ulong end,
				 const char *magic)
{
	const u8 *p = map_sysmem(addr + off, SSTAR_IPL_HDR);
	const char *fault = NULL;
	u32 len;

	if (end < SSTAR_IPL_HDR || off > end - SSTAR_IPL_HDR ||
	    memcmp(p, magic, 8)) {
		fault = "missing";
	} else {
		len = get_unaligned_le32(p + 8);
		if (len <= SSTAR_IPL_HDR || len > end - off)
			fault = "cut short or too big";
		else if (crc16(0xffff, p + SSTAR_IPL_HDR, len - SSTAR_IPL_HDR) !=
			 get_unaligned_le16(p + 12))
			fault = "damaged (CRC)";
	}
	unmap_sysmem(p);
	return fault;
}

/*
 * A flash-chip record: -1 there is none, 0 of another chip or damaged, 1 good.
 * One in the list may have no CRC. It can cross a sector, and with its second
 * half lost the CRC is 0 as well, so look at what the loaders take from it.
 */
static int sdu_chip_record(ulong addr, const u8 *id, bool list)
{
	const u8 *p = map_sysmem(addr, SSTAR_SFDCIS_SIZE);
	u32 crc = get_unaligned_le32(p + SSTAR_SFDCIS_CRC);
	int ret = -1;

	if (!memcmp(p, SSTAR_SFDCIS_MAGIC, 16)) {
		ret = !memcmp(p + SSTAR_SFDCIS_ID, id, 4);
		if (list && !crc)
			ret = ret && p[SSTAR_SFDCIS_READ] &&
			      p[SSTAR_SFDCIS_PROG] &&
			      get_unaligned_le32(p + SSTAR_SFDCIS_CHIP) ==
			      BIT(id[3] & 31);
		else
			ret = ret && crc == crc32(0, p, SSTAR_SFDCIS_CRC);
	}
	unmap_sysmem(p);
	return ret;
}

/*
 * The IPL takes the first record and table it finds from its own end on, and
 * the list from right behind the first record if there is one. A cluster that
 * is in the file twice can put them where they do not belong.
 */
static bool sdu_stray_record(ulong addr)
{
	const u8 *p = map_sysmem(addr, SSTAR_PT_OFF);
	ulong off = ALIGN(get_unaligned_le32(p + 8), SZ_4K);
	bool ret = !memcmp(p + SSTAR_SFDCIS_OFF + SSTAR_SFDCIS_SIZE,
			   SSTAR_SFDCIS_MAGIC, 16);

	for (; off < SSTAR_SFDCIS_OFF; off += SZ_4K)
		ret |= !memcmp(p + off, SSTAR_SFDCIS_MAGIC, 16) ||
		       !memcmp(p + off, SSTAR_PT_MAGIC, 16);
	unmap_sysmem(p);
	return ret;
}

/*
 * The IPL loads nothing from a flash chip it has no record of, and halts ("No
 * flash in board!"). It takes the record at 0x9000 if its CRC is right and it
 * is the chip's, else it looks through the list, where most have no CRC.
 */
static const char *sdu_chip_fault(ulong addr, ulong size)
{
	struct spi_flash *flash;
	struct udevice *dev;
	u8 id[4] = { 3 };
	ulong off;
	int ret;

	if (uclass_get_device(UCLASS_SPI_FLASH, 0, &dev))
		return "not checked, no SPI flash";
	flash = dev_get_uclass_priv(dev);
	if (flash->read_reg(flash, SPINOR_OP_RDID, id + 1, 3))
		return "not checked, no chip ID";

	if (sdu_stray_record(addr))
		return "not where it belongs";
	ret = sdu_chip_record(addr + SSTAR_SFDCIS_OFF, id, false);
	for (off = SSTAR_SFDCIS_LIST;
	     ret != 1 && off + SSTAR_SFDCIS_SIZE <= min(size, SSTAR_SFDCIS_END);
	     off += SSTAR_SFDCIS_SIZE) {
		ret = sdu_chip_record(addr + off, id, true);
		if (ret < 0)
			break;
	}
	return ret == 1 ? NULL : "damaged or without this unit's chip";
}

/*
 * Where the IPL's partition table has a part. Returns the end of its area, 0
 * if the table is not whole or does not have it.
 */
static ulong sdu_part(ulong addr, ulong size, const char *name, ulong *off)
{
	const u8 *pt = map_sysmem(addr + SSTAR_PT_OFF, SZ_4K);
	u32 len = get_unaligned_le32(pt + 0x14), sum = 0, i;
	ulong end = 0;

	if (size >= SSTAR_PT_OFF + SZ_4K && !memcmp(pt, SSTAR_PT_MAGIC, 16) &&
	    len <= SZ_4K - SSTAR_PT_ENTRIES) {
		for (i = 0x14; i < SSTAR_PT_ENTRIES + len; i++)
			sum += pt[i];
		if (sum != get_unaligned_le32(pt + 0x10))
			len = 0;
		for (i = 0; i + SSTAR_PT_ENTRY <= len; i += SSTAR_PT_ENTRY) {
			const u8 *e = pt + SSTAR_PT_ENTRIES + i;

			if (strncmp(e, name, 16))
				continue;
			*off = get_unaligned_le32(e + 0x14);
			end = *off + get_unaligned_le32(e + 0x18);
			if (end <= *off)
				end = 0;
			break;
		}
	}
	unmap_sysmem(pt);
	if (!end)
		printf("SDU:   no %s in the %s's partition table at 0x%x; not written\n",
		       name, CONFIG_SDUPDATE_KEEP ? "chip" : "image",
		       SSTAR_PT_OFF);
	return end;
}

/*
 * What the unit boots from must be whole: U-Boot, and the IPL, the flash-chip
 * records and the IPL_CUST before it where they are written too. A table may
 * give the IPL no size; the first record follows it. Returns the end of
 * U-Boot's area, 0 if the image is refused.
 */
static ulong sdu_check_boot(ulong addr, ulong size)
{
	ulong off, end;

	if (!CONFIG_SDUPDATE_KEEP) {
		if (sdu_refuse("IPL", sdu_ipl_fault(addr, 0, SSTAR_SFDCIS_OFF,
						    SSTAR_IPL_MAGIC)) ||
		    sdu_refuse("flash-chip list", sdu_chip_fault(addr, size)))
			return 0;
		end = sdu_part(addr, size, "IPL_CUST", &off);
		if (!end ||
		    sdu_refuse("IPL_CUST",
			       sdu_ipl_fault(addr, off, min(end, size),
					     SSTAR_IPL_CUST_MAGIC)))
			return 0;
	}
	end = sdu_part(addr, size, "UBOOT", &off);
	if (!end ||
	    sdu_refuse("U-Boot", sdu_uimage_fault(addr, off, min(end, size))))
		return 0;
	return end;
}

/* a whole uImage that is not Linux: the TP-Link C120 has a second U-Boot */
static bool sdu_not_linux(ulong addr, ulong off)
{
	const struct legacy_img_hdr *hdr = map_sysmem(addr + off, sizeof(*hdr));
	bool ret = !image_check_os(hdr, IH_OS_LINUX);

	unmap_sysmem(hdr);
	return ret;
}

/*
 * What follows U-Boot in a full image. The layout is the image's own, so look
 * at each 64 KiB block. One kernel must be whole: a read of a chip whose
 * layout was changed can hold the remains of an older one. A squashfs has no
 * checksum, but it must end inside the file. A read of the whole chip may
 * hold a vendor's own formats instead; a smaller file must have both.
 */
static int sdu_check_full(ulong addr, ulong off, ulong size, ulong room)
{
	const char *kernel = size < room ? "missing" : NULL;
	const char *rootfs = kernel;
	bool whole = false;

	for (off = ALIGN(off, SZ_64K); off < size; off += SZ_64K) {
		const u8 *p = map_sysmem(addr + off, SQUASHFS_SUPER_SIZE);
		bool uimage = image_check_magic((const void *)p);
		bool squashfs = get_unaligned_le32(p) == SQUASHFS_MAGIC;
		u64 used = get_unaligned_le64(p + SQUASHFS_BYTES_USED);

		unmap_sysmem(p);
		if (uimage && !whole) {
			const char *fault = sdu_uimage_fault(addr, off, size);

			if (!fault && sdu_not_linux(addr, off))
				continue;
			kernel = fault;
			whole = !fault;
		} else if (squashfs) {
			rootfs = NULL;
			if (size - off < SQUASHFS_SUPER_SIZE ||
			    used > size - off) {
				rootfs = "cut short";
				break;
			}
		}
	}
	if (sdu_refuse("kernel", kernel) || sdu_refuse("rootfs", rootfs))
		return -1;
	if (!whole)
		printf("SDU:   no kernel known here in this read of a whole chip; it is not checked\n");
	return 0;
}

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
		printf("SDU:   the image has no env; ethaddr is not kept\n");
		return;
	}
	if (sdu_run("setenv -f ethaddr %s", mac) || sdu_run("saveenv"))
		printf("SDU:   cannot keep ethaddr %s\n", mac);
	else
		printf("SDU:   the image's env, with ethaddr %s kept\n", mac);
#endif
}

/*
 * other: the .done of the card's other file, to write before the erase, or NULL
 * 0: nothing to do, 1: written, -1: refused, the flash is as it was, -2: failed,
 * or the other file could not be marked
 */
static int sdu_flash(const char *file, const char *done, ulong room,
		     const char *other)
{
	const uint keep = CONFIG_SDUPDATE_KEEP;
	ulong addr = sdu_addr(), size, end;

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
	/* the kept bytes over the image's: now the RAM holds what the chip will */
	if (sdu_run("sf probe 0") ||
	    (keep && sdu_run("sf read %lx 0 %x", addr, keep))) {
		printf("SDU:   cannot read the flash; not written\n");
		return -1;
	}
	if (IS_ENABLED(CONFIG_ARCH_SSTAR)) {
		end = sdu_check_boot(addr, size);
		if (!end || (room > CONFIG_SDUPDATE_BOOT_SIZE &&
			     sdu_check_full(addr, end, size, room)))
			return -1;
	} else if (keep && sdu_refuse("U-Boot",
				      sdu_uimage_fault(addr, keep, size))) {
		return -1;
	}

	/*
	 * read back, behind the image: a worn card may report a write that it
	 * does not keep
	 */
	if (other && (sdu_run("fatwrite mmc 0:1 %lx %s 1", addr, other) ||
		      sdu_run("fatload mmc 0:1 %lx %s 1", addr + size, other))) {
		printf("SDU:   cannot write %s; %s not written, leave one file on the card\n",
		       other, file);
		return -2;
	}

	printf("SDU:   erasing 0x%lx bytes of flash at 0x%x\n", room - keep, keep);
	if (sdu_run("sf erase %x %lx", keep, room - keep)) {
		printf("SDU:   erase failed\n");
		return -2;
	}
	printf("SDU:   writing 0x%lx bytes at 0x%x\n", size - keep, keep);
	if (sdu_run("sf write %lx %x %lx", addr + keep, keep, size - keep)) {
		printf("SDU:   write failed\n");
		return -2;
	}
	if (done && sdu_run("fatwrite mmc 0:1 %lx %s 1", addr, done))
		printf("SDU:   cannot write %s; the update will run again\n", done);
	printf("SDU:   %s written\n", file);
	if (room > CONFIG_SDUPDATE_BOOT_SIZE)
		sdu_keep_ethaddr(addr, size);
	return 1;
}

static bool sdu_pending(const char *file, const char *done)
{
	return sdu_run("fatload mmc 0:1 %lx %s 1", sdu_addr(), done) &&
	       !sdu_run("fatload mmc 0:1 %lx %s 1", sdu_addr(), file);
}

static int do_sdupdate(struct cmd_tbl *cmdtp, int flag, int argc,
		       char *const argv[])
{
	ulong chip = sdu_flash_size();
	bool boot, full;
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
					CONFIG_SDUPDATE_BOOT_SIZE, NULL);
		else if (!strcmp(argv[1], "1"))
			ret = sdu_flash(AU_FULL, "autoupdate-full.done", chip,
					NULL);
		else
			ret = sdu_flash(argv[1], NULL, chip, NULL);
		return ret < 0 ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}

	boot = sdu_pending(AU_UBOOT, "autoupdate-uboot.done");
	full = sdu_pending(AU_FULL, "autoupdate-full.done");

	ret = sdu_flash(AU_FULL, "autoupdate-full.done", chip,
			boot ? "autoupdate-uboot.done" : NULL);
	if (ret > 0) {
		printf("SDU:   full update done, resetting\n");
		run_command("reset", 0);
		return CMD_RET_SUCCESS;
	}
	if (ret < -1)
		return CMD_RET_FAILURE;
	if (sdu_flash(AU_UBOOT, "autoupdate-uboot.done",
		      CONFIG_SDUPDATE_BOOT_SIZE,
		      full ? "autoupdate-full.done" : NULL) < 0)
		ret = -1;
	return ret < 0 ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(
	sdupdate, 2, 0, do_sdupdate,
	"flash an image from the SD card",
	"         - " AU_FULL " to the chip, else " AU_UBOOT " to the boot area\n"
	"sdupdate 0       - " AU_UBOOT " only\n"
	"sdupdate 1       - " AU_FULL " only\n"
	"sdupdate <file>  - <file> to the chip, with no .done flag"
);
