// SPDX-License-Identifier: GPL-2.0+
/*
 * SigmaStar Infinity6C boards.
 */
#include <command.h>
#include <env.h>
#include <init.h>
#include <net.h>
#include <stdio.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <linux/sizes.h>
#include <bootm.h>

DECLARE_GLOBAL_DATA_PTR;

/* the chip's unique ID: OTP bank 2 (RIU 0x101f00), registers 0x7c to 0x7f */
#define SSTAR_OTP2_UID		0x1f203ff0

/* the EMAC's specific address 1, in its 32-bit view (register N at N * 2) */
#define SSTAR_EMAC_SA1B		(0x1f343c00 + 0x98 * 2)
#define SSTAR_EMAC_SA1T		(0x1f343c00 + 0x9c * 2)

static u64 sstar_chip_uid(void)
{
	u64 uid = 0;
	int i;

	for (i = 0; i < 4; i++)
		uid |= (u64)(readl(SSTAR_OTP2_UID + i * 4) & 0xffff) << (16 * i);
	return uid;
}

/*
 * The BDMA engines (two groups of four channels, 0x80 apart; RIU register N at
 * N * 4): register 1 holds a channel's interrupt flag (bit 2, write 1 to
 * clear) and register 3 its interrupt enable (bit 1).
 */
static const ulong sstar_bdma_bases[] = { 0x1f200400, 0x1f201600 };
#define SSTAR_BDMA_CHANNELS	4
#define SSTAR_BDMA_INT		BIT(2)
#define SSTAR_BDMA_INT_EN	BIT(1)

/*
 * The boot chain's BDMA transfers (IPL_CUST reads U-Boot from the NOR by BDMA)
 * leave a channel's interrupt flag set. The vendor U-Boot reads the NOR by
 * BDMA too and leaves the engines clean; this one does not use them, and the
 * vendor kernel's BDMA interrupt handler takes the first channel whose flag
 * is set as the one that finished, whether or not the kernel started it: a
 * stale flag is a NULL dereference in HalBdma_ISR as soon as the media stack
 * runs its first transfer. Hand Linux the engines idle.
 */
void board_quiesce_devices(void)
{
	int g, c, stale = 0;

	for (g = 0; g < ARRAY_SIZE(sstar_bdma_bases); g++) {
		for (c = 0; c < SSTAR_BDMA_CHANNELS; c++) {
			ulong ch = sstar_bdma_bases[g] + c * 0x80;

			if (readw(ch + 1 * 4) & SSTAR_BDMA_INT) {
				writew(SSTAR_BDMA_INT, ch + 1 * 4);
				stale++;
			}
			clrbits_le16(ch + 3 * 4, SSTAR_BDMA_INT_EN);
		}
	}
	if (stale)
		printf("BDMA:  cleared %d stale interrupt flag%s\n", stale,
		       stale == 1 ? "" : "s");
}

/*
 * The EMAC and its internal PHY ("Albany"), as the vendor U-Boot leaves them
 * (its MHal_EMAC_ClkGen() with CONFIG_ETHERNET_ALBANY). Nothing is clocked
 * at reset: the MAC core (0x1f343c00, its RIU bank 0x1510 seen 32 bits wide)
 * stalls the bus on the first access, which is where this U-Boot hung on
 * an N803 before this ran. Linux's driver relies on all of it too: the
 * clocks, the EMAC1 bank's RX descriptor mode and RX shift, and the PHY's
 * analog power-up. Each entry is an 8-bit RIU register: bank, register,
 * the bits kept, the bits set. On an N803 under the OEM U-Boot every one
 * of the clock and PHY entries reads back as this table leaves it.
 */
#define SSTAR_RIU8(bank, reg)	(0x1f000000 + (bank) * 0x200 + ((reg) << 1) - ((reg) & 1))
#define SSTAR_CLKGEN		0x1038
#define SSTAR_SCGPCTRL		0x1133
#define SSTAR_EMAC1		0x1511
#define SSTAR_ALBANY0		0x1518
#define SSTAR_ALBANY1		0x1519
#define SSTAR_ALBANY2		0x151a

static const struct { u16 bank; u8 reg, keep, set; } sstar_emac_init[] = {
	{ SSTAR_EMAC1, 0x3a, 0x00, 0x00 },
	{ SSTAR_EMAC1, 0x3b, 0x00, 0x01 },
	/*
	 * The rest of the EMAC1 ("JULIAN") bank as the vendor's 5.10 driver
	 * sets it (MHal_EMAC_HW_init(), MHal_EMAC_Write_JULIAN_0100()), for
	 * an at91-style driver: interface MII, RX shift, MIU out of reset
	 * (0x00-0x01); MIU priority, interrupt masks clear (0x02-0x03);
	 * receive through the descriptor ring, no checksum offload, no
	 * delayed RX interrupt (0x04-0x05: without bit 0 the MAC fills one
	 * contiguous buffer and RX stops after a few frames); TX threshold,
	 * TX hang, RX FIFO, MIU out-of-range and burst-16 fixes (0x36-0x37);
	 * TX underrun fix (0x39, from MHal_EMAC_Power_On_Clk()). The vendor's
	 * TX queue (0x49 bit 7) stays off: this driver sends a frame at a time.
	 * 0x38 bit 1 and 0xd2 bit 0 are in no vendor source seen; the values
	 * tested on silicon have them, so they stay.
	 */
	{ SSTAR_EMAC1, 0x00, 0xc0, 0x15 },
	{ SSTAR_EMAC1, 0x01, 0x00, 0xf0 },
	{ SSTAR_EMAC1, 0x02, 0x00, 0x08 },
	{ SSTAR_EMAC1, 0x03, 0x00, 0x00 },
	{ SSTAR_EMAC1, 0x04, 0x00, 0x01 },
	{ SSTAR_EMAC1, 0x05, 0x00, 0x00 },
	{ SSTAR_EMAC1, 0x36, 0x0b, 0x44 },
	{ SSTAR_EMAC1, 0x37, 0xc0, 0x32 },
	{ SSTAR_EMAC1, 0x38, 0xff, 0x03 },
	{ SSTAR_EMAC1, 0x39, 0xff, 0x01 },
	{ SSTAR_EMAC1, 0xd2, 0xff, 0x01 },
	{ SSTAR_CLKGEN, 0x84, 0x00, 0x00 },
	{ SSTAR_SCGPCTRL, 0x54, 0x00, 0x00 },
	{ SSTAR_SCGPCTRL, 0x56, 0x00, 0x00 },
	{ SSTAR_ALBANY1, 0xb4, 0x00, 0x02 },
	{ SSTAR_ALBANY1, 0x4f, 0x00, 0x02 },
	{ SSTAR_ALBANY1, 0x51, 0x00, 0x01 },
	{ SSTAR_ALBANY1, 0x77, 0x00, 0x18 },
	{ SSTAR_ALBANY0, 0x72, 0x00, 0xa0 },
	{ SSTAR_ALBANY1, 0xfc, 0x00, 0x00 },
	{ SSTAR_ALBANY1, 0xfd, 0x00, 0x00 },
	{ SSTAR_ALBANY2, 0xa1, 0x00, 0x80 },
	{ SSTAR_ALBANY1, 0xcc, 0x00, 0x40 },
	{ SSTAR_ALBANY1, 0xbb, 0x00, 0x04 },
	{ SSTAR_ALBANY2, 0x3a, 0x00, 0x00 },
	{ SSTAR_ALBANY2, 0xf1, 0x00, 0x00 },
	{ SSTAR_ALBANY2, 0x8a, 0x00, 0x01 },
	{ SSTAR_ALBANY1, 0x3b, 0x00, 0x01 },
	{ SSTAR_ALBANY1, 0xc4, 0x00, 0x44 },
	{ SSTAR_ALBANY2, 0x80, 0x0f, 0x30 },
	{ SSTAR_ALBANY2, 0xc5, 0x00, 0x00 },
	{ SSTAR_ALBANY2, 0x30, 0x00, 0x43 },
	{ SSTAR_ALBANY2, 0x39, 0x00, 0x41 },
	{ SSTAR_ALBANY2, 0xf2, 0x00, 0xf5 },
	{ SSTAR_ALBANY2, 0xf3, 0x00, 0x0d },
	{ SSTAR_ALBANY0, 0x79, 0x00, 0xd0 },
	{ SSTAR_ALBANY0, 0x77, 0x00, 0x5a },
	{ SSTAR_ALBANY0, 0x2d, 0x00, 0x7c },
	{ SSTAR_ALBANY2, 0xe8, 0x00, 0x06 },
	{ SSTAR_ALBANY0, 0x2b, 0x00, 0x00 },
	{ SSTAR_ALBANY2, 0xe8, 0x00, 0x00 },
	{ SSTAR_ALBANY0, 0x2b, 0x00, 0x00 },
	{ SSTAR_ALBANY2, 0xe8, 0x00, 0x06 },
	{ SSTAR_ALBANY0, 0xaa, 0x00, 0x1c },
	{ SSTAR_ALBANY0, 0xac, 0x00, 0x1c },
	{ SSTAR_ALBANY0, 0xad, 0x00, 0x1c },
	{ SSTAR_ALBANY0, 0xae, 0x00, 0x1c },
	{ SSTAR_ALBANY0, 0xaf, 0x00, 0x1c },
	{ SSTAR_ALBANY2, 0xe8, 0x00, 0x00 },
	{ SSTAR_ALBANY0, 0xaa, 0x00, 0x1c },
	{ SSTAR_ALBANY0, 0xab, 0x00, 0x28 },
	{ SSTAR_ALBANY1, 0xf5, 0x00, 0x02 },
	{ SSTAR_ALBANY1, 0x0f, 0x00, 0xc9 },
	{ SSTAR_ALBANY1, 0x89, 0x00, 0x50 },
	{ SSTAR_ALBANY1, 0x8b, 0x00, 0x80 },
	{ SSTAR_ALBANY1, 0x8e, 0x00, 0x0e },
	{ SSTAR_ALBANY1, 0x90, 0x00, 0x04 },
	{ SSTAR_ALBANY1, 0xc7, 0x00, 0x80 },
};

static void sstar_emac_power_on(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(sstar_emac_init); i++) {
		ulong a = SSTAR_RIU8(sstar_emac_init[i].bank, sstar_emac_init[i].reg);

		writeb((readb(a) & sstar_emac_init[i].keep) | sstar_emac_init[i].set, a);
	}
}

int board_init(void)
{
	/*
	 * The kernel's ATAGS go at the start of DRAM, as the vendor U-Boot puts
	 * them. Left at 0, bootm writes them to the boot ROM's address and hands
	 * the kernel 0 for them.
	 */
	gd->bd->bi_boot_params = CFG_SYS_SDRAM_BASE + 0x100;
	sstar_emac_power_on();
	return 0;
}

/*
 * The unit's identity. An environment that has an ethaddr keeps it: the
 * vendor U-Boot's, which also programs the EMAC from it, carries over. Without
 * one, derive a locally administered address from the chip's unique ID, so
 * the same chip always gets the same one. serial# is the ID itself.
 */
int misc_init_r(void)
{
	u64 uid = sstar_chip_uid();
	bool have_uid = uid && uid != ~0ULL;
	char serial[17];
	char num[12];
	u8 mac[6];
	u64 h;

	if (have_uid && !env_get("serial#")) {
		snprintf(serial, sizeof(serial), "%016llx", uid);
		env_set("serial#", serial);
	}
	/*
	 * The vendor kernel's memory, as the vendor U-Boot sets it: LX_MEM is
	 * the DRAM, the MMA carve-out the board's or the vendor's table.
	 */
	if (!env_get("memlx")) {
		snprintf(num, sizeof(num), "0x%lx", (ulong)gd->ram_size);
		env_set("memlx", num);
	}
	if (!env_get("memsz")) {
		ulong mma = CONFIG_SSTAR_MMA_SIZE;

		if (!mma)
			mma = gd->ram_size >= SZ_256M ? 0x0a000000 :
			      gd->ram_size >= SZ_128M ? 0x04600000 : 0x02000000;
		snprintf(num, sizeof(num), "0x%lx", mma);
		env_set("memsz", num);
	}
	if (!env_get("ethaddr")) {
		if (IS_ENABLED(CONFIG_NET) && have_uid) {
			/* fold the 64-bit ID into the 40 bits after the first octet */
			h = uid ^ (uid >> 40);
			mac[0] = 0x02;		/* locally administered, unicast */
			mac[1] = h >> 32;
			mac[2] = h >> 24;
			mac[3] = h >> 16;
			mac[4] = h >> 8;
			mac[5] = h;
			eth_env_set_enetaddr("ethaddr", mac);
		} else if (CONFIG_SSTAR_DEFAULT_ETHADDR[0]) {
			env_set("ethaddr", CONFIG_SSTAR_DEFAULT_ETHADDR);
		}
	}
	/*
	 * Leave the address in the EMAC for Linux, as the vendor U-Boot does.
	 * With networking the EMAC driver writes it too, when it probes.
	 */
	if (eth_env_get_enetaddr("ethaddr", mac)) {
		printf("EMAC:  %pM -> SA1 ... ", mac);
		writel(mac[0] | mac[1] << 8 | mac[2] << 16 | mac[3] << 24,
		       SSTAR_EMAC_SA1B);
		writel(mac[4] | mac[5] << 8, SSTAR_EMAC_SA1T);
		printf("ok\n");
	}
	return 0;
}

#ifdef CONFIG_BOARD_LATE_INIT
/*
 * SD-card recovery, as Thingino's own U-Boot runs it at power-on: an
 * autoupdate-*.bin on the card is flashed unless disable_sd is set. A slot
 * whose card detect reads empty costs nothing here.
 */
int board_late_init(void)
{
	if (IS_ENABLED(CONFIG_CMD_SDUPDATE) && env_get_yesno("disable_sd") != 1)
		run_command("sdupdate", 0);
	return 0;
}
#endif
