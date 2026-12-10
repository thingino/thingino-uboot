// SPDX-License-Identifier: GPL-2.0+
/*
 * SigmaStar Infinity6C boards.
 */
#include <env.h>
#include <init.h>
#include <net.h>
#include <stdio.h>
#include <asm/io.h>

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

int board_init(void)
{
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
	u8 mac[6];
	u64 h;

	if (have_uid && !env_get("serial#")) {
		snprintf(serial, sizeof(serial), "%016llx", uid);
		env_set("serial#", serial);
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
