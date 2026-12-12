/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * SigmaStar Infinity6C
 */
#ifndef __SSTAR_INFINITY6C_H
#define __SSTAR_INFINITY6C_H

#define CFG_SYS_SDRAM_BASE	0x20000000

/*
 * The vendor IPL leaves CNTFRQ unset (zero), so the generic timer's rate
 * comes from here rather than from CNTFRQ: reading it there makes the
 * first udelay() divide by zero.
 */
#define CFG_SYS_HZ_CLOCK	CONFIG_COUNTER_FREQUENCY

#endif
