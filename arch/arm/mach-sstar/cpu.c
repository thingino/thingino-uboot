// SPDX-License-Identifier: GPL-2.0+
/*
 * SigmaStar Infinity6C: memory from the device tree, the chip reset. DDR is
 * up before U-Boot runs: the vendor IPL brings it up and IPL_CUST loads
 * U-Boot into it.
 */
#include <cpu_func.h>
#include <fdtdec.h>
#include <init.h>
#include <stdio.h>
#include <asm/io.h>

/* PM_SLEEP (RIU 0x1f001c00) register 0x2e: the key 0x79 resets the chip */
#define SSTAR_PM_SLEEP_RESET	0x1f001cb8
#define SSTAR_RESET_KEY		0x79

int dram_init(void)
{
	return fdtdec_setup_mem_size_base();
}

int dram_init_banksize(void)
{
	return fdtdec_setup_memory_banksize();
}

void enable_caches(void)
{
	icache_enable();
	dcache_enable();
}

void reset_cpu(void)
{
	writel(SSTAR_RESET_KEY, SSTAR_PM_SLEEP_RESET);
	while (1)
		;
}

#if IS_ENABLED(CONFIG_DISPLAY_CPUINFO)
int print_cpuinfo(void)
{
	printf("CPU:   SigmaStar Infinity6C\n");
	return 0;
}
#endif
