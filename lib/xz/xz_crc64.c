// SPDX-License-Identifier: 0BSD

/*
 * CRC64 using the polynomial from ECMA-182, as xz-embedded's xz_crc64.c:
 * the check most .xz files carry (xz's default), which the Linux decoder
 * this is taken from does not verify.
 */

#include "xz_private.h"

static uint64_t xz_crc64_table[256];

void xz_crc64_init(void)
{
	const uint64_t poly = 0xC96C5795D7870F42ULL;

	uint32_t i;
	uint32_t j;
	uint64_t r;

	for (i = 0; i < 256; ++i) {
		r = i;
		for (j = 0; j < 8; ++j)
			r = (r >> 1) ^ (poly & ~((r & 1) - 1));

		xz_crc64_table[i] = r;
	}
}

uint64_t xz_crc64(const uint8_t *buf, size_t size, uint64_t crc)
{
	crc = ~crc;

	while (size != 0) {
		crc = xz_crc64_table[*buf++ ^ (crc & 0xFF)] ^ (crc >> 8);
		--size;
	}

	return ~crc;
}
