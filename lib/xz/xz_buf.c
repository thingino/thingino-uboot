// SPDX-License-Identifier: GPL-2.0+
/*
 * One-call .xz decompression for U-Boot's image loaders.
 */

#include <errno.h>
#include <log.h>
#include <linux/xz.h>

int xz_decompress_buf(void *out, size_t *out_len, const void *in,
		      size_t in_len)
{
	struct xz_buf b = {
		.in = in,
		.in_size = in_len,
		.out = out,
		.out_size = *out_len,
	};
	struct xz_dec *s;
	enum xz_ret ret;

	xz_crc32_init();
	xz_crc64_init();
	/* single-call mode: the whole output buffer is the dictionary */
	s = xz_dec_init(XZ_SINGLE, 0);
	if (!s)
		return -ENOMEM;
	ret = xz_dec_run(s, &b);
	xz_dec_end(s);
	*out_len = b.out_pos;
	if (ret != XZ_STREAM_END) {
		log_err("XZ: decompression failed (%d)\n", ret);
		return -EINVAL;
	}
	return 0;
}
