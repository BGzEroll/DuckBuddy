/* SPDX-License-Identifier: GPL-2.0 */
#pragma once
#include "../../protocol/packet.h"
#ifdef __cplusplus
#include <cstring>
#else
#include <linux/string.h>
#endif
/* The physical DMA exit. No servo write opcode, including in maintenance. */
static inline bool servo_id(unsigned int id)
{
	return (id >= 10 && id <= 24) || (id >= 86 && id <= 100);
}

static inline bool tx_allowed(const unsigned char *p, unsigned int size)
{
	unsigned int n, i, sum = 0;
	unsigned char body[pdb_max_data + 6];
	int payload;

	if (size < 7 || size > pdb_max_wire + 1 || *p++)
		return false;
	n = size - 1;
	if (p[0] == 255 && p[1] == 255) {
		for (i = 2; i < n; i++)
			sum += p[i];
		if ((sum & 255) != 255 || p[3] + 4U != n)
			return false;
		if (servo_id(p[2]))
			return (p[4] == 1 && n == 6) ||
			       (p[4] == 2 && n == 8 && p[6] && p[5] + p[6] <= 71);
		if (p[2] != 254 || p[4] != 0x82 || n < 9 || n > 23 ||
		    !((p[5] == 56 && (p[6] == 4 || p[6] == 15)) || (p[5] == 62 && p[6] == 9)))
			return false;
		for (i = 7; i < n - 1; i++)
			if (!servo_id(p[i]) || memchr(p + 7, p[i], i - 7))
				return false;
		return true;
	}
	payload = pdb_decode(body, p, n, pdb_request);
	return payload >= 0 && pdb_command(body[1], payload);
}
