/* SPDX-License-Identifier: GPL-2.0 */
#pragma once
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
	unsigned int n, i, j, run, used = 0, sum = 0, op = 0;
	unsigned short crc = 0xffff;

	if (size < 7 || size > 273 || *p++)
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
	if (n < 11 || p[0] != 0xd5 || p[1] != 0x51 ||
	    p[2] != (n & 127) || p[3] != n >> 7 || memchr(p, 255, n))
		return false;
	for (i = 4; i < n;) {
		run = 255 - p[i++];
		if (i + run - 1 > n || (run == 255 && i + 254 == n))
			return false;
		for (j = 1; j <= run; j++) {
			unsigned int x, v;

			if (j == run && (run == 255 || i == n))
				break;
			x = j == run ? 255 : p[i++];
			if (!used && x != 200)
				return false;
			if (used++ == 1)
				op = x;
			v = (crc >> 8) ^ x;
			v ^= v >> 4;
			crc = (crc << 8) ^ (v << 12) ^ (v << 5) ^ v;
		}
	}
	if (crc)
		return false;
	if (op == 0x72)
		return used == 22;
	if (op == 0x73)
		return used == 266;
	return used == 6 && (op == 1 || op == 2 || op == 0x10 || op == 0x11 || op == 0x70 ||
			     op == 0x71 || op == 0x74 || op == 0x75);
}
