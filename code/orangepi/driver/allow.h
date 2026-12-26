/* SPDX-License-Identifier: GPL-2.0 */
#pragma once
#include "../../protocol/packet.h"

/* HD-1910 2S: 1300 mA / 0.65 mA per count. */
enum { hd1910_max_current_counts = 2000 };

static inline bool servo_id(unsigned int id)
{
	return id >= 10 && id <= 24;
}

#ifdef PDB_JIG
/* Temporary jig build. No torque, goals, gain or direct offset writes. */
static inline bool servo_ram(unsigned int addr, unsigned int width, const unsigned char *p)
{
	return addr == 55 && width == 1 && p[0] <= 1;
}
#else
/* HD-1910 RAM only. Never send a position without current and speed. */
static inline bool servo_ram(unsigned int addr, unsigned int width, const unsigned char *p)
{
	if (addr == 40 && width == 1)
		return p[0] <= 1;
	if (addr == 50 && width == 2)
		return p[0] && p[0] <= 32 && p[1] == 0;
	if (addr == 42 && width == 6) {
		unsigned int limit = p[2] | p[3] << 8;
		return p[1] < 16 && limit && limit <= hd1910_max_current_counts &&
		       p[4] && p[4] <= 250 && !p[5];
	}
	return false;
}

#endif

static inline bool allow_frame(const unsigned char *p, unsigned int size, bool motion)
{
	unsigned int n, i, sum = 0, mask = 0, step;
	unsigned char body[pdb_max_data + 6];
	int payload;

	if (size < 7 || size > pdb_max_wire + 1 || *p++)
		return false;
	n = size - 1;
	if (p[0] != 255 || p[1] != 255) {
		payload = pdb_decode(body, p, n, pdb_request);
		return payload >= 0 && pdb_command(body[1], payload) &&
		       (!motion || body[1] < pdb_enter);
	}
	for (i = 2; i < n; i++)
		sum += p[i];
	if ((sum & 255) != 255 || p[3] + 4U != n)
		return false;
#ifdef PDB_JIG
	if (p[2] == 254 && p[4] == 0x83)
		return false;
	if (p[4] == 0x0b)
		return motion && servo_id(p[2]) && n == 8 && p[5] == 0 && p[6] == 8;
#endif
	if (servo_id(p[2]))
		return (p[4] == 1 && n == 6) ||
		       (p[4] == 2 && n == 8 && p[6] && p[5] + p[6] <= 71) ||
		       (motion && p[4] == 3 && n >= 8 && servo_ram(p[5], n - 7, p + 6));
	if (p[2] != 254 || n < 9)
		return false;
	if (p[4] == 0x82) {
		if (!((p[5] == 56 && (p[6] == 4 || p[6] == 15)) ||
		      (p[5] == 62 && p[6] == 9) ||
		      (motion && ((p[5] == 40 && p[6] == 1) || (p[5] == 50 && p[6] == 2)))))
			return false;
		step = 1;
	} else if (motion && p[4] == 0x83 && p[6]) {
		step = p[6] + 1;
		if ((n - 8) % step)
			return false;
	} else {
		return false;
	}
	for (i = 7; i < n - 1; i += step) {
		unsigned int id = p[i];
		if (!servo_id(id) || (mask & (1U << id)))
			return false;
		mask |= 1U << id;
		if (step > 1 && !servo_ram(p[5], p[6], p + i + 1))
			return false;
	}
	return true;
}

static inline bool tx_allowed(const unsigned char *p, unsigned int size)
{
	return allow_frame(p, size, false);
}
