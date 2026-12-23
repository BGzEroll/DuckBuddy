/* SPDX-License-Identifier: GPL-2.0 */
#pragma once
/* 1 Mbps, even continuous noise for the 60 ms host timeout is < 6 KiB.
 * A legal authorization fits the existing 4 KiB host input window. */
#define PDB_RING 16384U
struct rx_window {
	unsigned first, second;
};

static inline struct rx_window rx_window_at(unsigned tail, unsigned residue)
{
	unsigned head = (PDB_RING - residue) % PDB_RING;
	unsigned count = (head + PDB_RING - tail) % PDB_RING;
	unsigned first = count < PDB_RING - tail ? count : PDB_RING - tail;
	struct rx_window window = {first, count - first};

	return window;
}
