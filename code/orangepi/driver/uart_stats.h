/* SPDX-License-Identifier: GPL-2.0 */
#pragma once
#include <linux/types.h>
#include <linux/ioctl.h>
struct pdb_sample {
    __u64 issued, tx_done, first, last, gap, tick_gap, fault;
    __u32 irq, bytes, high, hw, sw, framing, parity, breaks, polls, cpu;
};
struct pdb_transition {
    __u64 start, stop;
    __u32 old_khz, new_khz, cpu, domain;
};
struct pdb_window {
    struct pdb_sample sample;
    struct pdb_transition change[2];
};
#define PDB_WINDOW _IOR('P', 8, struct pdb_window)
