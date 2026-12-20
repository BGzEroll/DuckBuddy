#pragma once
using u32 = unsigned;
struct Box {
    u32 ready, fault, pc, seq, done, words;
    u32 bells, periods, maxlate, total_late, missed, start_tick, start_cycle, tick, cycle;
    u32 hist[64];
    u32 a[768], b[768];
};
static_assert(sizeof(Box) <= 8192);
