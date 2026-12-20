#pragma once
using word = unsigned;
struct packet {
    word id, issued, stamp, check;
    word payload[12];
};
struct fifo {
    alignas(64) word head;
    alignas(64) word tail;
    alignas(64) packet items[32];
    static word load(const word *p) { return __atomic_load_n(p, __ATOMIC_ACQUIRE); }
    static void store(word *p, word i) { __atomic_store_n(p, i, __ATOMIC_RELEASE); }
    packet *write_slot() { return head - load(&tail) == 32 ? nullptr : items + (head & 31); }
    packet *read_slot() { return tail == load(&head) ? nullptr : items + (tail & 31); }
    void publish() { store(&head, head + 1); }
    void consume() { store(&tail, tail + 1); }
};
struct state {
    word ready, fault, pc, periods, blocked, processed, corrupt, skips, late, slow_task;
    fifo requests, replies;
};
static_assert(sizeof(state) <= 8192);
inline word sum(const packet &p) {
    word z = p.id + p.issued;
    for (auto w : p.payload)
        z = (z << 5) + (z >> 27) + w;
    return z;
}
// 无外设命令，仅传递合成载荷。在输出满时不消费请求。
inline bool service(state &s, word now) {
    auto in = s.requests.read_slot();
    if (!in)
        return false;
    auto out = s.replies.write_slot();
    if (!out) {
        ++s.blocked;
        return false;
    }
    if (sum(*in) != in->check)
        ++s.corrupt;
    out->id = in->id;
    out->issued = in->issued;
    out->stamp = now;
    for (int i = 0; i < 12; i++)
        out->payload[i] = in->payload[i] ^ in->id;
    out->check = sum(*out);
    s.requests.consume();
    s.replies.publish();
    ++s.processed;
    return true;
}
struct schedule {
    word due, phase;
    static constexpr word step = 2600;
    void advance(state &s, word now) {
        word delay = now - due;
        if (delay > s.late)
            s.late = delay;
        word skipped = delay / step;
        s.skips += skipped;
        due += (skipped + 1) * step;
        phase += skipped + 1;
        s.slow_task += phase / 10;
        phase %= 10;
        ++s.periods;
    }
};
