#include "schedule.h"
#ifndef __riscv
#include <cstdio>
#include <thread>
#include <cassert>
#endif
static state s;
static bool produce(word id) {
    auto *a = s.requests.write_slot();
    if (!a)
        return false;
    a->id = id;
    a->issued = id * 173u;
    for (int i = 0; i < 12; i++)
        a->payload[i] = id * 71u + i;
    a->check = sum(*a);
    s.requests.publish();
    return true;
}
static int take(word id) {
    auto *b = s.replies.read_slot();
    if (!b)
        return 0;
    if (b->id != id || b->issued != id * 173u || b->check != sum(*b))
        return -1;
    for (int i = 0; i < 12; i++)
        if (b->payload[i] != ((id * 71u + i) ^ id))
            return -1;
    s.replies.consume();
    return 1;
}
static int test() {
    s.requests.head = s.requests.tail = s.replies.head = s.replies.tail = ~15u;
    schedule q{0xfffffff0u, 0};
    for (int i = 1; i <= 32; i++)
        if (!produce(i))
            return 1;
    if (produce(33))
        return 2;
    for (int i = 1; i <= 32; i++)
        if (!service(s, i))
            return 3;
    if (!produce(33) || service(s, 33) || s.blocked != 1)
        return 4;
    for (int i = 1; i <= 32; i++)
        if (take(i) != 1)
            return 5;
    if (!service(s, 34) || take(33) != 1)
        return 6;
    if (!produce(34))
        return 7;
    s.requests.read_slot()->payload[0] ^= 1;
    if (!service(s, 35) || s.corrupt != 1)
        return 8;
    s.replies.consume();
    for (int i = 0; i < 100000; i++) {
        auto late = i % 1000 == 0 ? 5203u : 3u;
        q.advance(s, q.due + late);
        if (!produce(i) || !service(s, q.due) || take(i) != 1)
            return 9;
    }
    if (s.periods != 100000 || s.skips != 200 || s.slow_task != 10020 || s.late != 5203 ||
        s.corrupt != 1)
        return 10;
    return 0;
}
#ifdef __riscv
extern "C" int simulate() { return test(); }
#else
int main() {
    assert(test() == 0);
    constexpr int n = 1000000;
    std::thread worker([] {
        for (unsigned i = 0; i < n;)
            if (service(s, i))
                i++;
    });
    for (unsigned sent = 0, got = 0; got < n;) {
        if (sent < n && produce(sent))
            sent++;
        int rc = take(got);
        assert(rc >= 0);
        got += rc;
    }
    worker.join();
    assert(s.corrupt == 1);
    printf("SPSC=%d payload=%zu shared=%zu scheduler=%u late_skips=%u slow=%u injected_errors=%u\n", n,
           sizeof(packet), sizeof(state), s.periods, s.skips, s.slow_task, s.corrupt);
}
#endif
