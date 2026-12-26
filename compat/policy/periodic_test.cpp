// Legacy worker with memory-only transport.
#include "guard.hpp"
#include "../legacy/orangepi/io/periodic.h"
#include <cassert>
#include <cstdlib>
using namespace shadow;

struct Sim {
    unsigned stop_after = 0;
    unsigned tx = 0;
    static unsigned reply(void *ctx, const uint8_t *, unsigned, Command op, uint16_t seq, uint8_t *b) {
        auto &sim = *static_cast<Sim *>(ctx);
        memset(b, 0, 512);
        b[0] = address;
        b[1] = op;
        b[2] = seq;
        b[3] = seq >> 8;
        if (op == Info) {
            b[19] = 15;
            return 26;
        }
        assert(op == Exchange);
        unsigned n = sim.tx++;
        if (n == sim.stop_after)
            return 0;
        b[10] = n + 1;
        b[14] = 255;
        b[15] = 127;
        b[16] = 15;
        b[18] = 1;
        if (!n) {
            b[17] = 15;
            return 417;
        }
        auto i = (n - 1) * 2 % 15;
        auto mask = (1 << i) | (1 << ((i + 1) % 15));
        b[17] = 6;
        b[21] = mask;
        b[22] = mask >> 8;
        b[23] = 9;
        return 308;
    }
};
int main() {
    Sim sim{32};
    Session r;
    char tmp[] = "/tmp/periodic.XXXXXX";
    r.guard.mark = mkstemp(tmp);
    unlink(tmp);
    r.guard.wire = {&sim, Sim::reply};
    for (int i = 0; i < 15; i++)
        r.guard.ids[i] = 10 + i;
    r.guard.armed_reads = true;
    assert(r.hw.init(r.guard.ids, 15));
    Cycle seed;
    seed.range = Range::full;
    assert(r.hw.exchange(seed));
    Periodic periodic{r.hw};
    assert(periodic.start());
    for (unsigned i = 1; i <= sim.stop_after; i++) {
        Cycle next;
        auto j = (i-1)*2%15;
        next.slow_mask = (1u << j) | (1u << ((j+1)%15));
        auto ticket = periodic.submit(next);
        assert(ticket && periodic.wait(80));
        if(i < sim.stop_after) {
            assert(periodic.timing.ticket == ticket && r.hw.latest().sequence == i+1);
            assert(!r.hw.latest().written);
        }
    }
    periodic.stop();
    assert(sim.tx == 33 && r.guard.blocked);
    puts("legacy periodic submit, completion, rotation and lost handover OK");
}
