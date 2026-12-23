// The only bus here is a simulated Link. No open_board calls.
#include "guard.hpp"
#include <cassert>
#include <cstdlib>
using namespace shadow;
struct Probe {
    unsigned count = 15;
    int on = -1;
    unsigned seen = 0;
    static unsigned receive(void *ctx, const uint8_t *, unsigned, Command op, uint16_t seq,
                            uint8_t *b) {
        auto &p = *static_cast<Probe *>(ctx);
        auto id = p.seen++;
        if (id >= 200)
            id++;
        assert(op == Read);
        memset(b, 0, 25);
        b[0] = 200;
        b[1] = Read;
        b[2] = seq;
        b[3] = seq >> 8;
        if (id < 10 || id >= 10 + p.count) {
            b[4] = 3;
            return 19;
        }
        b[14] = 1;
        b[16] = 1;
        b[17] = 1;
        b[19] = id;
        b[24] = int(id) == p.on;
        return 25;
    }
};
void discover(unsigned count, int on, int want) {
    Probe p{count, on};
    Session s;
    char tmp[] = "/tmp/discovery.XXXXXX";
    s.guard.mark = mkstemp(tmp);
    unlink(tmp);
    s.guard.wire = {&p, Probe::receive};
    assert(s.discover() == want);
    if (on >= 0)
        assert(p.seen == unsigned(on + 1));
    assert(s.guard.armed_reads == (want == 0));
}
int main() {
    discover(14, -1, -ENODEV);
    discover(16, -1, -E2BIG);
    discover(15, 12, result::powered);
    discover(15, -1, 0);
    for (int mode = 0; mode < 3; mode++) {
        Guard g;
        char tmp[] = "/tmp/fault.XXXXXX";
        g.mark = mkstemp(tmp);
        unlink(tmp);
        g.wire = {&mode,
                  [](void *ctx, const uint8_t *, unsigned, Command op, uint16_t seq, uint8_t *b) {
                      auto fault = *static_cast<int *>(ctx);
                      memset(b, 0, 26);
                      b[0] = address;
                      b[1] = op;
                      b[2] = seq + (fault == 1);
                      return fault == 0 ? 0u : fault == 1 ? 26u : 25u;
                  }};
        InfoData info;
        Hardware h(g.link());
        assert(!h.info(info) && h.result == 255);
        assert(!h.info(info) && g.requests == 1);
        assert(g.blocked && lseek(g.mark, 0, SEEK_END) == 1);
    }
}
