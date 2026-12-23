// Offline only. The mock has no descriptor and cannot call Uart.
#include "guard.hpp"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
using namespace shadow;
struct Mock {
    Guard filter;
    unsigned width = 6, mask = 0x7dff;
    bool fail = false;
    static unsigned transfer(void *ctx, const uint8_t *tx, unsigned n, Command op, uint16_t seq,
                             uint8_t *b) {
        auto &m = *static_cast<Mock *>(ctx);
        memset(b, 0, max_frame);
        if (op == Info) {
            b[19] = maximum;
            return 26;
        }
        assert(op == Exchange);
        assert(!m.filter.allow(tx, n, op, seq));
        // Independent expected payload for a 2048/2000/250 six-byte goal.
        uint8_t args[112] = {uint8_t(m.width),
                             6,
                             uint8_t(m.mask),
                             uint8_t(m.mask >> 8),
                             uint8_t(m.width == 6 ? 3 : 0),
                             0,
                             15};
        memcpy(args + 7, m.filter.ids, maximum);
        unsigned len = 22;
        for (unsigned j = 0; j < maximum; j++)
            if (m.mask >> j & 1) {
                const uint8_t block[] = {0, 8, 208, 7, 250, 0};
                memcpy(args + len, block, 6);
                len += 6;
            }
        uint8_t expected[max_request];
        assert(encode(expected, Exchange, seq, args, len) == n && !memcmp(tx, expected, n));
        b[19] = m.mask;
        b[20] = m.mask >> 8;
        if (m.fail) {
            b[4] = result::timeout;
            return 24;
        }
        b[14] = 255;
        b[15] = 127;
        b[16] = 15;
        b[17] = m.width;
        b[18] = 1;
        if (m.width == 6) {
            b[21] = 3;
            b[23] = 9;
        }
        unsigned body = 24 + 15 * (4 + m.width) + (m.width == 6 ? 26 : 0) + 108;
        unsigned driven = __builtin_popcount(m.mask);
        unsigned bytes =
            n + 8 + 7 * driven + 23 + 15 * (6 + m.width) + (m.width == 6 ? 40 : 0) + body + 7;
        printf("width=%u joints=%u request=%u reply_body=%u minimum_bytes=%u\n", m.width, driven, n,
               body, bytes);
        return body;
    }
};
unsigned never(void *, const uint8_t *, unsigned, Command, uint16_t, uint8_t *) { abort(); }
int main() {
    Mock m;
    m.filter.armed_reads = true;
    for (int j = 0; j < 15; j++)
        m.filter.ids[j] = 10 + j;
    Hardware hw({&m, Mock::transfer});
    assert(hw.init(m.filter.ids, 15));
    Cycle c;
    c.update = Update::goal;
    for (auto &g : c.goals)
        g = {2048 * rad_per_count, 2000, 250 * speed_unit, 0};
    for (unsigned w : {6, 15})
        for (unsigned mask : {0x7dff, 0x7fff, 0x7df7}) {
            m.width = w;
            m.mask = c.write_mask = mask;
            c.range = Range(w);
            c.slow_mask = w == 6 ? 3 : 0;
            assert(hw.exchange(c) && hw.outcome.returned && hw.outcome.transmitted == mask);
        }
    m.fail = true;
    assert(!hw.exchange(c) && hw.outcome.returned && hw.outcome.transmitted == m.mask &&
           hw.result == 3);

    Session s;
    s.guard.wire = {nullptr, never};
    char mark[] = "/tmp/mock.XXXXXX";
    s.guard.mark = mkstemp(mark);
    unlink(mark);
    // No opcode carrying a write can reach the wrapped link, even when
    // supplied manually via Hardware::access.
    for (auto op : {Write, RegWrite, Configure, Action, SyncWrite, SyncRead, Ping, Imu}) {
        Hardware h(s.guard.link());
        unsigned n;
        uint8_t p[] = {10, 40, 1, 1};
        assert(!h.access(op, p, sizeof p, n) && !h.outcome.returned);
    }
    assert(!s.guard.requests);
    puts("offline mask, partial failure, register and torque barriers OK");
}
