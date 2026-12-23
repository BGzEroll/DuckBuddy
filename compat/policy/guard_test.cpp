#include "guard.hpp"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <sys/wait.h>
using namespace shadow;
static unsigned crash(void *, const uint8_t *, unsigned, Command, uint16_t, uint8_t *) { _exit(42); }
int main() {
    Guard g;
    g.probe = 10;
    for (int i = 0; i < 15; i++)
        g.ids[i] = 10 + i;
    uint8_t bytes[max_request], b[max_frame]{};
    auto frame = [&](Request r) { return encode(bytes, r.op, 65535, r.args, r.length); };
    auto n = frame(g.expected(Read, 1));
    assert(g.allow(bytes, n, Read, 65535));
    assert(!g.allow(bytes, frame(g.expected(Read, 71)), Read, 65535));
    g.armed_reads = true;
    for (unsigned op = 0; op <= 255; op++) {
        auto cmd = Command(op);
        if (cmd == Info || cmd == Read || cmd == Exchange)
            continue;
        n = encode(bytes, cmd, 65535, nullptr, 0);
        assert(!g.allow(bytes, n, cmd, 65535));
    }
    for (unsigned reg = 0; reg < 256; reg++)
        for (unsigned len = 0; len < 256; len++) {
            Request r{Read, {10, uint8_t(reg), uint8_t(len)}, 3};
            n = frame(r);
            assert(g.allow(bytes, n, Read, 65535) == ((reg == 40 && len == 1) || (!reg && len == 71)));
        }
    auto r = g.expected(Exchange, 6, 3);
    n = frame(r);
    assert(g.allow(bytes, n, Exchange, 65535));
    for (unsigned i = 0; i < n; i++) {
        bytes[i] ^= 1;
        assert(!g.allow(bytes, n, Exchange, 65535));
        bytes[i] ^= 1;
        assert(!g.allow(bytes, i, Exchange, 65535));
    }
    for (unsigned i : {1, 2, 6, 7}) {
        r.args[1] = i;
        for (unsigned m : {0, 1, 32767}) {
            r.args[2] = m;
            r.args[3] = m >> 8;
            n = frame(r);
            assert(!g.allow(bytes, n, Exchange, 65535));
            assert(!g.allow(bytes, n, Info, 65535));
        }
    }
    char dev[] = "/tmp/policy.XXXXXX", mark[] = "/tmp/mark.XXXXXX";
    close(mkstemp(dev));
    close(mkstemp(mark));
    auto pid = fork();
    assert(pid >= 0);
    if (pid == 0) {
        g.mark = open(mark, O_RDWR);
        g.wire = {nullptr, crash};
        Hardware h(g.link());
        InfoData d;
        h.info(d);
        _exit(1);
    }
    int status;
    assert(waitpid(pid, &status, 0) == pid && WEXITSTATUS(status) == 42);
    Session one, two;
    assert(one.open_device(dev, mark) == 255);
    assert(two.open_device(dev, mark) == -EWOULDBLOCK);
    unlink(dev);
    unlink(mark);
    n = frame(g.expected(Exchange, 6, 3));
    b[0] = address;
    b[1] = Exchange;
    b[2] = b[3] = 255;
    b[14] = 255;
    b[15] = 127;
    b[16] = 15;
    b[17] = 6;
    b[18] = 1;
    b[21] = 3;
    b[23] = 9;
    assert(g.valid(bytes, n, Exchange, 65535, b, 308));
    for (auto i : {2, 3, 14, 16, 17, 18, 19, 21, 23}) {
        b[i] ^= 1;
        assert(!g.valid(bytes, n, Exchange, 65535, b, 308));
        b[i] ^= 1;
    }
    puts("read-only boundary OK");
}
