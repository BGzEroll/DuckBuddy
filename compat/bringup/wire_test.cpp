// Exercise Uart + guard on a new PTY pair. No device path argument.
#include "../policy/guard.hpp"
#include <cassert>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <pty.h>
#include <thread>
#include <vector>
using namespace shadow;
static void interrupt(int) {}
static void test(unsigned mode) {
    int master, slave;
    char name[100], marker[] = "/tmp/duck-wire.XXXXXX";
    assert(!openpty(&master, &slave, name, nullptr, nullptr));
    termios t{};
    assert(!tcgetattr(slave, &t));
    cfmakeraw(&t);
    assert(!tcsetattr(slave, TCSANOW, &t));
    close(mkstemp(marker));
    auto caller = pthread_self();
    std::thread peer([=] {
        uint8_t request[64]{}, reply[max_request]{}, want[64]{};
        unsigned len = encode(want, Info, 1, nullptr, 0), n = 0;
        while (n < len) {
            auto got = read(master, request + n, sizeof(request) - n);
            assert(got > 0);
            n += got;
        }
        assert(n == len && !memcmp(request, want, n));
        // INFO data after address/op/seq, including the entire reply header.
        uint8_t body[22]{};
        body[15] = 15;
        body[16] = 138;
        body[17] = 5;
        body[18] = 64;
        body[19] = 66;
        body[20] = 15;
        auto size = encode(reply, Info, mode == 2 ? 0 : 1, body, sizeof(body));
        reply[2] = reply_tag;
        if (mode == 1)
            reply[12] ^= 1;
        if (mode == 3)
            size -= 5;
        if (mode == 4)
            usleep(81000);
        if (mode == 5)
            return;
        if (!mode) {
            usleep(2000);
            pthread_kill(caller, SIGUSR1);
            uint8_t prefix[] = {0xff, 0xff, 0x0b, 0x02};
            assert(write(master, prefix, sizeof(prefix)) == sizeof(prefix));
        }
        assert(write(master, reply + 1, 7) == 7);
        usleep(1000);
        assert(write(master, reply + 8, size - 8) == ssize_t(size - 8));
    });
    Session a;
    int rc = a.open_device(name, marker);
    peer.join();
    assert(rc == (mode ? 255 : 0));
    assert(a.guard.requests == 1);
    assert(lseek(a.guard.mark, 0, SEEK_END) == (mode ? 1 : 0));
    if (mode) {
        InfoData d{};
        assert(!a.hw.info(d) && a.guard.requests == 1);
    }
    close(master);
    close(slave);
    unlink(marker);
}
int main() {
    struct sigaction sa{};
    sa.sa_handler = interrupt;
    sigaction(SIGUSR1, &sa, nullptr);
    for (unsigned i = 0; i <= 5; i++)
        test(i);
    puts("PTY: poll EINTR + split OK, CRC/previous sequence/truncation/late/silence all latched");
    // Reproduce the entire 16-bit request space including the failed grant.
    Guard g;
    g.armed_reads = true;
    const uint8_t ids[] = {10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 15, 16, 17, 18, 19};
    memcpy(g.ids, ids, sizeof ids);
    auto want = g.expected(Exchange, 15);
    for (unsigned i = 0; i < 65536; i++) {
        uint8_t tx[max_request], plain[max_frame];
        auto size = encode(tx, Exchange, i, want.args, want.length);
        assert(size == 34 && g.allow(tx, size, Exchange, i));
        if (i == 1825) {
            const uint8_t actual[] = {0x00, 0xd5, 0x51, 0x21, 0x00, 0xe2, 0xc8, 0x20, 0x21,
                                      0x07, 0x0f, 0,    0,    0,    0,    0,    15,   10,
                                      11,   12,   13,   14,   20,   21,   22,   23,   24,
                                      15,   16,   17,   18,   19,   0x89, 0x3d};
            assert(sizeof(actual) == size && !memcmp(actual, tx, size));
        }
        tx[2] = reply_tag; // same inverse COBS/CRC for both bodies
        assert(decode(plain, tx + 1, size - 1, Exchange, i) == 26);
        assert(!memcmp(plain + 4, want.args, want.length));
    }
    puts("65536 sequence values OK, captured request #1825 matches the production encoder");
}
