#include "uart.h"
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/file.h>
#include <poll.h>
#include <time.h>
#include <cstring>

namespace pdb {
bool Uart::open_port(const char *name) {
    fd = open(name, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0 || flock(fd, LOCK_EX | LOCK_NB)) return false;
    termios t{};
    t.c_cflag = CS8 | CLOCAL | CREAD;
    t.c_cc[VMIN] = 1;
    cfsetspeed(&t, B1000000);
    return !tcsetattr(fd, TCSANOW, &t) && !tcflush(fd, TCIOFLUSH);
}
Uart::~Uart() {
    if (fd >= 0) close(fd);
}
static int64_t ms() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000 + t.tv_nsec / 1000000;
}
unsigned Uart::transfer(void *arg, const uint8_t *p, unsigned n, Command op, uint16_t seq,
                        uint8_t *reply) {
    auto &u = *static_cast<Uart *>(arg);
    auto &x = u.input;
    // 6.6 BSP 的 xmit 是 4096 B 环。仅下一帧将跨尾时归零。
    if (u.tail + n > 4096) {
        if (tcflush(u.fd, TCOFLUSH)) return 0;
        u.tail = 0;
    }
    if (write(u.fd, p, n) != ssize_t(n)) return 0;
    u.tail = (u.tail + n) & 4095;
    pollfd event = {u.fd, POLLIN, 0};
    const auto end = ms() + 60;
    unsigned used = 0;
    while (used < sizeof x) {
        int left = end - ms();
        if (left <= 0 || poll(&event, 1, left) <= 0) return 0;
        auto got = read(u.fd, x + used, sizeof(x) - used);
        if (got <= 0) return 0;
        used += got;
        // 只搜索以当前末尾结束的 PDB 完成帧，旁听内容整体跳过。
        auto cursor = x + (used > max_frame ? used - max_frame : 0);
        while (cursor + 26 <= x + used) {
            auto h = static_cast<uint8_t *>(memchr(cursor, 0xd5, x + used - 25 - cursor));
            if (!h) break;
            cursor = h + 1;
            if (h[1] != 0x52 || (h[2] + 128 * h[3]) != x + used - h) continue;
            unsigned len = decode(reply, h, x + used - h, op, seq);
            if (len) return len;
        }
    }
    return 0;
}
} // namespace pdb
