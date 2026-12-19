#include "uart.h"
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/file.h>
#include <poll.h>
#include <time.h>
#include <cstring>

namespace pdb {
bool Uart::open_port(const char *name) {
    fd = open(name, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0 || flock(fd, LOCK_EX | LOCK_NB)) return false;
    return true;
}
bool Uart::counters(uint64_t (&data)[4]) const {
    return ioctl(fd, _IOR('P', 7, uint64_t[4]), data) == 0;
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
    if (write(u.fd, p, n) != ssize_t(n)) return 0;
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
        while (x + used - cursor >= min_frame) {
            auto h = static_cast<uint8_t *>(memchr(cursor, magic, x + used - (min_frame - 1) - cursor));
            if (!h) break;
            cursor = h + 1;
            if (h[1] != reply_tag || (h[2] + 128 * h[3]) != x + used - h) continue;
            unsigned len = decode(reply, h, x + used - h, op, seq);
            if (len) return len;
        }
    }
    return 0;
}
} // namespace pdb
