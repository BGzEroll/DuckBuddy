#include "uart.h"
#include <climits>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/file.h>
#include <poll.h>
#include <time.h>
#include <cstring>
#include <cstdio>
#include <cerrno>

namespace pdb {
bool Uart::open_port(const char *name) {
    char path[PATH_MAX];
    if (!realpath(name, path) || (strncmp(path, "/dev/pts/", 9) && strncmp(path, "/tmp/policy.", 12)))
        return false;
    fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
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
    u.rejected = false;
    unsigned used = 0, chunks = 0;
    auto fail = [&](const char *reason, int err = 0) {
        fprintf(stderr, "uart7 %s errno=%d seq=%u chunks=%u rx=%u tx=", reason, err,
                unsigned(seq), chunks, used);
        for (unsigned i = 0; i < n; ++i) fprintf(stderr, "%02x", p[i]);
        fputs(" rx=", stderr);
        for (unsigned i = 0; i < used; ++i) fprintf(stderr, "%02x", x[i]);
        fputc('\n', stderr);
        return 0u;
    };
    auto sent = write(u.fd, p, n);
    if (sent != ssize_t(n)) {
        // See pdb_uart.c send(): these errors precede dma_async_issue_pending.
        u.rejected = sent < 0 && (errno == EBUSY || errno == EMSGSIZE || errno == EFAULT);
        return fail(u.rejected ? "not-submitted" : "write-unknown", sent < 0 ? errno : 0);
    }
    pollfd event = {u.fd, POLLIN, 0};
    const auto end = ms() + 60;
    while (used < sizeof x) {
        int left = end - ms();
        if (left <= 0) return fail("timeout");
        int ready = poll(&event, 1, left);
        if (ready < 0 && errno == EINTR) continue; // resume waiting, never resend
        if (ready < 0) return fail("poll", errno);
        if (!ready) return fail("timeout");
        if (!(event.revents & POLLIN)) return fail("poll-revents", event.revents);
        auto got = read(u.fd, x + used, sizeof(x) - used);
        if (got < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        if (got <= 0) return fail("read", got < 0 ? errno : 0);
        ++chunks;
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
    return fail("rx-full");
}
} // namespace pdb
