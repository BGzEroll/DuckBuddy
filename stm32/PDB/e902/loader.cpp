#include <algorithm>
#include "loader.h"
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <termios.h>
#include <unistd.h>
#include <time.h>
#include <signal.h>
namespace rt {
using u32 = uint32_t;
static void barrier() { asm volatile("dsb sy" ::: "memory"); }
static int64_t ns() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000LL + t.tv_nsec;
}
bool Loader::begin(const char *path) {
    alignas(4) unsigned char image[0x6000]{};
    int in = open(path, O_RDONLY);
    if (in < 0) return false;
    int len = read(in, image, sizeof image);
    close(in);
    if (len <= 0 || len >= int(sizeof image)) return false;
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) return false;
    auto map = [&](unsigned a, unsigned size = 4096) {
        return static_cast<volatile u32 *>(
            mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, a));
    };
    ram = map(0x60000, 32768);
    cfg = map(0x7032000);
    reset = map(0x7050000);
    uart = map(0x7080000);
    clk = map(0x7010000);
    auto local = map(0x3004000), remote = map(0x7094000);
    close(fd);
    if (ram == MAP_FAILED || cfg == MAP_FAILED || reset == MAP_FAILED || uart == MAP_FAILED ||
        clk == MAP_FAILED)
        return false;
    if (clk[135] != 0x10003 || cfg[129] != 0x40004000 || reset[2] != 1 || clk[4] != 0x300000b)
        return false;
    for (unsigned i = 0; i < 8192; i++)
        if (ram[i]) return false;
    serial = open("/dev/ttyS7", O_RDWR | O_NONBLOCK | O_NOCTTY);
    if (serial < 0 || flock(serial, LOCK_EX | LOCK_NB)) return false;
    termios t{};
    t.c_cflag = CS8 | CLOCAL | CREAD;
    t.c_cc[VMIN] = 1;
    cfsetspeed(&t, B1000000);
    if (tcsetattr(serial, TCSANOW, &t) || tcflush(serial, TCIOFLUSH)) return false;
    // tty 保持门控和引脚，Linux 不启动 TX DMA，关 UART IER 后交给 E902。
    sigset_t block;
    sigemptyset(&block);
    sigaddset(&block, SIGTERM);
    sigaddset(&block, SIGINT);
    sigaddset(&block, SIGHUP);
    sigprocmask(SIG_BLOCK, &block, &oldmask);
    ier = uart[1];
    vector = cfg[129];
    control = reset[2];
    apbs = clk[4];
    uart[1] = 0;
    barrier();
    reset[2] = control & ~1u;
    barrier();
    for (int i = 0; i < len; i += 4) {
        u32 word;
        memcpy(&word, image + i, 4);
        ram[i / 4] = word;
    }
    mail = reinterpret_cast<volatile Mail *>(ram + 0x1800);
    barrier();
    cfg[129] = 0x40020000;
    barrier();
    reset[2] = control;
    barrier();
    usleep(2000);
    printf("E902 ready %x fault %x pc %x timer %u irq %u UART %x DMA %x CLIC %x\n", mail->ready,
           mail->fault, mail->pc, mail->timer, mail->irq_count, mail->uart, mail->dma, mail->clic);
    if (mail->ready != 0xe902 || mail->fault || !mail->irq_count) return false;
    if (local != MAP_FAILED && remote != MAP_FAILED && !local[8] && !remote[8] && !local[25] &&
        !remote[26]) {
        unsigned times[128], n = 0;
        unsigned long long sum = 0;
        for (; n < 128; ++n) {
            unsigned token = 0x55000 + n;
            auto begin = ns();
            remote[30] = token;
            barrier();
            mail->mode = ping;
            barrier();
            mail->request = n + 1;
            while (mail->done != n + 1 && ns() - begin < 1000000) {
            }
            if (!local[25] || local[29] != token + 1) break;
            local[9] = 4;
            times[n] = ns() - begin;
            sum += times[n];
        }
        if (n) {
            std::sort(times, times + n);
            printf("mailbox count %u ns mean %llu p99 %u max %u\n", n, sum / n, times[n * 99 / 100],
                   times[n - 1]);
        } else
            printf("mailbox not delivered, status %u %u\n", local[25], remote[26]);
    }
    return true;
}
Loader::~Loader() {
    if (mail) {
        printf("E902 irq %u fault %x pc %x status %u bytes %u missed %u\n", mail->irq_count, mail->fault,
               mail->pc, mail->status, mail->receive_count, mail->skipped);
        reset[2] = control & ~1u;
        barrier();
        cfg[129] = vector;
        for (unsigned i = 0; i < 8192; i++) ram[i] = 0;
        barrier();
        reset[2] = control;
        barrier();
        usleep(150000);
        clk[4] = apbs;
        barrier();
        uart[1] = ier;
        printf("SCP vector %x reset %x APBS1 %x\n", cfg[129], reset[2], clk[4]);
    }
    if (serial >= 0) close(serial);
    if (mail) sigprocmask(SIG_SETMASK, &oldmask, nullptr);
}
unsigned Loader::transfer(void *self, const uint8_t *src, unsigned n, pdb::Command op, uint16_t seq,
                          uint8_t *out) {
    auto &l = *static_cast<Loader *>(self);
    auto &m = *l.mail;
    for (unsigned i = 0; i < n; i += 4) {
        u32 word = 0;
        memcpy(&word, src + i, n - i >= 4 ? 4 : n - i);
        m.tx[i / 4] = word;
    }
    m.size = n;
    m.op = op;
    m.seq = seq;
    m.mode = l.schedule && op == pdb::Exchange ? periodic : 0;
    u32 id = m.request + 1;
    barrier();
    m.request = id;
    auto until = ns() + 80000000;
    while (m.done != id) {
        if (m.fault || ns() > until) return 0;
        usleep(240);
    }
    barrier();
    if (m.status || m.length > pdb::max_frame) return 0;
    unsigned size = m.length;
    for (unsigned i = 0; i < size; i += 4) {
        u32 word = m.rx[i / 4];
        memcpy(out + i, &word, size - i >= 4 ? 4 : size - i);
    }
    return size;
}
} // namespace rt
