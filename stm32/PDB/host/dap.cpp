// Linux USBFS，CMSIS-DAP v2 的 64 字节批量端点。
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <fcntl.h>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>

using Byte = uint8_t;
using Word = uint32_t;
#define LE(x) Byte(x), Byte((x) >> 8), Byte((x) >> 16), Byte((x) >> 24)
constexpr Word base = 0x20000000;
int fd;

void check(bool ok) {
    if (!ok) {
        std::fprintf(stderr, "DAP transfer failed\n");
        std::exit(1);
    }
}

Byte reply[64];
template <size_t N> void command(const Byte (&cmd)[N]) {
    usbdevfs_bulktransfer tx{1, N, 500, const_cast<Byte *>(cmd)}, rx{0x81, 64, 500, reply};
    check(ioctl(fd, USBDEVFS_BULK, &tx) == N);
    int len = ioctl(fd, USBDEVFS_BULK, &rx);
    check(len >= 2 && reply[0] == cmd[0]);
    if (N >= 3 && cmd[0] == 5) {
        check(len >= 3 && reply[1] == cmd[2] && reply[2] == 1);
        if (cmd[2] == 4) check(len >= 7);
    }
}

void connect(Word hz) {
    // DAP_Connect(SWD)、SWJ_Clock、TransferConfigure、SWD_Configure。
    command({2, 1});
    command({0x11, LE(hz)});
    command({4, 0, 50, 0, 0, 0});
    command({0x13, 0});
    command({0x12, 64, 255, 255, 255, 255, 255, 255, 255, 255});
    command({0x12, 16, 0x9e, 0xe7});
    command({0x12, 64, 255, 255, 255, 255, 255, 255, 255, 0});
    // 读 DP ID，清除粘滞错误，请求调试电源，选择 MEM-AP。
    command({5, 0, 4, 2, 0, LE(30), 4, LE(0x50000000), 8, LE(0)});
    check(reply[3] == 0x77 && reply[4] == 0x14 && reply[5] == 0xc1 && reply[6] == 0x0b);
    command({5, 0, 1, 1, LE(0x23000052)});
}

constexpr int window = 4;
usbdevfs_urb tx[window], rx[window];
Byte req[window][32], resp[window][64];

void submit(usbdevfs_urb &urb, Byte ep, Byte *buf, int len) {
    urb.type = USBDEVFS_URB_TYPE_BULK;
    urb.endpoint = ep;
    urb.buffer = buf;
    urb.buffer_length = len;
    check(ioctl(fd, USBDEVFS_SUBMITURB, &urb) == 0);
}

// 每个传输显式设置 TAR，避开 AHB-AP 自动增址的 1 KiB 边界。
unsigned chunk(Word addr, unsigned len) { return std::min({52u, len, 1024 - (addr & 1023)}); }
void read_ram(Word addr, Byte *dest, unsigned len) {
    unsigned sent = 0, received = 0, in = 0, out = 0;
    while (received < len) {
        while (sent < len && in - out < window) {
            int slot = in % window;
            Word a = addr + sent;
            unsigned n = chunk(a, len - sent);
            // DAP_ExecuteCommands 组合 TAR 写入和 DRW 连续读取。
            Byte b[] = {0x7f, 2, 5, 0, 1, 5, LE(a), 6, 0, Byte(n / 4), 0, 15};
            memcpy(req[slot], b, sizeof b);
            submit(tx[slot], 1, req[slot], sizeof b);
            submit(rx[slot], 0x81, resp[slot], 64);
            sent += n;
            in++;
        }
        usbdevfs_urb *u;
        check(ioctl(fd, USBDEVFS_REAPURB, &u) == 0 && !u->status);
        if (u->endpoint == 1) continue;
        unsigned n = chunk(addr + received, len - received);
        Byte *p = resp[out % window];
        check(u->buffer == p && u->actual_length == int(9 + n) && p[4] == 1 && p[8] == 1);
        memcpy(dest + received, p + 9, n);
        received += n;
        out++;
    }
}

int main(int argc, char **argv) {
    if (argc != 3) return 2;
    fd = open(argv[1], O_RDWR);
    int intf = 3;
    check(ioctl(fd, USBDEVFS_CLAIMINTERFACE, &intf) == 0);
    // 上一次进程中途退出时，探针可能仍有已排队的应答。
    usbdevfs_bulktransfer pending{0x81, 64, 30, reply};
    while (ioctl(fd, USBDEVFS_BULK, &pending) > 0) {}
    connect(atoi(argv[2]));
    usleep(100000);
    Word info[12];
    read_ram(base, (Byte *)info, sizeof info);
    check(!memcmp(info, "SEGGER RTT", 10) && info[8] && info[8] <= 4096 && info[7] >= base &&
          info[7] <= base + 8192 - info[8] && info[10] < info[8]);
    alignas(4) Byte buf[4096];
    const unsigned capacity = info[8];
    Word rd = info[10], wr = info[9];
    while (true) {
        check(wr < capacity && !(wr & 3) && !(rd & 3));
        // 积压时每 10 个批量包提交一次读指针，让 MCU 尽早复用已读空间。
        unsigned count = std::min(520u, wr >= rd ? wr - rd : capacity + wr - rd);
        if (count) {
            unsigned first = std::min(count, capacity - rd);
            read_ram(info[7] + rd, buf, first);
            if (count > first) read_ram(info[7], buf + first, count - first);
            check(write(1, buf, count) == count);
            rd += count;
            if (rd >= capacity) rd -= capacity;
        } else {
            usleep(1000);
        }
        // 一条 CMSIS-DAP 命令提交已消费偏移，并获取新的写偏移。
        command({5, 0, 4, 5, LE(base + 40), 13, LE(rd), 5, LE(base + 36), 15});
        memcpy(&wr, reply + 3, 4);
    }
}
