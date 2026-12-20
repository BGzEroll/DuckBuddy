#include "../code/orangepi/io/uart.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
// 该二进制只链接 UART 和编解码，不链接运动 API。空载荷无舵机 ID 和寄存器字段。
long now() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
}
int main(int argc, char **v) {
    if (argc != 3)
        return 2;
    pdb::Uart uart;
    if (!uart.open_port())
        return 1;
    auto link = uart.link();
    int hz = atoi(v[1]), count = atoi(v[2]);
    uint8_t tx[pdb::max_request], rx[pdb::max_frame];
    uint64_t stats[4];
    long target = now();
    for (int i = 0; i <= count; i++) {
        auto cmd = i ? pdb::Imu : pdb::Info;
        auto size = pdb::encode(tx, cmd, i + 1, nullptr, 0);
        if (memchr(tx, 255, size))
            return 2;
        if (hz && i) {
            target += 1000000000L / hz;
            timespec deadline = {target / 1000000000L, target % 1000000000L};
            clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr);
        }
        long t = now();
        unsigned used = link.transfer(link.context, tx, size, cmd, i + 1, rx);
        long end = now();
        if (used != pdb::reply::header + (i ? imu::payload_size : pdb::info_size) ||
            rx[pdb::reply::status]) {
            uart.counters(stats);
            fprintf(stderr, "seq=%d received=%u dt_ns=%ld irq=%lu overruns=%lu errors=%lu\n", i + 1,
                    used, end - t, stats[1], stats[2], stats[3]);
            return 1;
        }
        auto p = rx + pdb::reply::header;
        if (!i) {
            uint32_t baud;
            memcpy(&baud, p + 3, 4);
            printf("# capacity=%d baud=%u\n", p[0], baud);
            puts("start_ns,rtt_ns,busy_ns,irq,overruns,errors,grant_us,us_per_tick,axes_seq,axes_ticks,"
                 "axes_us,fusion_seq,fusion_ticks,fusion_us,ax,ay,az,gx,gy,gz,qw,qx,qy,qz");
            continue;
        }
        if (!uart.counters(stats))
            return 3;
        imu::SixAxis a{};
        imu::Fusion f{};
        uint32_t grant;
        float tick;
        memcpy(&grant, rx + pdb::reply::granted, 4);
        memcpy(&tick, p, 4);
        memcpy(&a, p + 4, imu::axes_size);
        memcpy(&f, p + 4 + imu::axes_size, imu::fusion_size);
        printf("%ld,%ld,%ld,%lu,%lu,%lu,%u,%g,%u,%lu,%u,%u,%lu,%u,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g\n", t,
               end - t, long(stats[0]) >= t ? long(stats[0]) - t : -1L, stats[1], stats[2], stats[3], grant, tick,
               a.sequence, a.ticks, a.published_us, f.sequence, f.ticks, f.published_us, a.accel.x,
               a.accel.y, a.accel.z, a.gyro.x, a.gyro.y, a.gyro.z, f.q.w, f.q.x, f.q.y, f.q.z);
    }
}
