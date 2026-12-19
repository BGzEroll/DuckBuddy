#include "stm32g031xx.h"
#include "stream.h"
#include <string.h>

extern "C" uint32_t _stack, _ebss;

namespace imu {
static Stats windows[2];
Stats *stats = windows;

namespace {
alignas(4) char ring[BENCH ? 1024 : PROFILE ? 1536 : 2560];
// SEGGER RTT control block, up channel 0, NO_BLOCK_SKIP
struct Channel {
    const char *name;
    char *data;
    uint32_t size;
    volatile uint32_t write, read;
    uint32_t flags;
};
struct Control {
    char id[16];
    uint32_t up, down;
    Channel channel;
};
__attribute__((section(".rtt"), used)) Control rtt = {
    "SEGGER RTT", 1, 0, {"IMU", ring, sizeof ring, 0, 0, 0}};

// 包以 32 位字对齐，环满时整包跳过。给每秒统计留一个包的空间。
unsigned wrap(unsigned n) { return n >= sizeof ring ? n - sizeof ring : n; }
void send(uint8_t kind, const void *payload, unsigned bytes, unsigned samples = 0) {
    unsigned pos = rtt.channel.write;
    unsigned reserve = kind == 0xb4 ? 0 : 4 + sizeof(Stats);
    if (wrap(rtt.channel.read + sizeof ring - pos - 1) < 4 + bytes + reserve) {
        stats->dropped += samples;
        return;
    }
    uint32_t header = 0xda | (kind << 8) | (uint32_t(uint8_t(fine)) << 16) | ((bytes / 4) << 24);
    memcpy(ring + pos, &header, 4);
    pos = wrap(pos + 4);
    unsigned first = sizeof(ring) - pos;
    if (bytes <= first) {
        memcpy(ring + pos, payload, bytes);
    } else {
        memcpy(ring + pos, payload, first);
        memcpy(ring, static_cast<const char *>(payload) + first, bytes - first);
    }
    __DMB();
    rtt.channel.write = wrap(pos + bytes);
    stats->bytes += bytes + 4;
}

// 只合并调试传输，各观测仍独立发布。两个时间戳在包内做无损差分。
struct Block {
    uint64_t ticks;
    uint32_t cycles;
    uint32_t words[42];
} block;
unsigned used, count;

void flush() {
    if (used) send(0xb1, &block, 12 + used * 4, count);
    used = count = 0;
}

uint32_t *append(unsigned type, uint64_t ticks, uint32_t cycles, unsigned length) {
    if (used + length > 42 || ticks - block.ticks >= 1024 || cycles - block.cycles >= (1u << 20))
        flush();
    if (!used) {
        block.ticks = ticks;
        block.cycles = cycles;
    }
    uint32_t *pos = block.words + used;
    *pos = (type << 30) | (uint32_t(ticks - block.ticks) << 20) | (cycles - block.cycles);
    used += length;
    count++;
    return pos + 1;
}
} // namespace

void trace(uint32_t cycles, const SixAxis &s, Raw3 accel, Raw3 gyro) {
#if RTT_DIV > 1
    static unsigned divider;
    if (++divider != RTT_DIV) return;
    divider = 0;
#endif
    Raw3 data[] = {accel, gyro};
    memcpy(append(1, s.ticks, cycles, 4), data, sizeof data);
}

void trace(uint32_t cycles, const Fusion &s, const uint16_t xyz[3], Raw3 gravity, Raw3 bias) {
#if RTT_DIV > 1
    static unsigned divider;
    if (++divider != RTT_DIV) return;
    divider = 0;
#endif
    // -0 也保留符号，便于上位机复现 MCU 选取的四元数符号。
    uint32_t bits;
    memcpy(&bits, &s.q.w, 4);
    struct {
        uint16_t xyz[3];
        Raw3 gravity, bias;
        uint16_t pad;
    } data = {{xyz[0], xyz[1], xyz[2]}, gravity, bias, 0};
    memcpy(append(2 + (bits >> 31), s.ticks, cycles, 6), &data, sizeof data);
}

void clock_pair(uint32_t ticks, uint32_t cycles) {
    uint32_t data[] = {ticks, cycles};
    send(0xb5, data, sizeof data);
}

void report() {
    flush();
    // 清零和发送都在临界区外。切换指针时仅屏蔽数条指令。
    Stats *sample = stats;
    Stats *next = &windows[sample == windows];
    *next = {};
    __disable_irq();
    stats = next;
    __enable_irq();
    sample->step = slot_ticks;
    sample->divider = RTT_DIV;
    sample->words = FIFO_WORDS;
#if PROFILE
    volatile uint32_t *p = &_ebss;
    while (p < &_stack && *p == 0xa55a3cc3) ++p;
    sample->stack = uint32_t(&_stack) - uint32_t(p);
#endif
    send(0xb4, sample, sizeof *sample);
}
} // namespace imu

#if !BENCH
#include "diagnostics.h"
#include "timebase.h"
#include "servo.h"
#include "bus.h"

namespace diagnostics {
void cycle(uint8_t *wire, unsigned size, uint16_t seq, const uint8_t *ids, unsigned count) {
    static uint32_t last;
    uint32_t now = clock64::now();
    if (now - last < (PROFILE ? 305000u : 105000u)) return;
    last = now;
    // 仅向 RTT 附加请求序号和 ID。UART 只发送原长度的完成帧。
    memcpy(wire + size, &seq, 2);
    memcpy(wire + size + 2, ids, count);
    unsigned bytes = size + 2 + count;
    unsigned pad = (-bytes) & 3;
    memset(wire + bytes, 0, pad);
    imu::send(0xb9, wire, bytes + pad);
}

void update() {
    static uint32_t last;
    const auto &group = *servo::group();
    if (group.received_us - last < 100000) return;
    last = group.received_us;

    // 完成帧已打包，复用即将归还的 RX 缓冲。每个 21 B 应答向前压成 20 B。
    uint8_t *out = bus::rx;
    memcpy(out, &group.sequence, 4);
    out += 4;
    for (unsigned i = 0; i < group.count; ++i) {
        const auto &s = group.items[i];
        memcpy(out, &s.received_us, 4);
        out[4] = s.id;
        memmove(out + 5, servo::raw(i) + 5, servo::feedback_size);
        out += 20;
    }
    imu::send(0xb8, bus::rx, out - bus::rx);
}
} // namespace diagnostics
#endif
