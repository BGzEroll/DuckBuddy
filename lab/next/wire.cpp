// 仅开发机，合成成功/错误完成帧，复用真实主机解码器。不编入板上程序，不打开设备。
#include "../../code/protocol/codec.h"
#include "../../code/protocol/imu.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <random>

using namespace pdb;

// 按 transport.cpp 的完成帧布局追加 CRC，再按不含 FF 的连续段独立打包。
static unsigned response(uint8_t *frame, uint8_t *body, unsigned len) {
    uint16_t crc = crc_init;
    for (unsigned i = 0; i < len; i++)
        crc = crc16(crc, body[i]);
    body[len++] = crc >> 8;
    body[len++] = crc;
    unsigned used = frame_header, pos = 0;
    for (;;) {
        unsigned start = pos;
        while (pos < len && body[pos] != 255 && pos - start < 254)
            ++pos;
        unsigned span = pos - start;
        frame[used++] = 254 - span;
        memcpy(frame + used, body + start, span);
        used += span;
        if (span == 254)
            continue;
        if (pos == len)
            break;
        ++pos;
    }
    frame[0] = magic;
    frame[1] = reply_tag;
    frame[2] = used & 127;
    frame[3] = used >> 7;
    return used;
}

int main() {
    std::mt19937 rng(733);
    struct Scenario {
        const char *name;
        Command op;
        unsigned fast, slow;
        bool failed;
    };
    const Scenario cases[] = {
        {"info", Info, 0, 0, false},         {"imu", Imu, 0, 0, false},
        {"imu_error", Imu, 0, 0, true},      {"range2", Exchange, 2, 0, false},
        {"range4", Exchange, 4, 0, false},   {"range6", Exchange, 6, 0, false},
        {"range15", Exchange, 15, 0, false}, {"range6_extra9", Exchange, 6, 9, false}};
    puts("case,packets,body_bytes,min_wire,max_wire,short_rejected,wrong_seq_rejected,changed_rejected");
    for (auto c : cases) {
        unsigned length = reply::header;
        if (c.op == Exchange)
            length = reply::exchange_header + maximum * (4 + c.fast) +
                     (c.slow ? maximum * (4 + c.slow) : 0) + imu::payload_size;
        else if (!c.failed)
            length += c.op == Info ? info_size : imu::payload_size;
        unsigned lo = max_frame, hi = 0, shorts = 0, stale = 0, changed = 0;
        for (unsigned seq = 0; seq < 65536; seq++) {
            uint8_t body[max_frame] = {}, frame[max_frame], out[max_frame];
            body[0] = address;
            body[1] = c.op;
            body[2] = seq;
            body[3] = seq >> 8;
            body[reply::status] = c.failed ? result::invalid : result::ok;
            if (c.op == Imu && !c.failed)
                body[reply::flags] = include_imu;
            unsigned header = reply::header;
            if (c.op == Exchange) {
                body[reply::flags] = include_imu;
                body[reply::count] = maximum;
                body[reply::width] = c.fast;
                body[reply::updated] = 255;
                body[reply::updated + 1] = 127;
                if (c.slow) {
                    body[reply::slow] = 255;
                    body[reply::slow + 1] = 127;
                    body[reply::slow_width] = c.slow;
                }
                header = reply::exchange_header;
            }
            for (unsigned i = header; i < length; i++)
                body[i] = seq == 0 ? 0 : seq == 1 ? 255 : rng();
            unsigned n = response(frame, body, length);
            assert(!memchr(frame, 255, n));
            assert(decode(out, frame, n, c.op, seq) == length);
            assert(!memcmp(body, out, length));
            shorts += !decode(out, frame, n - 1, c.op, seq);
            stale += !decode(out, frame, n, c.op, seq + 1);
            frame[n - 1] ^= 1;
            changed += !decode(out, frame, n, c.op, seq);
            lo = std::min(lo, n);
            hi = std::max(hi, n);
        }
        assert(shorts == 65536 && stale == 65536 && changed == 65536);
        printf("%s,65536,%u,%u,%u,%u,%u,%u\n", c.name, length, lo, hi, shorts, stale, changed);
    }
}
