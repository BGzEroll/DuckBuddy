#include "../../../code/orangepi/io/pdb.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>
using namespace pdb;
using Bytes = std::vector<uint8_t>;
int main(int argc, char **argv) {
    assert(argc == 2);
    std::ifstream in(argv[1]);
    std::string line;
    std::vector<Bytes> frames;
    while (std::getline(in, line)) {
        if (line != "```text")
            continue;
        Bytes v;
        while (std::getline(in, line) && line != "```") {
            std::istringstream row(line);
            unsigned byte;
            while (row >> std::hex >> byte)
                v.push_back(byte);
        }
        frames.push_back(v);
    }
    assert(frames.size() == 2);
    uint8_t raw[56] = {6, 2, 255, 127, 3, 0, 15};
    uint16_t positions[] = {1100, 36, 4022, 247, 32, 22, 65, 35, 24, 23, 23, 47, 94, 61, 52};
    for (unsigned i = 0; i < maximum; ++i)
        raw[7 + i] = 100 - i;
    memcpy(raw + 22, positions, sizeof positions);
    uint8_t out[max_frame];
    auto n = encode(out, Exchange, 0x1234, raw, 52);
    assert(n == frames[0].size() && !memcmp(out, frames[0].data(), n));
    auto &v = frames[1];
    assert(decode(out, v.data(), v.size(), Exchange, 0x1234) == 308);
    assert(written_mask(out, 308) == 32767);
    assert(!decode(out, v.data(), v.size(), Imu, 0x1234));
    assert(!decode(out, v.data(), v.size(), Exchange, 0x1235));
    for (unsigned i = 0; i < v.size(); ++i) {
        assert(!decode(out, v.data(), i, Exchange, 0x1234));
        v[i] ^= 1;
        assert(!decode(out, v.data(), v.size(), Exchange, 0x1234));
        v[i] ^= 1;
    }
    // Replay the archived reply into Hardware::publish without opening a device.
    Link link{&v, [](void *ctx, const uint8_t *, unsigned, Command op, uint16_t, uint8_t *b) {
                  if (op == Info) {
                      memset(b, 0, 26);
                      b[19] = 15;
                      return 26u;
                  }
                  auto &f = *static_cast<Bytes *>(ctx);
                  return decode(b, f.data(), f.size(), op, 0x1234);
              }};
    Hardware hw(link);
    assert(hw.init(raw + 7, maximum));
    Cycle cycle;
    cycle.write_mask = 32767;
    cycle.update = Update::position;
    cycle.slow_mask = 3;
    for (unsigned i = 0; i < maximum; ++i)
        cycle.goals[i].position = positions[i] * rad_per_count;
    assert(hw.exchange(cycle));
    auto &s = hw.latest();
    assert(s.sequence == 502 && s.granted_us == 30933747 && s.slow_updated == 3);
    for (unsigned i = 0; i < maximum; ++i)
        assert(s.items[i].position_raw == positions[i]);
    assert(s.items[1].current_raw == -1 && s.axes.sequence == 30799 && s.fusion.sequence == 15399);
    assert(s.axes.ticks == 1416774 && s.fusion.ticks == 1416728);
    puts("Archived 64/316-byte pair and 632 corruption/truncation cases OK");
}
