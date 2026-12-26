#pragma once
#include "../../protocol/direct.h"
#include "../../protocol/snapshot.h"
#include "servo.h"
#include <cstdint>
namespace direct {
uint64_t now();

struct Bus {
  int fd = -1, mark = -1, log = -1;
  bool blocked = false;
  uint16_t sequence = 0;
  uint64_t before[8]{}, finish = 0;
  unsigned requests = 0;
  uint8_t rx[512]{};
  unsigned got = 0;
  ~Bus();
  bool open_port();
  bool ping(uint8_t id);
  bool send(const servo::Frame &frame);
  int device_error = 0;
  unsigned recoveries = 0;
  uint16_t missing = 0;
  bool recover_read();
  bool call(unsigned op, void *out, unsigned n, const void *in = nullptr,
            unsigned size = 0);
  bool read(const uint8_t *ids, unsigned num, unsigned addr, unsigned width,
            uint8_t *out);
  bool inventory(const uint8_t *ids, uint8_t *regs);
  bool snapshot(Sample &s);
  bool stats(uint64_t *data);

private:
  friend class Periodic;
  bool exchange(const uint8_t *tx, unsigned n, unsigned expected,
                unsigned timeout);
  bool complete();
  bool timed_out = false, read_only = false;
  bool failure(const char *reason);
  bool audit(char kind, const void *bytes, unsigned n);
};
bool healthy(const Sample &s);
} // namespace direct
