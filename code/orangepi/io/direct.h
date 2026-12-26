#pragma once
#include "../../protocol/packet.h"
#include "../../protocol/snapshot.h"
#include "servo.h"
#include <cstdint>
namespace direct {
uint64_t now();

struct serial_bus {
  int fd = -1, mark = -1;
  bool blocked = false;
  uint16_t sequence = 0;
  uint64_t before[8]{}, finish = 0;
  unsigned requests = 0, timeouts = 0, checksum_errors = 0, frame_errors = 0,
           device_errors = 0;
  uint8_t rx[512]{};
  unsigned got = 0;
  ~serial_bus();
  bool open_port();
  bool enable_motion();
  bool ping(uint8_t id);
  bool send(const servo::frame &request_frame);
  int device_error = 0;
  unsigned recoveries = 0;
  uint16_t missing = 0;
  bool recover_read();
  bool call(unsigned op, void *out, unsigned n, const void *in = nullptr,
            unsigned size = 0);
  bool read(const uint8_t *ids, unsigned num, unsigned addr, unsigned width,
            uint8_t *out);
  bool inventory(const uint8_t *ids, uint8_t *regs);
  bool snapshot(imu_sample &s);
  bool stats(uint64_t *data);

private:
  bool exchange(const uint8_t *tx, unsigned n, unsigned expected,
                unsigned timeout_ms, bool is_read);
  bool complete();
  bool motion = false;
  bool timed_out = false, read_only = false;
  bool failure(const char *reason);
  bool timeout();
  int parse_servo(const uint8_t *data, unsigned id, unsigned width);
};
bool healthy(const imu_sample &s);
} // namespace direct
