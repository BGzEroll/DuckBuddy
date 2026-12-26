#include "direct.h"
#include "../driver/allow.h"
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <fcntl.h>
#include <initializer_list>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

namespace direct {
uint64_t now() {
  timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec * 1000000000ull + t.tv_nsec;
}
serial_bus::~serial_bus() {
  if (mark >= 0)
    close(mark);
  if (log >= 0)
    close(log);
  if (fd >= 0)
    close(fd);
}
bool serial_bus::stats(uint64_t *data) {
  return ioctl(fd, _IOR('P', 8, uint64_t[8]), data) == 0;
}
bool serial_bus::open_port() {
  struct stat st;
  for (auto p :
       {"/run/duck-gateway/transaction", "/dev/shm/duck-policy.transaction"})
    if (stat(p, &st) == 0 ? st.st_size != 0 : errno != ENOENT)
      return false;
  if (!access("/run/duckbuddy-enable-motion", F_OK))
    return false;
  fd = open("/dev/pdb-uart7", O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0 || flock(fd, LOCK_EX | LOCK_NB) || !stats(before))
    return false;
  mark = open("/dev/shm/duck-policy.transaction",
              O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
  if (mark < 0 || lseek(mark, 0, SEEK_END) != 0)
    return false;
  char path[96];
  snprintf(path, sizeof path, "/tmp/pdb-%llu.wire", (unsigned long long)now());
  log = open(path, O_EXCL | O_WRONLY | O_CREAT | O_CLOEXEC, 0600);
  if (log < 0)
    return false;
  fprintf(stderr, "audit %s\n", path);
  finish = now();
  return audit('S', before, sizeof before);
}
bool serial_bus::audit(char kind, const void *bytes, unsigned n) {
  uint8_t b[sizeof rx + 11];
  auto stamp = now();
  memcpy(b, &stamp, 8);
  b[8] = kind;
  b[9] = n;
  b[10] = n >> 8;
  memcpy(b + 11, bytes, n);
  return write(log, b, n + 11) == ssize_t(n + 11);
}
bool serial_bus::failure(const char *reason) {
  uint64_t after[8]{};
  stats(after);
  audit('F', rx, got);
  audit('S', after, sizeof after);
  fprintf(stderr,
          "STOP %s request=%u rx=%u OE=%llu line=%llu dropped=%llu dma=%llu\n",
          reason, requests, got, (unsigned long long)(after[2] - before[2]),
          (unsigned long long)(after[3] - before[3]),
          (unsigned long long)(after[4] - before[4]),
          (unsigned long long)(after[5] - before[5]));
  timed_out = !strcmp(reason, "timeout");
  blocked = true;
  return false;
}
bool serial_bus::exchange(const uint8_t *tx, unsigned n, unsigned expected,
                          unsigned timeout) {
  if (blocked || !tx_allowed(tx, n))
    return false;
  got = 0;
  timed_out = false;
  read_only = tx[1] == 255;
  if (!read_only) {
    packet pkt;
    read_only = pkt.from_host(tx, n) == 0 && pkt.op() < pdb_enter;
  }
  while (now() - finish < 110000) {
  }
  pollfd event{fd, POLLIN, 0};
  if (ftruncate(mark, 1))
    return false;
  blocked = true;
  if (poll(&event, 1, 0) != 0)
    return failure("residue");
  if (!audit('T', tx, n))
    return false;
  ++requests;
  uint64_t end = now() + timeout * 1000000ull;
  if (write(fd, tx, n) != ssize_t(n))
    return failure("submit");
  while (got < expected) {
    int64_t left = end - now();
    if (left <= 0)
      return failure("timeout");
    int rc = poll(&event, 1, (left + 999999) / 1000000);
    if (rc < 0 && errno == EINTR)
      continue;
    if (rc <= 0 || event.revents != POLLIN)
      return failure(rc ? "poll" : "timeout");
    auto r = ::read(fd, rx + got, sizeof rx - got);
    if (r < 0 && (errno == EAGAIN || errno == EINTR))
      continue;
    if (r <= 0)
      return failure("read");
    got += r;
  }
  finish = now();
  if (got != expected)
    return failure("length");
  return true;
}
bool serial_bus::complete() {
  uint64_t after[8];
  if (!stats(after) || memcmp(before + 2, after + 2, 4 * sizeof(uint64_t)))
    return failure("driver");
  if (!audit('R', rx, got) || ftruncate(mark, 0))
    return false;
  blocked = false;
  return true;
}
bool serial_bus::call(unsigned op, void *out, unsigned n, const void *in,
                      unsigned size) {
  if (!pdb_command(op, size) || n > snapshot_size)
    return false;
  packet pkt;
  uint8_t tx[max_wire + 1] = {};
  pkt.header(op, ++sequence);
  if (size)
    memcpy(pkt.data(), in, size);
  unsigned len = pkt.encode(tx + 1, request, size);
  if (!exchange(tx, len + 1, 11 + n,
                op == pdb_begin   ? 4000
                : op >= pdb_enter ? 500
                                  : 60))
    return false;
  if (pkt.decode(rx, got, reply) != int(n) || pkt.op() != op ||
      pkt.seq() != sequence)
    return failure("PDB CRC/sequence");
  memcpy(out, pkt.data(), n);
  return complete();
}
bool serial_bus::recover_read() {
  if (!blocked || !read_only || !timed_out || got)
    return false;
  // Only the sole owner can request recovery. New TX restricted to the
  // independent, sequenced device check until that reply has been verified.
  usleep(20000);
  uint64_t data[8];
  if (ioctl(fd, _IO('P', 9)) || !stats(data) || data[3] != before[3] ||
      data[5] != before[5])
    return false;
  memcpy(before, data, sizeof before);
  if (!audit('B', data, sizeof data))
    return false;
  blocked = false;
  uint32_t info[9];
  if (!call(pdb_device, info, sizeof info) || info[0] != 1 ||
      info[6] != PDB_MARK) {
    (void)ftruncate(mark, 1);
    blocked = true;
    return false;
  }
  ++recoveries;
  return true;
}
bool serial_bus::ping(uint8_t id) {
  servo::frame f;
  if (!f.ping(id) || !exchange(f.bytes, f.size, 6, 60))
    return false;
  device_error = servo::parse(rx, got, id, 0);
  if (device_error < 0)
    return failure("ping status");
  return complete() && !device_error;
}
bool serial_bus::send(const servo::frame &f) {
  // The final physical exit rejects all actuator writes in this build.
  if (f.size < 7 || f.bytes[5] == servo::read_op ||
      f.bytes[5] == servo::ping_op || f.bytes[5] == servo::sync_read_op)
    return false;
  if (!exchange(f.bytes, f.size, 6, 60))
    return false;
  device_error = servo::parse(rx, got, f.bytes[3], 0);
  return device_error >= 0 && complete() && !device_error;
}
bool serial_bus::read(const uint8_t *ids, unsigned num, unsigned addr,
                      unsigned width, uint8_t *out) {
  if (!num || num > count || addr > 70 || width > 71 - addr || !width ||
      num * (width + 6) > sizeof rx)
    return false;
  servo::frame f;
  if (!(num == 1 ? f.read(*ids, addr, width)
                 : f.sync_read(ids, num, addr, width)))
    return false;
  missing = (1u << num) - 1;
  bool received = exchange(f.bytes, f.size, num * (width + 6), 60);
  for (unsigned i = 0; i < num && (i + 1) * (width + 6) <= got; i++) {
    auto r = rx + i * (width + 6);
    device_error = servo::parse(r, width + 6, ids[i], width);
    if (device_error) {
      if (received)
        return failure("servo checksum/ID/status");
      break;
    }
    missing &= ~(1u << i);
    memcpy(out + i * width, r + 5, width);
  }
  return received && !missing && complete();
}
bool serial_bus::inventory(const uint8_t *ids, uint8_t *regs) {
  for (unsigned i = 0; i < count; ++i) {
    uint8_t torque;
    if (memchr(ids, ids[i], i) || !read(ids + i, 1, 40, 1, &torque) || torque)
      return false;
  }
  for (unsigned i = 0; i < count; ++i) {
    auto r = regs + i * 71;
    if (!read(ids + i, 1, 0, 71, r) || r[0] != 3 || r[1] != 46 || r[3] != 10 ||
        r[4] != 31 || r[5] != ids[i] || r[6] != 1 || memchr(ids, r[7], count) ||
        r[40] || r[55] != 1 || r[64] || r[65])
      return false;
  }
  return true;
}
bool healthy(const imu_sample &s) {
  if (s.status != healthy_status || !(s.tick_us > 20 && s.tick_us < 24) ||
      s.snapshot_us - s.a.published_us > 3000 ||
      s.snapshot_us - s.f.published_us > 6000 ||
      !(s.a.dt_s > 0 && s.a.dt_s < .01 && s.f.dt_s > 0 && s.f.dt_s < .01))
    return false;
  for (auto v : {s.a.accel, s.a.gyro, s.f.gravity, s.f.bias})
    if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
      return false;
  auto q = s.f.q;
  return std::abs(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z - 1.f) < .001f;
}
bool serial_bus::snapshot(imu_sample &s) {
  uint8_t b[snapshot_size];
  if (!call(pdb_snapshot, b, sizeof b))
    return false;
  s.fields<false>(b);
  if (healthy(s))
    return true;
  fprintf(stderr, "unhealthy status=%u age=%u/%u\n", s.status,
          s.snapshot_us - s.a.published_us, s.snapshot_us - s.f.published_us);
  return false;
}
} // namespace direct
