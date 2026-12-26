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
Bus::~Bus() {
  if (mark >= 0)
    close(mark);
  if (log >= 0)
    close(log);
  if (fd >= 0)
    close(fd);
}
bool Bus::stats(uint64_t *data) {
  return ioctl(fd, _IOR('P', 8, uint64_t[8]), data) == 0;
}
bool Bus::open_port() {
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
bool Bus::audit(char kind, const void *bytes, unsigned n) {
  uint8_t b[sizeof rx + 11];
  auto stamp = now();
  memcpy(b, &stamp, 8);
  b[8] = kind;
  b[9] = n;
  b[10] = n >> 8;
  memcpy(b + 11, bytes, n);
  return write(log, b, n + 11) == ssize_t(n + 11);
}
bool Bus::failure(const char *reason) {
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
  blocked = true;
  return false;
}
bool Bus::exchange(const uint8_t *tx, unsigned n, unsigned expected,
                   unsigned timeout) {
  if (blocked || !tx_allowed(tx, n))
    return false;
  got = 0;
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
bool Bus::complete() {
  uint64_t after[8];
  if (!stats(after) || memcmp(before + 2, after + 2, 4 * sizeof(uint64_t)))
    return failure("driver");
  if (!audit('R', rx, got) || ftruncate(mark, 0))
    return false;
  blocked = false;
  return true;
}
bool Bus::call(unsigned op, void *out, unsigned n, const void *in,
               unsigned size) {
  if (!command(op, size) || n > 116)
    return false;
  Packet pkt;
  uint8_t tx[max_wire + 1] = {};
  pkt.header(op, ++sequence);
  if (size)
    memcpy(pkt.data(), in, size);
  unsigned len = pkt.encode(tx + 1, request, size);
  if (!exchange(tx, len + 1, 11 + n,
                op == Begin   ? 4000
                : op >= Enter ? 500
                              : 60))
    return false;
  if (pkt.decode(rx, got, reply) != int(n) || pkt.op() != op ||
      pkt.seq() != sequence)
    return failure("PDB CRC/sequence");
  memcpy(out, pkt.data(), n);
  return complete();
}
bool Bus::read(const uint8_t *ids, unsigned num, unsigned addr, unsigned width,
               uint8_t *out) {
  if (!num || num > count || (num > 1 && (width != 4 && width != 15)) ||
      addr + width > 71 || !width)
    return false;
  uint8_t tx[24] = {0, 255, 255};
  auto p = tx + 3;
  p[0] = num == 1 ? *ids : 254;
  p[1] = num == 1 ? 4 : num + 4;
  p[2] = num == 1 ? 2 : 0x82;
  p[3] = addr;
  p[4] = width;
  if (num > 1)
    memcpy(p + 5, ids, num);
  uint8_t sum = 0;
  for (int i = 0; i <= p[1]; ++i)
    sum += p[i];
  p[p[1] + 1] = ~sum;
  if (!exchange(tx, p[1] + 5, num * (width + 6), 60))
    return false;
  for (unsigned i = 0; i < num; ++i) {
    auto r = rx + i * (width + 6);
    sum = 0;
    for (unsigned j = 2; j < width + 6; ++j)
      sum += r[j];
    if (sum != 255 || r[0] != 255 || r[1] != 255 || r[2] != ids[i] ||
        r[3] != width + 2 || r[4]) {
      fprintf(stderr, "id=%u offset=%u error=%u\n", ids[i], i * (width + 6),
              r[4]);
      return failure("servo checksum/ID/status");
    }
    memcpy(out + i * width, r + 5, width);
  }
  return complete();
}
bool Bus::inventory(const uint8_t *ids, uint8_t *regs) {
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
bool healthy(const Sample &s) {
  if (s.status || !(s.tick_us > 20 && s.tick_us < 24) ||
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
bool Bus::snapshot(Sample &s) {
  uint8_t b[116];
  if (!call(Snapshot, b, sizeof b))
    return false;
  s.fields<false>(b);
  if (healthy(s))
    return true;
  fprintf(stderr, "unhealthy status=%u age=%u/%u\n", s.status,
          s.snapshot_us - s.a.published_us, s.snapshot_us - s.f.published_us);
  return false;
}
} // namespace direct
