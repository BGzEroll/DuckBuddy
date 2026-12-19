#include "loader.h"
#include <sys/mman.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
namespace rt {
bool Loader::begin() {
    fd = open("/dev/pdb-e902", O_RDWR | O_CLOEXEC);
    if (fd < 0) return false;
    auto p = mmap(nullptr, 8192, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (p == MAP_FAILED) return false;
    mail = static_cast<volatile Mail *>(p);
    return mail->ready == 0xe902 && !mail->fault && ping();
}
Loader::~Loader() {
    if (mail) munmap(const_cast<Mail *>(mail), 8192);
    if (fd >= 0) close(fd);
}
bool Loader::signal(void *self, u32 mode) {
    auto &l = *static_cast<Loader *>(self);
    auto &m = *l.mail;
    u32 id = m.request + 1;
    m.mode = mode;
    put(m.request, id);
    if (write(l.fd, &id, 4) != 4) return false;
    pollfd p{l.fd, POLLIN, 0};
    u32 irq;
    do {
        if (poll(&p, 1, 80) != 1 || read(l.fd, &irq, 4) != 4) return false;
    } while (get(m.done) != id);
    return !m.fault;
}
unsigned Loader::transfer(void *self, const uint8_t *src, unsigned n, pdb::Command op, uint16_t seq,
                          uint8_t *out) {
    auto &m = *static_cast<Loader *>(self)->mail;
    copy_out(m.tx, src, n);
    m.size = n;
    m.op = op;
    m.seq = seq;
    if (!signal(self, once) || m.length > pdb::max_frame) return 0;
    unsigned size = m.length;
    for (unsigned i = 0; i < size; i += 4) {
        u32 v = m.rx[i / 4];
        for (unsigned j = 0; j < 4 && i + j < size; ++j) out[i + j] = v >> (8 * j);
    }
    return size;
}
} // namespace rt
