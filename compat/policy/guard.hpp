#pragma once
#include "../../code/orangepi/io/uart.h"
#include <cerrno>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace shadow {
using namespace pdb;

// Compare the final DMA bytes, including operation, length, sequence and CRC.
// No generic register or write interface crosses this boundary.
struct Request {
    Command op;
    uint8_t args[exchange_prefix + maximum]{};
    unsigned length = 0;
    bool matches(const uint8_t *tx, unsigned n, Command cmd, uint16_t seq) const {
        uint8_t expected[max_request];
        return op == cmd && encode(expected, op, seq, args, length) == n && !memcmp(expected, tx, n);
    }
};

constexpr uint16_t all = 0x7fff;
struct Guard {
    Link wire{};
    const bool *rejected = nullptr;
    int mark = -1;
    uint8_t ids[maximum]{};
    uint8_t probe = 0;
    bool armed_reads = false;
    bool blocked = false;
    uint32_t requests = 0;
    ~Guard() {
        if (mark >= 0)
            close(mark);
    }

    // Selected only by the sole owner, before starting Periodic.
    Request expected(Command op, unsigned width, unsigned slow = 0) const {
        Request r{op};
        if (op == Read) {
            r.args[0] = probe;
            r.args[1] = width == 1 ? 40 : 0;
            r.args[2] = width;
            r.length = 3;
        } else if (op == Exchange) {
            r.args[0] = width;
            r.args[4] = slow;
            r.args[5] = slow >> 8;
            r.args[6] = maximum;
            memcpy(r.args + exchange_prefix, ids, maximum);
            r.length = sizeof r.args;
        }
        return r;
    }
    bool allow(const uint8_t *tx, unsigned n, Command op, uint16_t seq) const {
        auto exact = [&](unsigned width, unsigned slow = 0) {
            return expected(op, width, slow).matches(tx, n, op, seq);
        };
        switch (op) {
        case Info:
            return exact(0);
        case Read:
            return probe < 254 && probe != address && (exact(1) || (armed_reads && exact(71)));
        case Exchange:
            if (!armed_reads)
                return false;
            if (exact(15) || exact(6))
                return true;
            for (unsigned i = 0; i < maximum; i++)
                if (exact(6, (1u << i) | (1u << ((i + 1) % maximum))))
                    return true;
            return false;
        default:
            return false;
        }
    }
    bool valid(const uint8_t *tx, unsigned n, Command op, uint16_t seq, const uint8_t *b,
               unsigned size) {
        if (size < reply::header || b[0] != address || b[1] != op || (b[2] | b[3] << 8) != seq)
            return false;
        auto word = [&](int offset) { return b[offset] | b[offset + 1] << 8; };
        if (b[4]) {
            return (b[4] == 1 || (b[4] >= 3 && b[4] <= 10)) && !word(14) && !b[16] && !b[17] &&
                   !b[18] &&
                   (op == Exchange ? size == 24 && !word(19) && !word(21) && !b[23] : size == 19);
        }
        if (b[5])
            return false;
        if (op == Info)
            return size == 26 && !word(14) && !b[16] && !b[17] && !b[18];
        if (op == Read)
            return word(14) == 1 && b[16] == 1 && !b[18] && size == 24u + b[17] && b[19] == probe &&
                   expected(Read, b[17]).matches(tx, n, op, seq);
        if (size < 24)
            return false;
        unsigned w = b[17], mask = word(21);
        return b[16] == maximum && word(14) == all && b[18] == include_imu && !word(19) &&
               b[23] == (mask ? 9 : 0) &&
               size == 24 + maximum * (4 + w) + 13 * __builtin_popcount(mask) + imu::payload_size &&
               expected(Exchange, w, mask).matches(tx, n, op, seq);
    }
    static unsigned transfer(void *self, const uint8_t *tx, unsigned n, Command op, uint16_t seq,
                             uint8_t *b) {
        auto &g = *static_cast<Guard *>(self);
        if (g.blocked || !g.allow(tx, n, op, seq) || ftruncate(g.mark, 1))
            return 0;
        g.blocked = true;
        ++g.requests;
        auto size = g.wire.transfer(g.wire.context, tx, n, op, seq, b);
        if (!size && g.rejected && *g.rejected && !ftruncate(g.mark, 0)) {
            g.blocked = false;
            return 0; // stop this session; no request was submitted
        }
        if (!g.valid(tx, n, op, seq, b, size) || ftruncate(g.mark, 0)) {
            fprintf(stderr, "handover unknown: op=%u seq=%u bytes=%u request=%u\n", unsigned(op),
                    unsigned(seq), size, g.requests);
            return 0;
        }
        g.blocked = false;
        return size;
    }
    Link link() { return {this, transfer}; }
};

struct Session {
    Uart port;
    Guard guard;
    Hardware hw{guard.link()};
    uint64_t before[4]{};
    ~Session() {
        uint64_t after[4];
        if (guard.blocked && port.counters(after))
            fprintf(stderr, "UART delta irq=%" PRIu64 " overruns=%" PRIu64 " line_errors=%" PRIu64 "\n",
                    after[1] - before[1], after[2] - before[2], after[3] - before[3]);
    }
    int open_device(const char *device, const char *marker, const char *legacy = nullptr) {
        if (!port.open_port(device))
            return -errno;
        struct stat st{};
        if (legacy && (stat(legacy, &st) == 0 ? st.st_size != 0 : errno != ENOENT))
            return 255;
        port.counters(before);
        guard.wire = port.link();
        guard.rejected = &port.rejected;
        guard.mark = open(marker, O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
        if (guard.mark < 0)
            return -errno;
        if (lseek(guard.mark, 0, SEEK_END) != 0)
            return 255;
        InfoData info;
        if (!hw.info(info))
            return hw.result;
        if (info.capacity != maximum || info.max_reply != max_frame || info.baud != 1000000)
            return -EPROTO;
        return 0;
    }
    int open_board() {
        const char *marker = "/dev/shm/duck-policy.transaction";
        const char *legacy = "/run/duck-gateway/transaction";
        const char *paths[] = {marker, legacy};
        struct stat st{};
        for (auto path : paths)
            if (stat(path, &st) == 0 ? st.st_size != 0 : errno != ENOENT)
                return 255;
        return open_device("/dev/pdb-uart7", marker, legacy);
    }
    int read(uint8_t id, unsigned width, uint8_t *out) {
        guard.probe = id;
        auto req = guard.expected(Read, width);
        unsigned n;
        auto b = hw.access(Read, req.args, req.length, n);
        if (!b)
            return hw.result;
        memcpy(out, b + 24, width);
        return 0;
    }
    // A servo timeout is expected ONLY for unused IDs. Require a valid PDB
    // completion even there. A powered servo stops discovery immediately.
    int discover() {
        unsigned count = 0;
        for (unsigned id = 0; id < 254; id++) {
            if (id == address)
                continue;
            uint8_t torque = 255;
            int rc = read(id, 1, &torque);
            if (rc == result::timeout)
                continue;
            if (rc)
                return rc;
            if (torque) {
                fprintf(stderr, "STOP: servo %u torque=%u\n", id, torque);
                return result::powered;
            }
            if (count == maximum)
                return -E2BIG;
            guard.ids[count++] = id;
        }
        if (count != maximum)
            return -ENODEV;
        guard.armed_reads = true;
        return 0;
    }
};
} // namespace shadow
