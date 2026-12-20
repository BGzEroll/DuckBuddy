#include "vl53l5cx_api.h"
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "next/gpu/overlay.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>
extern int tof_probe_id(const char *, uint8_t, uint8_t *, uint8_t *);
static long now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
}
#define CHECK(call)                                                                                     \
    do {                                                                                                \
        int rc = (call);                                                                                \
        if (rc) {                                                                                       \
            fprintf(stderr, "%s: %d\n", #call, rc);                                                     \
            return 1;                                                                                   \
        }                                                                                               \
    } while (0)
int main(int argc, char **argv) {
    if (argc != 5 && argc != 6)
        return 2;
    int zones = atoi(argv[1]), hz = atoi(argv[2]), mode = atoi(argv[3]), count = atoi(argv[4]);
    struct sockaddr_un addr = {.sun_family = AF_UNIX, .sun_path = "next/depth.sock"};
    int out = argc == 6 && zones == 64 ? socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0) : -1;
    const char *bus = "/dev/i2c-2";
    uint8_t id, rev, ready;
    CHECK(tof_probe_id(bus, 0x29, &id, &rev));
    printf("# ID=%02x revision=%02x zones=%d hz=%d mode=%d\n", id, rev, zones, hz, mode);
    if (id != 0xf0 || rev != 2)
        return 1;
    VL53L5CX_Configuration dev = {0};
    VL53L5CX_ResultsData data;
    dev.platform.address = 0x52;
    dev.platform.fd = open(bus, O_RDWR);
    long start = now();
    CHECK(vl53l5cx_init(&dev));
    printf("# init_ns=%ld\n", now() - start);
    CHECK(vl53l5cx_set_resolution(&dev, zones));
    CHECK(vl53l5cx_set_ranging_frequency_hz(&dev, hz));
    CHECK(vl53l5cx_set_ranging_mode(&dev, mode));
    CHECK(vl53l5cx_start_ranging(&dev));
    printf("ready_ns,read_ns,seq");
    for (int j = 0; j < zones; j++)
        printf(",mm%d,status%d", j, j);
    puts("");
    for (int i = 0; i < count; i++) {
        start = now();
        do {
            CHECK(vl53l5cx_check_data_ready(&dev, &ready));
            if (!ready)
                usleep(500);
            if (now() - start > 1000000000L) {
                vl53l5cx_stop_ranging(&dev);
                return 2;
            }
        } while (!ready);
        long t = now();
        CHECK(vl53l5cx_get_ranging_data(&dev, &data));
        long finish = now();
        if (out >= 0) {
            struct depth d = {.read_ns = finish, .seq = i + 1};
            for (int k = 0; k < 64; k++) {
                int mm = data.distance_mm[k], st = data.target_status[k];
                d.luma[k] = st == 5 && mm > 0 ? 235 - (mm > 1000 ? 200 : mm / 5) : 16;
            }
            sendto(out, &d, sizeof d, 0, (struct sockaddr *)&addr, sizeof addr);
        }
        printf("%ld,%ld,%d", t, finish - t, dev.streamcount);
        for (int j = 0; j < zones; j++)
            printf(",%d,%d", data.distance_mm[j], data.target_status[j]);
        puts("");
    }
    CHECK(vl53l5cx_stop_ranging(&dev));
    close(dev.platform.fd);
}
