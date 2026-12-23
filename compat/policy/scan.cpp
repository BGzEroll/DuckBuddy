#include "guard.hpp"
#include <cstdio>
int main() {
    shadow::Session s;
    int rc = s.open_board();
    if (!rc)
        rc = s.discover();
    if (rc) {
        fprintf(stderr, "STOP rc=%d probe=%u device_error=%u\n", rc, s.guard.probe, s.hw.device_error);
        return 1;
    }
    printf("INFO 15 1418 1000000\n");
    for (auto id : s.guard.ids)
        printf("id=%u torque=0\n", id);
}
