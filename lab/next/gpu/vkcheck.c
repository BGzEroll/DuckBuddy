#include "vkc.h"
int main(int argc, char **argv) {
    REQUIRE(argc == 2);
    setbuf(stdout, NULL);
    Compute c = {0};
    Storage v[2] = {0};
    const int bytes = 256 * 256 * 4;
    vk_start(&c);
    vk_shader(&c, "next/verify.spv");
    unsigned *m[2];
    for (int i = 0; i < 2; i++) {
        int fd = !strcmp(argv[1], "host")     ? -1
                 : !strcmp(argv[1], "export") ? -2
                                              : heap_fd(argv[1], bytes);
        vk_storage(&c, v + i, bytes, fd);
        m[i] = v[i].map;
        if (v[i].fd >= 0)
            m[i] = mmap(NULL, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, v[i].fd, 0);
        REQUIRE(m[i] != MAP_FAILED);
    }
    vk_record(&c, v, v + 1, 1024, 1, 1);
    for (unsigned t = 0; t < 3; t++) {
        if (v[0].fd >= 0)
            cpu_access(v[0].fd, DMA_BUF_SYNC_START);
        for (unsigned i = 0; i < bytes / 4; i++)
            m[0][i] = (t << 24) | i;
        if (v[0].fd >= 0)
            cpu_access(v[0].fd, DMA_BUF_SYNC_END);
        long start = stamp();
        vk_run(&c);
        long us = (stamp() - start) / 1000;
        if (v[1].fd >= 0)
            cpu_access(v[1].fd, DMA_BUF_SYNC_START);
        unsigned bad = 0;
        for (unsigned i = 0; i < bytes / 4; i++)
            bad += m[1][i] != ((((t << 24) | i) ^ 0x501201deu) + i);
        if (v[1].fd >= 0)
            cpu_access(v[1].fd, DMA_BUF_SYNC_END);
        printf("round=%d bad=%d elapsed_us=%ld\n", t, bad, us);
        REQUIRE(!bad);
    }
    vk_drop(&c, v);
    vk_drop(&c, v + 1);
    vk_end(&c);
}
