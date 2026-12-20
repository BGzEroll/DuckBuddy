#include "vkc.h"
#include "overlay.h"
#include <linux/videodev2.h>
#include <sys/socket.h>
#include <sys/un.h>

enum { image_bytes = 1920 * 1080 * 3 / 2 };
static Compute vk;
static Storage out, input[VIDEO_MAX_FRAME];
static int n, sock, frames;
static struct depth snapshot;
static unsigned char *preview;
static const char path[] = "next/depth.sock";
int overlay_open(const int *fds, int count) {
    vk_start(&vk);
    vk_shader(&vk, "next/overlay.spv");
    for (n = 0; n < count; n++)
        vk_storage(&vk, input + n, image_bytes, fds[n]);
    int fd = heap_fd("system", 3133440);
    vk_storage(&vk, &out, image_bytes, fd);
    preview = mmap(NULL, image_bytes, PROT_READ, MAP_SHARED, fd, 0);
    REQUIRE(preview != MAP_FAILED);
    sock = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    struct sockaddr_un addr = {.sun_family = AF_UNIX};
    strcpy(addr.sun_path, path);
    unlink(path);
    CHECK(bind(sock, (struct sockaddr *)&addr, sizeof addr));
    memset(snapshot.luma, 16, sizeof snapshot.luma);
    return fd;
}
void compose(int index, const unsigned char *src, long t, FILE *log) {
    struct depth incoming;
    // 不丢掉比当前帧稍晚的样本，保留给下一帧。
    while (recv(sock, &incoming, sizeof incoming, MSG_PEEK) == sizeof incoming &&
           incoming.read_ns <= (uint64_t)t * 1000)
        REQUIRE(recv(sock, &snapshot, sizeof snapshot, 0) == sizeof snapshot);
    if (snapshot.seq)
        fprintf(log, "# sync frame=%d depth=%u age_us=%ld\n", frames + 1, snapshot.seq,
                t - (long)(snapshot.read_ns / 1000));
    memcpy(vk.push, snapshot.luma, 64);
    vk.record_push = 1;
    vk_record(&vk, &input[index], &out, 15, 405, 1);
    vk_run(&vk);
    if (++frames % 30 == 0) {
        cpu_access(out.fd, DMA_BUF_SYNC_START);
        int bad = 0;
        for (int y = 0; y < 1620; y += 5)
            for (int x = 0; x < 1920; x += 17) {
                int i = y * 1920 + x;
                unsigned expected = x < 256 && y < 256 ? snapshot.luma[y / 32 * 8 + x / 32]
                                    : x < 256 && y >= 1080 && y < 1208 ? 128
                                                                       : src[i];
                bad += preview[i] != expected;
            }
        cpu_access(out.fd, DMA_BUF_SYNC_END);
        fprintf(log, "# overlay frame=%d depth=%u age_us=%ld bad=%d\n", frames, snapshot.seq,
                snapshot.read_ns ? t - (long)(snapshot.read_ns / 1000) : -1L, bad);
        REQUIRE(!bad);
    }
}
static unsigned char saved[64];
void save_depth(void) { memcpy(saved, snapshot.luma, 64); }
int check_depth(FILE *log, const unsigned char *y, int stride) {
    int total = 0, peak = 0;
    for (int i = 0; i < 64; i++) {
        int diff = abs(saved[i] - y[(32 * (i / 8) + 16) * stride + 32 * (i % 8) + 16]);
        total += diff;
        if (diff > peak)
            peak = diff;
    }
    fprintf(log, "# decoded_grid_mae=%.4f peak=%d\n", total / 64., peak);
    return total <= 64 * 8;
}
void overlay_close(void) {
    for (int i = 0; i < n; i++)
        vk_drop(&vk, input + i);
    vk_drop(&vk, &out);
    vk_end(&vk);
    munmap(preview, image_bytes);
    close(out.fd);
    close(sock);
    unlink(path);
}
