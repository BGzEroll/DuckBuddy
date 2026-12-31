#include "robot.h"
#include "bus.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <csignal>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#ifdef SIMULATED
#include "../test/bus.h"
#endif

namespace
{
    constexpr uint16_t hips = (1u << 1) | (1u << 11);
    constexpr double unit = 6.283185307179586 / 4096;
    struct record
    {
        robot_sample sample;
        robot_status state;
        uint64_t end;
        int32_t rc;
        uint32_t index;
    };
    static_assert(sizeof(record) == 1128);
    record data[300]{};
    // 两个不同带宽的平滑脉冲。第二个只用于留出验证。
    double excitation(uint32_t k)
    {
        if(k >= 20 && k <= 90)
        {
            return 24 * (1 - std::cos((k - 20) * 4096 * unit / 70));
        }
        if(k >= 110 && k <= 150)
        {
            return -12 * (1 - std::cos((k - 110) * 4096 * unit / 40));
        }
        return 0;
    }
} // namespace

/** 仅辨识双髋侧摆。明示启动一次，异常停发并保留会话，另行请求解除两轴扭矩。 */
int main()
{
#ifdef SIMULATED
    mock::reset();
    auto link = robot_init(0);
#else
    auto link = robot_init(1);
#endif
    if(!link || robot_authorize(link) != robot_ok)
    {
        return 1;
    }
    sockaddr_un addr{AF_UNIX, "holder.sock"};
    int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
    if(bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof addr))
    {
        return 2;
    }
    signal(SIGHUP, SIG_IGN);
    uint32_t count = 0, step = 0, falling = 0, down = 0;
    auto log = fdopen(3, "wb");
    if(!log)
    {
        return 3;
    }
    uint32_t saved = 0;
    bool running = false, quit = false;
    robot_status state{};
    double start[robot_axes]{};
    int32_t fault = 0;
    while(!quit)
    {
#ifdef SIMULATED
        if(!mock::begin())
        {
            break;
        }
#endif
        robot_sample s{};
        int32_t rc = robot_read(link, &s);
        if(running && rc == robot_ok)
        {
            auto g = s.imu.gravity, w = s.imu.gyro;
            double rate = w[1] * g[0] - w[0] * g[1];
            falling = g[2] > -.90 && rate > 0 && g[2] + .3 * rate > -.5 ? falling + 1 : 0;
            down = g[2] > -.5 ? down + 1 : 0;
            if(falling >= 3 || down >= 10)
            {
                rc = robot_denied;
            }
        }
        if(rc < 0)
        {
            fault = rc;
            running = false;
        }
        sockaddr_un from{};
        socklen_t len = sizeof from;
        char cmd[32]{};
        auto n = recvfrom(fd, cmd, sizeof cmd - 1, MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&from), &len);
        bool ok = !strcmp(cmd, "status");
        if(!strcmp(cmd, "stop"))
        {
            running = false;
            ok = true;
        }
        if(!strcmp(cmd, "release") && !running && !rc && !state.uncertain && !state.blocked)
        {
            rc = robot_set_torque(link, 0, nullptr);
            quit = ok = rc == robot_ok;
        }
        if(!strcmp(cmd, "probe") && !count && !fault && s.ready)
        {
            uint8_t gain[robot_axes]{};
            gain[1] = gain[11] = 8;
            rc = robot_set_torque(link, hips, gain);
            robot_get_status(link, &state);
            memcpy(start, state.sent, sizeof start);
            running = ok = rc == robot_ok;
            if(running)
            {
                rc = robot_prefilled;
            }
        }
        else if(running)
        {
            double goal[robot_axes];
            for(uint32_t j = 0; j < robot_axes; j++)
            {
                goal[j] = s.joints[j].position;
            }
            double x = excitation(step) * unit;
            goal[1] = start[1] + x;
            goal[11] = start[11] - x;
            rc = robot_write(link, s.tick, goal);
        }
        uint64_t end = bus::now();
        robot_get_status(link, &state);
        if(rc < 0)
        {
            fault = rc;
            running = false;
        }
        if((running || count || fault) && count < 300)
        {
            data[count++] = {s, state, end, rc, step};
            if(running && ++step == 181)
            {
                running = false;
            }
        }
        if(!running && count > saved && (saved == 0 || quit))
        {
            fwrite(data + saved, sizeof(record), count - saved, log);
            fflush(log);
            saved = count;
        }
        if(n > 0)
        {
            char out[320];
            int size =
                snprintf(out, sizeof out,
                         "%s ready=%u k=%u running=%d torque=%04x unknown=%04x fault=%d tick=%u "
                         "roll_axes=%.2f,%.2f mA=%.1f,%.1f g=%.3f,%.3f,%.3f",
                         ok ? "ok" : "denied", s.ready, step, running, state.torque, state.uncertain, fault,
                         s.tick, s.joints[1].position * 360 / (4096 * unit),
                         s.joints[11].position * 360 / (4096 * unit), s.joints[1].current_ma,
                         s.joints[11].current_ma, s.imu.gravity[0], s.imu.gravity[1], s.imu.gravity[2]);
            sendto(fd, out, size, MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&from), len);
        }
#ifdef SIMULATED
        for(uint8_t id = 10; id <= 24; id++)
        {
            if(id != 11 && id != 16)
            {
                assert(!mock::regs[id][40] && !mock::regs[id][42] && !mock::regs[id][50]);
            }
        }
        if(std::count(mock::calls.begin(), mock::calls.end(), 13142))
        {
            assert(mock::last.size() == 23 && mock::last[8] == 11 && mock::last[15] == 16);
        }
        printf("%u %d %u %u\n", step, rc, state.torque, count);
        fflush(stdout);
#endif
        if(fault && state.blocked)
        {
            usleep(20000);
        }
    }
    int32_t closed = robot_shutdown(link);
    unlink(addr.sun_path);
    fclose(log);
    return closed;
}
