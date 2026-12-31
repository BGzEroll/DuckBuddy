#include "servo.h"
#include <cstdio>
#include <cstring>
#ifdef SIMULATED
#include "test/bus.h"
#endif

// 独立人工交接程序。只链接 bus 和 servo，不与控制器的 robot_session 共存。
struct robot_session
{
    bus::port port;
    robot_status status{};
    servo::drive motors{port, status};

    /** 人已明确承托整机并接手。原会话退出后，只解除已确认扭矩的轴。 */
    int32_t release()
    {
        if(!port.open_port())
        {
            return 1;
        }
        for(uint32_t j = 0; j < robot_axes; j++)
        {
            uint8_t r[71];
            if(!port.read(servo::ids + j, 1, 0, 71, r) || r[5] != servo::ids[j] || r[40] != (j != 9))
            {
                return 2;
            }
        }
        status.torque = 0x7dff;
        uint8_t regs[71 * robot_axes];
        if(!port.enable_motion() || !motors.release(status.torque) || !port.inventory(servo::ids, regs))
        {
            return 3;
        }
        for(uint32_t j = 0; j < robot_axes; j++)
        {
            printf("%u=%u ", servo::ids[j], regs[j * 71 + 40]);
        }
        puts("");
        return 0;
    }
};

int main(int argc, char **argv)
{
    if(argc != 2 || strcmp(argv[1], "person-supports-whole-robot"))
    {
        return 1;
    }
#ifdef SIMULATED
    mock::reset();
    for(uint8_t id = 10; id < 24; ++id)
    {
        mock::regs[id][40] = 1;
    }
#endif
    robot_session human;
    auto rc = human.release();
#ifdef SIMULATED
    assert(std::count(mock::calls.begin(), mock::calls.end(), 13140) == 1);
    assert(std::count(mock::calls.begin(), mock::calls.end(), 13142) == 0);
    assert(std::count(mock::calls.begin(), mock::calls.end(), 13150) == 0);
#endif
    return rc;
}
