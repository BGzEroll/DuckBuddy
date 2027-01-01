#include "bus.h"

/** 自然下垂不改变普通标定行程。核对首个实际下发码、方向、增益和未选轴。 */
int main()
{
    constexpr uint16_t neck = 1u << 5;
    for(uint16_t code : {3700, 3701, 1416})
    {
        mock::reset();
        auto session = robot_init();
        assert(session && robot_authorize(session) == robot_ok);
        memcpy(mock::regs[20] + 56, &code, 2);
        robot_sample sample{};
        for(uint32_t i = 0; i < 25; ++i)
        {
            assert(robot_read(session, &sample) == robot_ok);
        }
        uint8_t gain[robot_axes]{};
        gain[5] = 3;
        assert(robot_set_torque(session, 0x7dff, gain) == robot_denied);
        mock::calls.clear();
        auto rc = robot_set_torque(session, neck, gain);
        if(code != 3700)
        {
            assert(rc == robot_denied && mock::calls.empty());
            assert(robot_shutdown(session) == robot_ok);
            continue;
        }
        assert(rc == robot_ok && mock::last.size() == 16 && mock::last[8] == 20);
        assert(mock::regs[20][50] == 3 && mock::regs[20][40] == 1);
        assert((mock::last[9] + 256 * mock::last[10]) == 3687);
        assert(robot_read(session, &sample) == robot_ok);
        double target[robot_axes]{};
        target[5] = (2048 - 3653) * M_PI / 2048;
        assert(robot_adjust(session, sample.tick, neck, target) == robot_sent);
        assert((mock::last[9] + 256 * mock::last[10]) == 3653);
        assert(robot_shutdown(session) == robot_held);
    }
}
