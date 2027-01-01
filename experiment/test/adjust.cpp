#include "bus.h"

/** 回放实机第 19355 拍。单独下调颈部时，未选腿的实测角使可行区整体高于上一目标。 */
int main()
{
    mock::reset();
    auto s = robot_init();
    assert(s && robot_authorize(s) == robot_ok);
    auto place = [](uint32_t j, double deg)
    {
        uint16_t code = std::lround(2048 - deg * 4096 / 360);
        memcpy(mock::regs[servo::ids[j]] + 56, &code, 2);
    };
    place(5, -54.40);
    place(6, 39.55);
    robot_sample sample{};
    for(uint32_t k = 0; k < 25; k++)
    {
        assert(robot_read(s, &sample) == robot_ok);
    }
    uint8_t kp[robot_axes];
    std::fill_n(kp, robot_axes, 8);
    assert(robot_set_torque(s, 0x7dff, kp) == robot_ok);
    place(2, -21.45);
    place(3, 71.98);
    place(5, -61.875);
    place(6, 42.01);
    place(12, 26.46);
    place(13, -64.51);
    assert(robot_read(s, &sample) == robot_ok);
    robot_status state{};
    robot_get_status(s, &state);
    double q[robot_axes]{};
    q[5] = state.sent[5] - 2 * M_PI / 180;
    mock::calls.clear();
    int32_t rc = robot_adjust(s, sample.tick, 1 << 5, q);
    robot_get_status(s, &state);
    printf("rc %d sent %.3f writes %zu\n", rc, state.sent[5] * 180 / M_PI, mock::calls.size());
    assert(rc == robot_denied && mock::calls.empty());
    assert(robot_shutdown(s) == robot_held);
}
