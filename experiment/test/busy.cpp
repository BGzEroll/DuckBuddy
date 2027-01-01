#include "bus.h"

/** 实体驱动 EBUSY 发生于 DMA 提交前。仅已知的读取拒绝可在原会话恢复。 */
int main()
{
    for(int32_t test = 0; test < 5; test++)
    {
        mock::reset();
        auto s = robot_init();
        assert(s && robot_authorize(s) == robot_ok);
        robot_sample sample{};
        for(uint32_t k = 0; k < 25; k++)
        {
            assert(robot_read(s, &sample) == 0);
        }
        uint8_t gain[15];
        std::fill_n(gain, 15, 3);
        assert(robot_set_torque(s, 0x7dff, gain) == robot_ok);
        if(test == 2)
        {
            assert(robot_read(s, &sample) == robot_ok);
        }
        mock::calls.clear();
        mock::submit_error = test >= 3 ? 0 : test == 1 ? EIO : EBUSY;
        mock::damage = test >= 3 ? test - 2 : 0;
        double target[15]{};
        int32_t rc = test == 2 ? robot_write(s, sample.tick, target) : robot_read(s, &sample);
        if(mock::damage)
        {
            assert(mock::calls == std::vector<int32_t>{13056});
            mock::damage = 0;
            mock::calls.clear();
        }
        assert(rc == robot_unknown && mock::mark && mock::calls.empty());
        assert(robot_read(s, &sample) == robot_unknown && mock::calls.empty());
        mock::time_ns += 100000000;
        if(test == 0 || test == 3)
        {
            assert(robot_recover_read(s) == robot_ok);
            assert(mock::calls == std::vector<int32_t>{501} && !mock::mark);
            assert(robot_read(s, &sample) == robot_ok);
            robot_status status{};
            robot_get_status(s, &status);
            assert(status.torque == 0x7dff && status.recoveries == 1 && !status.blocked);
            assert(robot_shutdown(s) == robot_held);
        }
        else
        {
            assert(robot_recover_read(s) == robot_error && mock::mark && mock::calls.empty());
            assert(robot_shutdown(s) == robot_unknown);
        }
    }
}
