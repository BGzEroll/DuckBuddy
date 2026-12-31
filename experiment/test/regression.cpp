#include "control.h"
#include "bus.h"
/** 用相同的虚拟寄存器和静态反馈复现原版中断后切回普通行程的跳变。 */
int main(int argc, char **argv)
{
    assert(argc == 2);
    policy::model net(argv[1]);
    motion::control ctl(net);
    mock::reset();
    auto r = robot_init(0);
    assert(r && robot_authorize(r) == robot_ok);
    const double q[] = {0, 7, -22, 66, 7, -135, -30, 0, 0, 0, 0, -7, 22, -66, -7};
    for(uint32_t i = 0; i < robot_axes; i++)
    {
        uint16_t code = std::lround(2048 - q[i] * 4096 / 360);
        auto reg = mock::regs[servo::ids[i]];
        reg[56] = code;
        reg[57] = code >> 8;
    }
    using motion::request;
    robot_sample sample{};
    robot_status status{};
    for(uint32_t i = 0; i < 25; i++)
    {
        assert(robot_read(r, &sample) == robot_ok);
    }
    assert(ctl.tick(r, sample, {request::take}) == robot_prefilled);
    for(auto cmd : {request::abort, request::resume})
    {
        assert(robot_read(r, &sample) == robot_ok);
        assert(ctl.tick(r, sample, {cmd}) == robot_sent && ctl.accepted);
        double last = status.sent[5] / policy::rad;
        robot_get_status(r, &status);
        double neck = status.sent[5] / policy::rad;
        printf("%s %.4f deg\n", ctl.name(), neck);
        if(cmd == request::resume)
        {
            printf("delta %.4f deg\n", neck - last);
            assert(neck - last > 80);
        }
    }
    assert(robot_shutdown(r) == robot_held);
}
