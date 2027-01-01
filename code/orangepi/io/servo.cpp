#include "servo.h"
#include "../driver/allow.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
namespace
{
    using namespace servo;
    constexpr double pi = 3.14159265358979323846;
    constexpr double ma_per_count = 0.65;
    constexpr double velocity_unit = 0.732 * 2 * pi / 60;
    constexpr uint16_t speed = 250;
    constexpr uint16_t limit = hd1910_max_current_counts;
    // 本机零位架校准已写入舵机。按关节顺序列出正、负极限的原始读数。
    constexpr uint16_t travel[count][2] = {
        {951, 2265},  // left_hip_yaw
        {1774, 2326}, // left_hip_roll
        {1120, 3090}, // left_hip_pitch
        {1125, 3186}, // left_knee
        {1199, 2895}, // left_ankle
        {1418, 3687}, // neck_pitch
        {973, 3007},  // head_pitch
        {284, 3785},  // head_yaw
        {1867, 2174}, // head_roll
        {1656, 2048}, // mouth
        {1656, 3127}, // right_hip_yaw
        {1735, 2309}, // right_hip_roll
        {1104, 3002}, // right_hip_pitch
        {927, 3049},  // right_knee
        {1280, 2885}, // right_ankle
    };
    double angle(int32_t raw)
    {
        return (2048 - raw) * 2.0 * pi / 4096;
    }
    uint16_t position(double rad)
    {
        return std::clamp(std::lround(2048 - rad * 4096 / (2 * pi)), 0L, 4095L);
    }
    inline bool unicast(uint32_t id)
    {
        return id < 254 && id != 200;
    }
    int32_t magnitude(uint32_t value, uint32_t bit = 32768)
    {
        return value & bit ? -int32_t(value & (bit - 1)) : int32_t(value & (bit - 1));
    }
    inline uint32_t value(const uint8_t *p)
    {
        return p[0] | p[1] << 8;
    }
    inline uint8_t checksum(const uint8_t *p, uint32_t n)
    {
        uint32_t sum = 0;
        while(n--)
        {
            sum += *p++;
        }
        return ~sum;
    }

    bool list(const uint8_t *ids, uint32_t n)
    {
        if(!n || n > count)
        {
            return false;
        }
        for(uint32_t i = 0; i < n; i++)
        {
            if(!unicast(ids[i]) || memchr(ids, ids[i], i))
            {
                return false;
            }
        }
        return true;
    }

    bool decode(const uint8_t *r, robot_joint &j)
    {
        int32_t p = magnitude(value(r));
        if(p < 0 || p > 4095 || (value(r + 4) & ~2047) || !r[6] || r[8] || r[9])
        {
            return false;
        }
        j.position = angle(p);
        j.velocity = -double(magnitude(value(r + 2))) * velocity_unit;
        j.load = magnitude(value(r + 4), 1024);
        j.volts = r[6] * 0.1;
        j.temperature = r[7];
        j.moving = r[10];
        j.target = angle(magnitude(value(r + 11)));
        j.current_ma = magnitude(value(r + 13)) * ma_per_count;
        return true;
    }
} // namespace
namespace servo
{
    const uint8_t ids[count] = {10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 15, 16, 17, 18, 19};
    /** 检查状态包长度、ID 与校验，返回原始设备错误字。 */
    int32_t parse(const uint8_t *r, uint32_t n, uint32_t id, uint32_t width)
    {
        if(n != 6 + width || r[0] != 255 || r[1] != 255 || r[2] != id || r[3] != width + 2)
        {
            return bad_frame;
        }
        if(r[n - 1] != checksum(r + 2, n - 3))
        {
            return bad_checksum;
        }
        return r[4];
    }

    /** 编码寄存器读取。 */
    bool frame::read(uint8_t id, uint8_t address, uint8_t n)
    {
        size = 0;
        if(!n || n > 253 || n + address > 256)
        {
            return false;
        }
        bytes[6] = address;
        bytes[7] = n;
        return build(id, read_op, 2);
    }
    /** 编码单播 RAM 写入。 */
    bool frame::write(uint8_t id, uint8_t address, const uint8_t *data, uint32_t n)
    {
        size = 0;
        if(!n || n > 252 || n + address > 256)
        {
            return false;
        }
        bytes[6] = address;
        memcpy(bytes + 7, data, n);
        return build(id, write_op, n + 1);
    }
    /** 编码按列表顺序返回的同步读取。 */
    bool frame::sync_read(const uint8_t *ids, uint32_t n, uint32_t address, uint32_t width)
    {
        size = 0;
        if(!list(ids, n) || !width || width > 253 || address > 256 - width)
        {
            return false;
        }
        bytes[6] = address;
        bytes[7] = width;
        memcpy(bytes + 8, ids, n);
        return build(254, sync_read_op, n + 2);
    }
    /** 编码同步写入，每轴显式携带 ID。 */
    bool frame::sync_write(const uint8_t *ids, uint32_t n, uint32_t address, uint32_t width,
                           const uint8_t *data)
    {
        size = 0;
        if(!list(ids, n) || !width || width > 250 || address > 256 - width || n * (width + 1) > 251)
        {
            return false;
        }
        bytes[6] = address;
        bytes[7] = width;
        uint32_t pos = 8;
        for(uint32_t i = 0; i < n; i++)
        {
            bytes[pos++] = ids[i];
            memcpy(bytes + pos, data + i * width, width);
            pos += width;
        }
        return build(254, sync_write_op, pos - 6);
    }
    /** 填入包头、长度与校验。 */
    bool frame::build(uint8_t id, instruction op, uint32_t n)
    {
        size = 0;
        if(n > 253 || (id == 254 ? op != sync_read_op && op != sync_write_op : !unicast(id)))
        {
            return false;
        }
        bytes[3] = id;
        bytes[4] = n + 2;
        bytes[5] = op;
        bytes[6 + n] = checksum(bytes + 3, n + 3);
        size = n + 7;
        return true;
    }
    /** 六字节目标必须同时更新限流与速度码。 */
    bool frame::goals(const uint8_t *list, uint32_t n, const uint16_t *positions)
    {
        uint8_t data[count * 6];
        if(!n || n > count)
        {
            return false;
        }
        for(uint32_t i = 0; i < n; ++i)
        {
            const uint16_t words[] = {positions[i], limit, speed};
            for(uint32_t k = 0; k < 3; ++k)
            {
                data[i * 6 + 2 * k] = uint8_t(words[k]);
                data[i * 6 + 2 * k + 1] = words[k] >> 8;
            }
        }
        return sync_write(list, n, 42, 6, data);
    }
    /** 检查实测单轴行程，不将接管余量用于目标。 */
    bool in_range(const double *q, uint16_t mask)
    {
        for(uint32_t j = 0; j < count; ++j)
        {
            if((mask & (1u << j)) && !(angle(travel[j][1]) <= q[j] && q[j] <= angle(travel[j][0])))
            {
                return false;
            }
        }
        return true;
    }
    /** 只读盘点，不覆写已有 RAM 设置。 */
    bool drive::inspect()
    {
        uint8_t regs[count * 71];
        if(!link.inventory(ids, regs))
        {
            return false;
        }
        compatible = true;
        for(uint32_t j = 0; j < count; j++)
        {
            auto r = regs + j * 71;
            if(r[33] || value(r + 9) != 0 || value(r + 11) != 4095)
            {
                return false;
            }
            if(r[8] != 1 || value(r + 48) != 1000)
            {
                compatible = false;
            }
        }
        return true;
    }
    /** 单次读取全部舵机反馈，再还原关节顺序，记录收齐时刻。 */
    bool drive::sample(robot_sample &s)
    {
        s.start_ns = bus::now();
        uint8_t data[count * 15];
        // ID 18 后接 ID 19 时重复出现校验字节最高位异常。把 19 调到首位，让 18 最后应答。
        uint8_t order[count];
        order[0] = ids[count - 1];
        std::copy_n(ids, count - 1, order + 1);
        if(!link.read(order, count, 56, 15, data))
        {
            return false;
        }
        received_us = bus::now() / 1000;
        for(uint32_t i = 0; i < count; i++)
        {
            if(!decode(data + i * 15, s.joints[(i + count - 1) % count]))
            {
                return false;
            }
        }
        s.servo_ns = bus::now();
        return true;
    }
    /** 保持运行中电压、温度与电流故障判据。 */
    bool drive::feedback(const robot_sample &s) const
    {
        for(uint32_t j = 0; j < count; ++j)
        {
            if(state.torque & (1u << j))
            {
                const auto &r = s.joints[j];
                if(std::abs(r.current_ma) > (limit + limit / 2) * ma_per_count || r.volts < 6 ||
                   r.volts > 84 * 0.1 || r.temperature >= 70)
                {
                    fprintf(stderr, "stop id=%u pos=%f target=%f sent=%f mA=%f V=%f temp=%u\n", ids[j],
                            r.position, r.target, state.sent[j], r.current_ma, r.volts, r.temperature);
                    return false;
                }
            }
        }
        return true;
    }
    /** 仅在未上力位置允许原有的下垂余量。 */
    bool drive::capture_allowed(const robot_sample &s, uint16_t added, bool lift) const
    {
        for(uint32_t j = 0; j < count; j++)
        {
            if(added & (1u << j))
            {
                double lo = angle(travel[j][1]), hi = angle(travel[j][0]);
                // 仅 ID 20 单轴回收允许本机实测的卸力下垂位置。目标仍限于原标定行程。
                if(lift && j == 5 && s.joints[j].position < lo)
                {
                    if(s.joints[j].position < angle(3700))
                    {
                        return false;
                    }
                    continue;
                }
                if(j == 11)
                {
                    lo = std::min(lo, -24.9 * pi / 180);
                }
                if(j == 1)
                {
                    hi = std::max(hi, 24.9 * pi / 180);
                }
                if(j == 3)
                {
                    hi = std::max(hi, 89.1 * pi / 180);
                }
                constexpr double tick = 2 * pi / 4096;
                if(s.joints[j].position < lo - tick || s.joints[j].position > hi + tick)
                {
                    return false;
                }
            }
        }
        return true;
    }
    bool drive::ram(uint16_t mask, uint8_t addr, uint8_t width, const uint8_t *values)
    {
        uint8_t list[count], data[count * 2], check[count * 2];
        uint32_t n = 0;
        for(uint32_t j = 0; j < count; j++)
        {
            if(mask & (1u << j))
            {
                list[n] = ids[j];
                memcpy(data + n * width, values + j * width, width);
                ++n;
            }
        }
        frame f;
        if(!(n == 1 ? f.write(list[0], addr, data, width) : f.sync_write(list, n, addr, width, data)) ||
           !link.send(f) || !link.read(list, n, addr, width, check) || memcmp(data, check, n * width))
        {
            fprintf(stderr, "RAM %u verification failed mask=%04x\n", addr, mask);
            return false;
        }
        return true;
    }
    bool drive::gain(uint16_t mask, const uint8_t *kp)
    {
        uint8_t data[count * 2]{};
        for(uint32_t j = 0; j < count; ++j)
        {
            data[j * 2] = kp[j];
        }
        return ram(mask, 50, 2, data);
    }
    bool drive::release(uint16_t mask)
    {
        uint8_t off[count]{};
        state.uncertain |= mask;
        if(!ram(mask, 40, 1, off))
        {
            return false;
        }
        state.torque &= ~mask;
        state.uncertain &= ~mask;
        return true;
    }
    bool drive::goals(uint16_t mask, const double *q, uint32_t tick)
    {
        uint8_t list[count];
        uint16_t raw[count];
        uint32_t n = 0;
        for(uint32_t j = 0; j < count; j++)
        {
            if(mask & (1u << j))
            {
                list[n] = ids[j];
                raw[n++] = position(q[j]);
            }
        }
        frame f;
        if(!f.goals(list, n, raw) || !link.send(f))
        {
            return false;
        }
        state.sent_mask = mask;
        state.sent_tick = tick;
        n = 0;
        for(uint32_t j = 0; j < count; j++)
        {
            if(mask & (1u << j))
            {
                state.sent[j] = angle(raw[n++]);
            }
        }
        return true;
    }
    double neck_minimum()
    {
        return angle(travel[5][1]);
    }
    bool drive::arm(uint16_t mask, const robot_sample &s, uint32_t tick, double neck_target)
    {
        double q[count];
        uint8_t on[count]{};
        for(uint32_t j = 0; j < count; ++j)
        {
            if(mask & (1u << j))
            {
                auto &r = s.joints[j];
                if(r.moving || r.volts < 64 * 0.1 || r.volts > 84 * 0.1 || r.temperature >= 70)
                {
                    return false;
                }
                q[j] = r.position;
                on[j] = 1;
            }
        }
        if(mask == (1u << 5))
        {
            q[5] = neck_target;
        }
        // 写入目标也可能上力，必须先标为未确认。
        state.uncertain |= mask;
        if(!goals(mask, q, tick) || !ram(mask, 40, 1, on))
        {
            return false;
        }
        state.uncertain &= ~mask;
        state.torque |= mask;
        return true;
    }
} // namespace servo
