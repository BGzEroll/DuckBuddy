#include "imu.h"
#include "stm32g031xx.h"
#include "timebase.h"
#include <string.h>

namespace
{
    using namespace imu;
    constexpr uint32_t fifo_words = 3;
    float tick_duration_us;
    bool wait_spi(uint32_t mask, bool set)
    {
        uint32_t start = TIM2->CNT;
        while(bool(SPI1->SR & mask) != set)
        {
            if(TIM2->CNT - start >= 6400)
            {
                ++spi_errors;
                GPIOA->BSRR = 16;
                return false;
            }
        }
        return true;
    }
    constexpr uint32_t period = (64000000 + 4800) / 9600;
    constexpr uint32_t cs = 1 << 4;
    constexpr uint8_t tx[1 + 7 * fifo_words] = {0xf8};
    constexpr uint8_t status_tx[3] = {0x9b};

    struct alignas(4) buffer
    {
        uint8_t bytes[sizeof tx];
    };
    buffer fifo[2];
    uint8_t aux[sizeof status_tx];
    enum spi_request : uint8_t
    {
        idle,
        read_fifo,
        read_status
    };
    volatile spi_request busy, reply;
    volatile uint32_t produced, consumed;

    void delay_ms(uint32_t ms)
    {
        const uint32_t start = TIM2->CNT;
        while(TIM2->CNT - start < ms * 64000)
        {
        }
    }

    // 仅初始化时使用同步寄存器访问
    uint8_t reg(uint8_t addr, uint8_t value = 0)
    {
        auto dr = reinterpret_cast<volatile uint8_t *>(&SPI1->DR);
        GPIOA->BRR = cs;
        *dr = addr;
        *dr = value;
        if(!wait_spi(SPI_SR_RXNE, true))
        {
            return 0;
        }
        (void)*dr;
        if(!wait_spi(SPI_SR_RXNE, true))
        {
            return 0;
        }
        uint8_t result = *dr;
        wait_spi(SPI_SR_BSY, false);
        GPIOA->BSRR = cs;
        return result;
    }

    uint8_t read(uint8_t addr)
    {
        return reg(addr | 0x80);
    }
    void transfer(spi_request type, const uint8_t *command, uint32_t len)
    {
        busy = type;
        DMA1_Channel1->CMAR = uint32_t(type == read_fifo ? fifo[produced & 1].bytes : aux);
        DMA1_Channel2->CMAR = uint32_t(command);
        DMA1_Channel1->CNDTR = DMA1_Channel2->CNDTR = len;
        GPIOA->BRR = cs;
        DMA1_Channel1->CCR = DMA_CCR_PL | DMA_CCR_MINC | DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
        DMA1_Channel2->CCR = DMA_CCR_PL_1 | DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_EN;
    }

    void auxiliary(spi_request type)
    {
        // 不挤占下一次定时事务。按固定字节数预留补读时间。
        __disable_irq();
        if(busy == idle && reply == idle && int32_t(TIM2->CCR1 - TIM2->CNT) > int32_t((sizeof tx + 10) * 64))
        {
            if(type == read_status)
            {
                transfer(read_status, status_tx, sizeof status_tx);
            }
            else if(produced - consumed < 2)
            {
                transfer(read_fifo, tx, sizeof tx);
            }
        }
        __enable_irq();
    }

    void handle_reply()
    {
        if(reply == read_status)
        {
            if(aux[2] & 0x40)
            {
                ++overflows;
            }
            uint32_t level = aux[1] | ((aux[2] & 1u) << 8);
            reply = idle;
            if(level >= fifo_words)
            {
                auxiliary(read_fifo);
            }
        }
    }

    // FIFO 时隙、定点换算与两路独立发布。
    float tick_seconds;
    const six_axis *volatile latest_axes;
    const fusion *volatile latest_fusion;
    // int16 × 正常量。把 binary32 的 24 位尾数拆开做两次整数乘法，
    // 保留 40 位乘积，再一次舍入到最近偶数。
    __attribute__((noinline)) float scale_count(int16_t v, float k)
    {
        if(!v)
        {
            return 0;
        }
        uint32_t bits;
        memcpy(&bits, &k, 4);
        uint32_t n = v < 0 ? -v : v;
        uint32_t low = n * (bits & 65535);
        uint32_t high = n * (((bits >> 16) & 127) | 128) + (low >> 16);
        uint32_t shift = 24 - __builtin_clz(high);
        uint32_t mantissa = (high << (16 - shift)) | ((low & 65535) >> shift);
        uint32_t remainder = low & ((1u << shift) - 1);
        uint32_t round = (remainder + (((1u << shift) - 1 + (mantissa & 1)) >> 1)) >> shift;
        bits = (uint32_t(v < 0) << 31) + (bits & 0x7f800000) + (shift << 23) + (mantissa - 0x800000) + round;
        float value;
        memcpy(&value, &bits, 4);
        return value;
    }

    struct raw_vector
    {
        int16_t x, y, z;
    };

    struct sample_slot
    {
        uint8_t cnt, mask;
        uint16_t xyz[3];
        raw_vector accel, gyro, gravity, bias;
        uint64_t ticks;
    } slot;

    enum : uint8_t
    {
        time_tag = 1,
        acc_tag = 2,
        gyro_tag = 4,
        rotation_tag = 8,
        gravity_tag = 16,
        bias_tag = 32
    };
    constexpr uint8_t axes = acc_tag | gyro_tag, sflp = rotation_tag | gravity_tag | bias_tag;
    constexpr float g = 9.80665f, rad = 0.01745329252f;

    vec3 scale(raw_vector v, float k)
    {
        return {scale_count(v.x, k), scale_count(v.y, k), scale_count(v.z, k)};
    }

    // SFLP 的有限 binary16 分量均可精确扩展到 binary32。
    float half(uint16_t h)
    {
        uint32_t bits = uint32_t(h & 0x8000) << 16;
        uint32_t exp = (h >> 10) & 31;
        uint32_t fraction = h & 1023;
        if(exp)
        {
            bits |= ((exp + 112) << 23) | (fraction << 13);
        }
        else if(fraction)
        {
            // binary16 次正规数的值是 fraction × 2^-24。
            uint32_t top = 31 - __builtin_clz(fraction);
            bits |= ((103 + top) << 23) | ((fraction << (23 - top)) & 0x7fffff);
        }
        float value;
        memcpy(&value, &bits, 4);
        return value;
    }

    // IEEE 754 逐位开方。这里的输入只有 +0 或正的正规数。
    // 每轮产生一位有效数。最终余数 > q 才向上舍入，平方根不会恰落在两值中点。
    float root(float value)
    {
        uint32_t bits;
        memcpy(&bits, &value, 4);
        if(!bits)
        {
            return 0;
        }
        int32_t e = int32_t(bits >> 23) - 127;
        uint32_t rem = ((bits & 0x7fffff) | 0x800000) << (e & 1);
        uint32_t q = 0;
        for(uint32_t bit = 1u << 23; bit; bit >>= 1)
        {
            uint32_t trial = 2 * q + bit;
            if(rem >= trial)
            {
                rem -= trial;
                q += bit;
            }
            rem <<= 1;
        }
        bits = (uint32_t((e >> 1) + 126) << 23) + q + ((rem >> 1) > q);
        memcpy(&value, &bits, 4);
        return value;
    }

    quaternion rotation(const uint16_t xyz[3], const fusion *previous)
    {
        float x = half(xyz[0]), y = half(xyz[1]), z = half(xyz[2]);
        float norm2 = x * x + y * y + z * z;
        float w = 0;
        if(norm2 > 1)
        { // ST sflp2q：半精度舍入可能使向量超出单位球
            float k = 1 / root(norm2);
            x *= k;
            y *= k;
            z *= k;
        }
        else
        {
            w = root(1 - norm2);
        }
        if(previous)
        {
            const auto &last = previous->q;
            if(w * last.w + x * last.x + y * last.y + z * last.z < 0)
            {
                return {-w, -x, -y, -z};
            }
        }
        return {w, x, y, z};
    }

    // 仅判断本路相邻发布的芯片时隙。首帧没有间隔，下次正常发布即可恢复。
    bool valid_interval(uint64_t previous)
    {
        float dt = uint32_t(slot.ticks - previous) * tick_seconds;
        return dt > 0 && dt < .01;
    }

    // 写入非活动槽，全部字段就绪后才切换单个对齐指针。
    void publish_axes()
    {
        static six_axis buffers[2];
        const auto *previous = latest_axes;
        auto &a = buffers[previous == buffers];
        a.sequence = previous ? previous->sequence + 1 : 1;
        a.ticks = slot.ticks;
        a.accel = scale(slot.accel, 0.000244f * g);
        a.gyro = scale(slot.gyro, 0.035f * rad);
        axes_timed = previous && valid_interval(previous->ticks);
        const uint32_t cycles = TIM2->CNT;
        a.published_us = clock64::microseconds(cycles);
        __DMB();
        latest_axes = &a;
    }

    void publish_fusion()
    {
        static fusion buffers[2];
        const auto *previous = latest_fusion;
        auto &f = buffers[previous == buffers];
        f.sequence = previous ? previous->sequence + 1 : 1;
        f.ticks = slot.ticks;
        f.q = rotation(slot.xyz, previous);
        f.bias = scale(slot.bias, 0.004375f * rad);
        fusion_timed = previous && valid_interval(previous->ticks);
        const uint32_t cycles = TIM2->CNT;
        f.published_us = clock64::microseconds(cycles);
        __DMB();
        latest_fusion = &f;
    }

    uint16_t le16(const uint8_t *p)
    {
        return p[0] | uint16_t(p[1] << 8);
    }
    raw_vector vector(const uint8_t *p)
    {
        return {int16_t(le16(p)), int16_t(le16(p + 2)), int16_t(le16(p + 4))};
    }

    void timestamp(const uint8_t *p)
    {
        uint32_t raw = le16(p) | (uint32_t(le16(p + 2)) << 16);
        uint32_t delta = raw - uint32_t(slot.ticks);
        if(slot.ticks && (!delta || delta > 92))
        {
            ++time_errors;
        }
        slot.ticks += delta;
        slot.mask |= time_tag;
    }
    void parse_fifo(const uint8_t *p)
    {
        // 编译期确定的 TAG 偏移。空字的低三位及载荷不保证为零。
        uint32_t tags = 0;
        for(uint32_t i = 0; i < fifo_words; ++i)
        {
            tags |= p[7 * i];
        }
        if(tags < 8)
        {
            return;
        }
        for(uint32_t i = 0; i < fifo_words; i++, p += 7)
        {
            uint32_t tag = p[0] >> 3;
            if(!tag)
            {
                continue;
            }
            uint32_t cnt = (p[0] >> 1) & 3;
            if(cnt != slot.cnt || tag == 0x04)
            {
                slot.cnt = cnt;
                slot.mask = 0;
            }
            switch(tag)
            {
                case 0x01:
                    slot.gyro = vector(p + 1);
                    slot.mask |= gyro_tag;
                    break;
                case 0x02:
                    slot.accel = vector(p + 1);
                    slot.mask |= acc_tag;
                    break;
                case 0x04:
                    timestamp(p + 1);
                    break;
                case 0x13:
                    for(uint32_t j = 0; j < 3; ++j)
                    {
                        slot.xyz[j] = le16(p + 1 + 2 * j);
                    }
                    slot.mask |= rotation_tag;
                    break;
                case 0x16:
                    slot.bias = vector(p + 1);
                    slot.mask |= bias_tag;
                    break;
                case 0x17:
                    slot.gravity = vector(p + 1);
                    slot.mask |= gravity_tag;
                    break;
                default:
                    continue;
            }
            if(!(slot.mask & time_tag))
            {
                continue;
            }
            if((slot.mask & axes) == axes)
            {
                slot.mask &= ~axes;
                publish_axes();
            }
            if((slot.mask & sflp) == sflp)
            {
                slot.mask &= ~sflp;
                publish_fusion();
            }
        }
    }

} // namespace
namespace imu
{
    volatile uint32_t spi_errors;
    uint32_t overflows, time_errors;
    bool axes_timed, fusion_timed;
    /** 配置 SPI、IMU 与定时触发，核对身份和量程。 */
    bool init()
    {
        RCC->APBENR2 |= RCC_APBENR2_SPI1EN;
        GPIOA->BSRR = cs;
        GPIOA->OSPEEDR |= 0xff00;
        GPIOA->MODER = (GPIOA->MODER & ~0xff00u) | 0xa900; // PA4 CS, PA5..7 AF0
        SPI1->CR2 = SPI_CR2_FRXTH | (7 << SPI_CR2_DS_Pos);
        SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSI | SPI_CR1_SSM | SPI_CR1_BR_1 | SPI_CR1_CPOL | SPI_CR1_CPHA |
                    SPI_CR1_SPE;
        if(read(0x0f) != 0x70)
        {
            return false;
        }
        reg(0x01, 4); // SW_POR，重新加载出厂参数
        delay_ms(30);
        reg(0x12, 0x44); // BDU, IF_INC
        const int8_t fine = int8_t(read(0x4f));
        tick_duration_us = 1e6f / (46080 * (1 + 0.0013f * fine));
        tick_seconds = tick_duration_us * 1e-6f;
        reg(0x17, 2);    // ±8 g
        reg(0x15, 3);    // ±1000 dps
        reg(0x50, 0x40); // timestamp
        reg(0x01, 0x80);
        reg(0x44, 0x32);                            // game rotation, gravity, bias
        reg(0x5e, (read(0x5e) & ~0x38) | (5 << 3)); // SFLP 半速档
        reg(0x04, read(0x04) | 2);
        reg(0x66, 2);
        reg(0x01, 0);
        reg(0x09, 0x99); // 两路 BDR 与 ODR 同档
        reg(0x0a, 0x46); // continuous, DEC_TS_BATCH = 1
        // AN5763 §3.1/3.2，两路掉电时选择 HA01，同模式，先启动陀螺仪。
        reg(0x62, 1);
        reg(0x10, 0x10);
        reg(0x11, 0x10);
        delay_ms(1);
        reg(0x11, 0x19);
        reg(0x10, 0x19);

        if(spi_errors || read(0x17) != 2 || read(0x15) != 3)
        {
            return false;
        }
        DMAMUX1_Channel0->CCR = 16; // SPI1_RX
        DMAMUX1_Channel1->CCR = 17; // SPI1_TX
        DMA1_Channel1->CPAR = DMA1_Channel2->CPAR = uint32_t(&SPI1->DR);

        SPI1->CR2 |= SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
        // 两个短 ISR 同级，避免彼此打断对 SPI 的操作。USART2 与 TIM3 使用优先级 0。
        NVIC_SetPriority(TIM2_IRQn, 1);
        NVIC_SetPriority(DMA1_Channel1_IRQn, 1);
        NVIC_EnableIRQ(DMA1_Channel1_IRQn);
        NVIC_EnableIRQ(TIM2_IRQn);
        TIM2->CCR1 = TIM2->CNT + period;
        TIM2->SR = 0;
        TIM2->DIER = TIM_DIER_CC1IE;
        return true;
    }

    /** 按 64 MHz 时基更新微秒锚点并发起 FIFO 读取。 */
    void timer_irq()
    {
        const uint32_t begin = TIM2->CNT;
        clock64::update(begin);
        TIM2->SR = 0;
        const uint32_t due = TIM2->CCR1;
        const uint32_t next = due + period;
        TIM2->CCR1 = next;
        if(int32_t(next - TIM2->CNT) <= 0)
        {
            TIM2->CCR1 = TIM2->CNT + period;
            TIM2->SR = 0;
        }
        static uint32_t blocked;
        if(busy != idle)
        {
            if(++blocked == 2)
            {
                ++spi_errors;
            }
        }
        else
        {
            blocked = 0;
        }
        const uint32_t queued = produced - consumed;
        if(busy == idle && queued < 2)
        {
            transfer(read_fifo, tx, sizeof tx);
        }
    }

    /** 释放片选，只提交接收完毕的批次。 */
    void dma_irq()
    {
        // 全双工主机，RX TC 已收完最后一个字节，确认最后的 SCK 边沿后释放 CS。
        wait_spi(SPI_SR_BSY, false);
        GPIOA->BSRR = cs;
        uint32_t flags = DMA1->ISR;
        DMA1_Channel1->CCR = DMA1_Channel2->CCR = 0;
        DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
        const spi_request done = busy;
        busy = idle;
        __DMB();
        if(flags & (DMA_ISR_TEIF1 | DMA_ISR_TEIF2))
        {
            ++spi_errors;
            return;
        }
        if(done == read_fifo)
        {
            produced++;
        }
        else
        {
            reply = done;
        }
    }

    /** 查询是否有待处理的 DMA 结果。 */
    bool pending()
    {
        return produced != consumed || reply != idle;
    }

    /** 前台最多处理一个三字批次。 */
    void process()
    {
        if(reply != idle)
        {
            handle_reply();
        }
        if(produced == consumed)
        {
            return;
        }
        __DMB();
        parse_fifo(fifo[consumed & 1].bytes + 1);
        __DMB();
        uint32_t completed = ++consumed;
        if((completed & 63) == 31)
        {
            auxiliary(read_status);
        }
    }
    /** 返回芯片修正后的计时单位（微秒）。 */
    float tick_us()
    {
        return tick_duration_us;
    }

    /** 获取最近发布的六轴样本，首帧前为空。 */
    const six_axis *get_axes()
    {
        return latest_axes;
    }
    /** 获取最近发布的融合样本，首帧前为空。 */
    const fusion *get_fusion()
    {
        return latest_fusion;
    }

} // namespace imu
