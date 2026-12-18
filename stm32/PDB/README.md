# DuckBuddy PDB IMU

STM32G031F8P6 裸机 C++，LSM6DSV16X。仅用原板 PA4 片选和 PA5/6/7 的 SPI1，不依赖 INT1/INT2。未使用 RTOS、动态分配、舵机通信、软件融合、额外滤波或人工校准。

**默认 Release，HAODR 标称 1000 Hz，TIM2 6.4 kHz × 3 字。** 六轴与 SFLP 分别实测约 997 / 498 Hz。SPI1 每次固定 22 字节。Release 的 Flash 7724 B，静态 SRAM 316 B。Profile 测得六轴与 SFLP 平均发布时差约 128 / 822 µs。见[本轮对照和负载实验](measurements/odr.md)。

**传感器异常仍需关注。** 正反两面 Z 轴约 −3.94 和 +15.53 m/s²，符合约 +0.6 g 固定偏移的表现。FIFO 与直读输出寄存器一致，未做任何补偿。使用数据做闭环控制前应解决该问题。见[原始对照](measurements/README.md)。

## 构建、烧录和监视

需要 GNU Make、Arm GNU Toolchain（含 newlib-nano）、curl、OpenOCD。首次构建下载固定版本的 CMSIS Core 和 G0 设备头文件到 build/include。高速读取工具使用 Linux USBFS、g++ 和 Python 3.10+ 标准库。三种固件均使用 `-O3 -flto`，保留正常浮点语义。在本目录执行。

|用途|编译|烧录|行为|
|---|---|---|---|
|正式运行| `make` 或 `make release` | `make flash` | 无 RTT、性能测量、栈扫描和模拟负载 |
|日常观察| `make debug` | `make flash MODE=debug` | 全速 RTT、基础计数、WFI 空闲率，不读实时 TIMESTAMP 寄存器 |
|实机测量| `make profile` | `make flash MODE=profile` | 增加时钟配对、耗时、双缓冲统计及栈水位 |

日常调试用 `make flash MODE=debug`，随后启动 `make rtt`。Release 只向本机应用提供数据，不启动 RTT 读取器。烧录前先停止当前读取器，避免争用探针。

保持 RTT 读取器运行，在其他终端按需启动网页和命令行工具。网页以 HTTP 监听开发机的 18087 端口，显示最近收到的样本和按秒统计，客户端可同时连接本机 9090 端口。

### 3D 姿态

网页通过 `/stream` 接收最新快照，浏览器直接把 SFLP 的 (w,x,y,z) 转成传感器到参考系的旋转矩阵。视图按屏幕刷新绘制，不经过欧拉角、插值或额外融合。文字约每秒更新 10 次，原有 `/data` 快照接口保留。断流时保留最后姿态并显示提示。

- 左下角是固定参考系，板上的红 X、绿 Y、蓝 Z 随传感器转动。可拖动观察，或点斜视、俯视、正视切换相机。
- 示意板按 55 × 28 mm 比例绘制，IMU 面为 +Z，金色标记指向排针端。排针端默认 +X，未做实物方向标定。若与实物不一致，可在网页选取排针端对应的传感器轴向。选择仅改变示意板相对传感器轴的安装方向，保存在本浏览器。
- 偏航无绝对北向参考。原始传感器偏移仍会影响 SFLP 的姿态估计，见[六面检查](measurements/six-faces.md)。

### 记录和回放

```sh
python3 -B dashboard.py
python3 monitor.py
python3 monitor.py --record build/capture.bin
python3 monitor.py --read build/capture.bin --all
python3 measure.py build/capture.bin > build/capture.csv
```

- 烧录前先停止 RTT 读取器，避免争用同一探针。前台执行时用 Ctrl+C。若已运行本项目的临时用户服务，用 `systemctl --user stop duckbuddy-rtt` 后重新烧录，再执行 `make rtt`。
- 例如 `make flash MODE=profile HAODR=0 RATE=4000 WORDS=3` 复测普通高性能模式。默认 `HAODR=1 RATE=6400 WORDS=3 RTT_DIV=1 LOAD=0`。仅 Profile 支持 `LOAD=1` 和 `LOAD=2` 的模拟负载。各组合的 ELF 文件名独立。
- `make rtt` 为当前 DAPLink 定制。匹配 0d28:0204、接口 3、端点 01/81、64 字节 CMSIS-DAP v2 包，要求支持原子命令和四包并发，默认请求 8 MHz SWD。可用 `make rtt SWD_HZ=4000000` 调整。重新读取时检查目标和 RTT 控制块，只更新 RTT 读指针。无数据时自动重启读取器。重新连接探针时本板可能复位，时间戳随之重新起算。若 USB/IP 设备已从系统消失，需先重新接入。
- 其他 CMSIS-DAP 可用 `make flash MODE=debug RTT_DIV=16` 后执行 `make rtt-openocd`，保留原有自动恢复。仅调试输出抽取，板上发布频率不变。调试缓冲满时直接丢弃整包，不会阻塞采集。

## 上层接口

只需包含 [imu.h](imu.h)。调用方先配置 64 MHz 系统和 APB 时钟，向量表接入 `imu::timer_irq` 和 `imu::dma_irq`，见 [main.cpp](main.cpp)。模块占用 TIM2、SPI1、DMA1 通道 1/2、对应 DMAMUX 及 PA4…7。初始化期间使用 TIM2 等待传感器复位，运行期不阻塞。示例假设上电等待已经完成，fault() 为应用自己的失败处理。

```cpp
if (!imu::init()) fault();
const float us_per_tick = imu::tick_us();
uint64_t seen_axes = 0, seen_fusion = 0;
for (;;) {
    imu::process();
    if (auto a = imu::get_axes(); a && a->ticks != seen_axes) {
        seen_axes = a->ticks;
        // 同步使用 a->accel、a->gyro 和 a->published
    }
    if (auto f = imu::get_fusion(); f && f->ticks != seen_fusion) {
        seen_fusion = f->ticks;
        // 同步使用 f->q、f->gravity、f->bias 和 f->published
    }
    // 其他前台工作放在这里，休眠前也要检查其 pending 状态。
    __disable_irq();
    if (!imu::pending()) {
        __DSB();
        __WFI();
    }
    __enable_irq();
}
```

- `init()` 上电只调用一次，WHO_AM_I 不匹配时返回 false。中断始终由向量入口驱动。`process()` 每次最多处理一个已完成批次，多个任务共用主循环的 WFI。主循环是唯一发布者。
- 两个 getter 在各自首帧前返回空指针，此后只给最新完整快照。主循环在下一次 `process()` 前使用，ISR 在本次中断内使用。需要延长生命周期时复制结构。消费慢时可能跳过中间帧。
- 每条观测的 `ticks` 是 64 位 IMU 时隙，差值乘 `us_per_tick` 得微秒。先对整数求差再转浮点。`published` 是独立的 MCU 时间，使用 `uint32_t(now - published)` 计算周期差。不同观测按各自时间处理，不以读指针或发布顺序假定同步。

## 数据路径

1. HSI16 经 PLL 到 64 MHz。TIM2 自由运行，CC1 以固定周期递增。若已错过下一比较点，立即重新定相并计错。TIM2 与 DMA1 通道 1 中断同级 1，给优先级 0 的控制任务和 2/3 的通信任务留位。
2. TIM2 中断拉低 CS，启动 SPI1 RX/TX 的 DMA1 通道 1/2，DMAMUX 请求 16/17。Mode 3、8 MHz，发送 F8h 和 21 个空字节，通过 7Eh → 78h 自动回绕取三个完整 FIFO 字。按 [RM0444 的 SPI 状态说明](https://www.st.com/resource/en/reference_manual/rm0444-stm32g0x1-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=1145)，使用 RX 完成事件并确认 BSY 清零后释放 CS。中断只处理状态、计数和缓冲移交。
3. 两个接收缓冲按生产、消费序号交替使用。主循环完成解析后才归还该缓冲。两个都未释放时跳过当次并计错，不覆盖在读数据。主循环在 PRIMASK 下检查事件再 WFI，待处理中断可以唤醒内核。每 64 批在时间允许时另读 FIFO_STATUS，统计当前量、采样峰值和溢出标志。达到一整批且有时间余量才补读。峰值是抽查所得。
4. FIFO Continuous，无压缩及温度批处理。默认两路 HAODR，±8 g / ±1000 °/s，SFLP 半速。可用 HAODR=0 选择 960 / 480 Hz 高性能模式。每时隙写原生时间戳。TAG_SENSOR = 0 的空字可能夹在有效字间。时间戳开启时隙，结合 TAG_CNT 跨 DMA 配对。六轴和三组 SFLP 字各自凑齐即独立发布。每路先写非活动槽，DMB 后切换指针。读取中断在一次调用内取一次指针使用，不跨更新长期持有。
5. 无符号 32 位差分累加至 64 位，低 32 位即原生时间戳。按 [ST AN5763 §6.4、§9.11](https://www.st.com/resource/en/application_note/DM00851721.pdf) 用有符号 INTERNAL_FREQ_FINE 修正，实读 −3，`1e6 / (46080 × (1 + 0.0013 × fine))` 约 21.7864 µs/tick。published 为切换指针前读取的 TIM2 32 位周期数，64 周期/µs，约 67.1 秒回绕。前轮实录跨过一次 TIM2 回绕。未等到 IMU 约 26 小时的自然回绕。

## 数值与坐标

使用芯片封装定义的右手坐标系，未转到机器人机身。按 [ST 驱动](https://github.com/STMicroelectronics/lsm6dsv16x-pid) 和[数据手册](https://www.st.com/resource/en/datasheet/lsm6dsv16x.pdf#page=12)，加速度 / 重力分别用 0.244 / 0.061 mg/LSB，角速度 / 零偏分别用 35 / 4.375 mdps/LSB，最终输出 m/s² 和 rad/s。保留原始比力和角速度，不扣除重力或偏置。常量乘法拆成整数尾数乘积及一次舍入，已在主机逐一比对四组系数的所有 int16 输入与 float32 乘法结果。

四元数按 [ST sflp2q](https://github.com/STMicroelectronics/STMems_Standard_C_drivers/blob/master/lsm6dsv16x_STdC/examples/lsm6dsv16x_sensor_fusion.c) 恢复，xyz 模长因半精度舍入超过 1 时归一化并取 w=0。用与前一帧的点积选择符号。输出 Hamilton 顺序 (w,x,y,z)，约定 `v_ref = q ⊗ v_sensor ⊗ q*`，参考系 Z 向上，偏航无绝对北向基准。SFLP 重力为传感器系中的静止比力参考，理想方向为 `R(q)ᵀ·[0,0,1]`，物理重力加速度方向与之相反。重力取自独立 FIFO 字，不用四元数替代。接近 180° 时半精度误差会影响恢复的 w。

## Debug 和 Profile 的 RTT 线格式

上行通道 0，控制块固定在 SRAM 起始地址，4096 B 非阻塞环。小端，包头依次是 DAh、类型、有符号 FINE、载荷的 32 位字数。调试分组在两路发布之后进行。

- B1h 包先写 64 位 IMU tick 和 32 位 MCU 周期基准。每条观测首字的 [31:30] 表示类型，[29:20] 和 [19:0] 是相对两基准的无损增量。类型 1 后跟六个 int16 加速度和角速度计数。类型 2/3 后跟三个 binary16 四元数分量、三轴重力及三轴偏置的 int16 计数、两字节填充。2/3 分别表示保留或翻转四元数符号，含负零。最多合并 56 个观测数据字，增量放不下时提前发包。
- B4h 为每秒一次的 Stats，42 个 uint32 字段按 stream.h 顺序排列，含实测模式对应的时隙步长、RTT 分频和每批字数。B5h 为测量版的两时钟配对，包含原生 32 位 tick 和时钟探测 DMA 起止计时的中点。详见 [monitor.py](monitor.py) 和 [measure.py](measure.py)。
