# STM32G031F8P6 智能 IMU 从机

[PDB 帧](PROTOCOL.md) · [单 APP 升级](IAP.md) · [测量](measurements/direct/README.md)

PDB 固定地址 200。APP 不管理舵机，不发起总线事务。主机只需处理物理量、时间对齐和机身坐标变换。PA13/14 保留 SWD。编译依赖 Arm GNU Toolchain、newlib-nano、Python 3、Make、curl。首次构建自动获取 CMSIS Core 5.9.0 和 ST G0 头 v1.4.4。

```sh
make -C code/pdb -j4
make -C code/pdb boot
make -C code/pdb factory -j4
python3 code/pdb/tools/image.py code/pdb/build --verify
arm-none-eabi-size code/pdb/build/{boot,pdb}.elf
make -C code/lab check-boot  # 可选，仅离线验证 UART 异常处理
```

默认只构建 build/pdb.bin。boot 和 factory 单独构建。完整构建在 build 中各留一份 bin、ELF 和 map。分区脚本在 linker，MCU 内部 AppInfo 定义在 common/record.h。make clean 清除本地生成物。

APP 为 C++17 裸机 Release，-O3、LTO、静态存储与 WFI。Boot 用 -Os 和 LTO。故障模拟、基准和历史双速程序仅在 code/lab 下使用。factory.elf 封装完整 Flash 地址范围，符号调试使用各自 ELF。没有默认 flash 入口。

## 数据路径

1. HSI16 × 8 / 2 产生 64 MHz，TIM2 自由计数。USART2 先以 500 kbps 启动，PA1 AF1 控制外部 74LVC1G126、PA2 TX、PA3 RX，BRR=128。优先级 0 处理 RXNE、TIM3 空闲和 TC，DMA1 通道 4 请求 53 发送。接收回显与发送逐字节比较。ENTER 仅在回显匹配、TC 完成并释放发送器后复位。
2. 上电等待 50 ms 后读 LSM6DSV16X WHO_AM_I 70h，软件上电复位等待 30 ms，寄存器等待各有 100 µs 上限。初始化核实 17h=2、15h=3，选择 BDU、地址递增、HAODR，先陀螺后加计。失败时保留 Fault 和通信，SysTick 只唤醒主循环。可通过 ENTER 维护。看门狗在主循环推进且发送没有卡死时刷新，故障死循环不喂狗。
3. SPI1 Mode 3、8 MHz，PA4 片选，PA5–7 AF0。TIM2 CC1 每 6667 周期发起一次 F8h 加 21 B 读取。DMA1 通道 1/2 请求 16/17，RX TC 后核对 BSY 再释放片选。两个原始缓冲区交替生产和消费，积压则跳过启动。每 64 批在有余量时检查 FIFO_STATUS，按需补读，溢出与传输错误分别累计。
4. 按 3 个 7 B FIFO 字的 TAG_SENSOR、TAG_CNT 和时间戳跨批配对。01h、02h 构成六轴，13h、16h、17h 构成 SFLP。约 997 Hz 与 498.5 Hz 两路分别双缓冲，写非活动槽，DMB 后切换指针。只有前台解析器发布，在同一前台处理快照期间不切换，DMA 中断只提交原始批次。通信初始化有界，故障不通过假数据恢复健康。

## 116 B 快照

标量按偏移小端读写。f32 是 IEEE 754 binary32。实现见 [snapshot.h](../code/protocol/snapshot.h)，不使用 C++ 结构体大小做帧长。

|绝对偏移|类型|字段|
|---|---|---|
|0、4、8|f32、u32、u32|tick_us、snapshot_us、status|
|12、20、24|u64、u32、f32|六轴 ticks、published_us、dt_s|
|28、40、52|3×f32、3×f32、u32|加速度 XYZ m/s²、原始角速度 XYZ rad/s、sequence|
|56、64、68|u64、u32、f32|融合 ticks、published_us、dt_s|
|72、88、100、112|4×f32、3×f32、3×f32、u32|Hamilton WXYZ、重力 XYZ m/s²、陀螺零偏 XYZ rad/s、sequence|

status 按位为 1 六轴有效、2 融合有效、4 六轴过期、8 融合过期、16 FIFO 溢出、32 SPI/DMA 异常、64 时间戳异常、128 初始化中、256 初始化失败、512 回显错误。正常数据的状态值为 3。未发布的字段为零，必须结合状态判断。溢出等累计故障保持到复位。HEALTH 中活跃周期和 MCU 微秒分别做 u32 差，相邻间隔小于 67 s 时，活跃率约为周期差 / 64 / 微秒差。栈水位按启动标记的消耗量估计。

snapshot_us 是前台准备快照时的 MCU 时间，减去 published_us 只表示发布年龄。单路 dt_s 表示相邻传感器样本间隔。跨复位重建基准，禁止用 Linux 单调时钟直接减 MCU 或 IMU 时间。

- ticks 的低 32 位为 IMU 原值。以相邻原值的 uint32 差累加到 64 位，跨越自然回绕。启动时读取有符号 INTERNAL_FREQ_FINE，缓存 `tick_us = 1e6 / (46080 × (1 + 0.0013 × fine))` 及秒/刻度。本板 fine 为 −3，约 21.78636 µs/tick。六轴和融合的相邻间隔分别为 46 和 92 tick，各自计算 dt_s，首帧为 0。序号从 1 开始，各自递增。
- [timebase.h](../code/pdb/app/timebase.h) 在 TIM2 CC1 更新微秒基准。原始计数每 67.109 秒回绕，转换后的 MCU 微秒时间每约 71.58 分钟回绕。published_us 为数据处理完成、快照指针切换前的本地时间。用 `uint32_t(new_us - old_us)` 求差。IMU tick 和 MCU 微秒属于两个时钟域，不能直接相减。复位后重新起算。
- [units.cpp](../code/pdb/app/units.cpp) 按二进制浮点尾数乘积及一次最近偶数舍入换算。加速度 0.244 mg/count、重力 0.061 mg/count，乘 0.001 × 9.80665 转成 m/s²。角速度 35 mdps/count、零偏 4.375 mdps/count，再从 °/s 转为 rad/s。
- 保留芯片原生右手坐标系。SFLP 输出 binary16 的 XYZ，扩展到 float32 后恢复 W。若舍入使 XYZ 平方和大于 1，归一化 XYZ 并取 W=0，否则 W 为剩余量的平方根。与上一帧点积为负时整体反号。采用 Hamilton 四元数，约定 `v_ref = q ⊗ v_sensor ⊗ q*`。参考系 Z 向上，偏航无绝对北向。重力字段是静止比力参考，理想方向为 `R(q)ᵀ·[0,0,1]`，与物理重力加速度方向相反。零偏为硬件估计。两者独立输出，不从原始六轴扣除。
- 本板有已知 Z 轴约 +0.6 g 的静态偏移，见[六面记录](measurements/pdb/six-faces.csv)。固件未引入补偿、人工标定、机身变换、附加滤波或软件融合。偏移会影响姿态估计，使用数据闭环前需评估。
