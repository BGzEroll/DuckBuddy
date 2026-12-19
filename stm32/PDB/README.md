# DuckBuddy STM32 PDB 固件

PDB 是共享半双工总线上的硬件网关。STM32G031F8P6 持续采集 LSM6DSV16X，只有收到上层的合法授权请求才操作 HD-1910 舵机或向上层发送数据。每次事务以一条完成帧结束。上层选择访问哪些设备、何时更新目标。固件没有关节映射、安装方向、轨迹、控制器或自主轮询舵机的定时任务。

- [Gateway 通信协议](GATEWAY.md)包含帧格式、寄存器、错误语义及完整实机报文。
- [封版实测](measurements/README.md)记录硬件条件、时序、资源和验证范围。
- [香橙派驱动](host/driver/README.md)与 [E902](e902/README.md) 是独立子系统，不参与本目录的固件构建。

**写位置目标会使本批 HD-1910 上力，即使写的是当前位置。** 应先确认模式、当前位置、限流、限速和活动空间。停机时停止更新目标，显式发送卸力命令并逐台读取地址 40。主机失联时 PDB 不会擅自发出卸力命令。不要在承重机构上运行空载测试。

## 构建、烧录与只读检查

在 `stm32/PDB` 执行。需要 GNU Make、Arm GNU Toolchain（含 newlib-nano、objcopy 和 size）、curl、OpenOCD 和已接入的 CMSIS-DAP 探针。实测 GCC 14.2.1、OpenOCD 0.12.0。PA13/PA14 保持 SWD 功能，烧录前让上层停止访问总线，并确保没有其他进程占用探针。

```sh
make -j4
make flash
```

[Makefile](Makefile) 首次构建下载 CMSIS Core 5.9.0 和 ST G0 设备头文件 1.4.4 至 build/include。`make` 生成同一镜像的 `build/pdb.elf` 和 `build/pdb.bin`，`make flash` 使用 SWD 4 MHz 编程、校验并复位。需要从头构建时先运行 `make clean`。手动使用二进制时起始地址为 0x08000000。ELF 中的符号供检查，不占芯片 Flash。

编译固定为 Cortex-M0+ Thumb、C++17、`-O3 -flto`，禁用异常和 RTTI，保留正常 float32 语义。使用启动向量、[链接脚本](flash.ld)、CMSIS 寄存器和内存屏障，无 RTOS、HAL、动态分配或调试输出通道。运行状态通过 INFO、HEALTH、IMU 和 EXCHANGE 查询。

已配置的 Orange Pi Zero 3W 在 `~/duckbuddy-pdb/host` 提供以下只读入口。指定的台架使用 100 至 86 共 15 个 ID，按序接入 J4/J6/J7，每支 5 只。只有台架程序使用这组固定 ID。使用不同列表时通过 [Hardware::init](host/pdb.h) 传入实际 ID。

```sh
cd ~/duckbuddy-pdb/host
./build/test-io read:6:2:0:1:100
sudo ./run-io.sh arm read 200 0 2
```

第一条读取设备信息及诊断后按 100 Hz 读取 100 组。第二条以独立 I/O 线程进行 200 次异步只读交换。两者应顺序运行。核对完成状态、组序号、反馈掩码和 IMU 两个独立序列号。若仅验证 IMU，可调用 `Hardware::read_imu()`。

## 硬件与外设

|引脚或接口|连接和作用|
|---|---|
|PA1，AF1|USART2_DE，高电平使能外部 74LVC1G126 三态发送缓冲器，配置下拉|
|PA2 / PA3，AF1|USART2_TX / RX，RX 上拉。分别收发，外部电路合到同一根数据线，本机能收回显|
|PA4|SPI1 的软件片选 CS，低有效|
|PA5 / PA6 / PA7，AF0|SPI1 SCK / MISO / MOSI，不依赖 IMU 中断脚|
|J4 / J6 / J7 / J5|共用同一条舵机总线，J5 连接 HAT。任何时刻只能有一个主动发送者|

|外设|工作方式|NVIC 优先级|
|---|---|---|
|SysTick、RCC|上电 HSI16 等待 50 ms 后停用 SysTick，Flash 两个等待周期，PLL 16 MHz × 8 / 2 得 64 MHz|启动等待不启用中断|
|TIM2|64 MHz、32 位自由计数，CC1 每 10000 个时钟调度一次 SPI，兼作 MCU 公共时基|1|
|SPI1|全双工主机，8 MHz、Mode 3、8 位，RX TC 后确认 BSY 清零再释放 CS|由 RX DMA 触发|
|USART2|1 Mbps 8N1，BRR=64，硬件 DE 前后延时为零，HDSEL 关闭，IDLE 判断请求是否收齐，TC 确认发完|2|
|TIM3|1 MHz、16 位，CC1 用于截断帧、舵机事务截止时间和 EEPROM 写入等待|2|
|CRC|硬件 CRC16，逐字节处理未编码的网关正文|无|

|DMA1 通道|DMAMUX 通道 / 请求|用途|硬件仲裁|中断|
|---|---|---|---|---|
|1|0 / 16|SPI1 RX|最高|TC、TE，优先级 1|
|2|1 / 17|SPI1 TX|高|无|
|3|2 / 52|USART2 RX|中|舵机应答 TC，优先级 2。与通道 2 共用入口，只清通道 3|
|4|3 / 53|USART2 TX|低|无，DMA 完成不代表最后一个停止位已发出|
|5|未用|空闲|—|无|

NVIC 数值越小优先级越高，0 未占用。两个 IMU 中断同级，避免交叉修改 SPI 状态。DMA 的总线仲裁独立于 NVIC。

## 运行流程

1. [main.cpp](main.cpp) 初始化 data、bss 和时钟。[imu.cpp](imu.cpp) 核对 WHO_AM_I=70h，软件上电复位后等待 30 ms，设置 BDU、地址自增、量程、时间戳、SFLP 和 HAODR。先启动陀螺仪，再启动加速度计。身份不符时进入故障等待。仅初始化期间同步等待寄存器。
2. 启动 [bus.cpp](bus.cpp) 与 [transport.cpp](transport.cpp)，在授权接收态等待。主循环每轮推进一个网关事件并消费至多一个 IMU 批次。没有待处理事件时，在 PRIMASK 临界区复查两个 pending 条件，执行 DSB、WFI 后恢复中断。休眠检查期间到达的中断仍能唤醒内核。
3. TIM2 保持绝对比较节拍。若下个比较点已过，按当前计数重新定相。SPI 正忙或两个缓冲区尚未归还时跳过本次启动。主路径每次发送 F8h 和 21 个空字节，从 FIFO_DATA_OUT_TAG 78h 开始，利用 7Eh 到 78h 的回绕取 3 个完整 FIFO 字。每字为 TAG + 6 B 载荷。
4. RX DMA 中断只收尾和移交。两个原始缓冲按生产与消费序号交替，解析完成后再归还，DMA 错误批次不发布。每消费 64 批，在距下一比较点有余量时检查 FIFO_STATUS。积压至少 3 字且有空槽与时间时才补读。
5. [stream.cpp](stream.cpp) 提取 TAG_SENSOR 位 7…3 和 TAG_CNT 位 2…1，忽略空标签 0。04h 的原生时间戳开启时隙，同一时隙可跨批次。01h 陀螺仪和 02h 加速度齐备时发布六轴。13h 旋转向量、16h 零偏及 17h 重力齐备时发布融合。TAG_CNT 改变或新时间戳到来时丢弃未完成组合。六轴与融合分别写入各自非活动快照槽，DMB 后切换指针。此层双缓冲与原始 DMA 缓冲独立。
6. [servo.cpp](servo.cpp) 负责飞特协议、回显及设备应答校验、配置回读。总线按已知长度重装 RX DMA，前台每次只处理一包，在后续应答传输期间把已收数据编码进待发送的完成帧。任一包失败时重建错误回复，整组成功才发布。详细状态转换见 [Gateway](GATEWAY.md)。

## IMU 数据与时间

加速度和陀螺仪均为高精度 ODR 模式，量程 ±8 g 和 ±1000 °/s。FIFO 为 Continuous，无压缩，不采集温度，每时隙写入原生时间戳。六轴实测约 997 Hz，SFLP 约 498.5 Hz。网关在舵机读取结束后取得两个独立的最新完整快照。若主机读取慢会跳过中间样本，若序号未变则该路没有新观测。

下表从 IMU 载荷第一个字节计，均为小端。f32 是 IEEE 754 binary32。发送顺序为 4 B 刻度、44 B SixAxis、60 B Fusion。两个结构都只复制到 sequence 末尾，不能把 C++ 结构体的尾部对齐填充发到线上。

|绝对偏移 B|结构内偏移 B|类型|字段与单位|
|---|---|---|---|
|0|—|f32|tick_us，µs/tick|
|4|0|u64|六轴 ticks|
|12|8|u32|六轴 published_us|
|16|12|f32|六轴 dt_s，秒|
|20、24、28|16、20、24|3 × f32|加速度 XYZ，m/s²|
|32、36、40|28、32、36|3 × f32|角速度 XYZ，rad/s|
|44|40|u32|六轴 sequence|
|48|0|u64|融合 ticks|
|56|8|u32|融合 published_us|
|60|12|f32|融合 dt_s，秒|
|64、68、72、76|16、20、24、28|4 × f32|四元数 WXYZ|
|80、84、88|32、36、40|3 × f32|重力向量 XYZ，m/s²|
|92、96、100|44、48、52|3 × f32|陀螺仪零偏估计 XYZ，rad/s|
|104|56|u32|融合 sequence|

- ticks 的低 32 位为 IMU 原值。以相邻原值的 uint32 差累加到 64 位，跨越自然回绕。启动时读取有符号 INTERNAL_FREQ_FINE，缓存 `tick_us = 1e6 / (46080 × (1 + 0.0013 × fine))` 及秒/刻度。本板 fine 为 −3，约 21.78636 µs/tick。六轴和融合的相邻间隔分别为 46 和 92 tick，各自计算 dt_s，首帧为 0。序号从 1 开始，各自递增。
- [timebase.h](timebase.h) 在 TIM2 CC1 更新微秒基准。原始计数每 67.109 秒回绕，转换后的 MCU 微秒时间每约 71.58 分钟回绕。published_us 为数据处理完成、快照指针切换前的本地时间。与舵机接收时间同源，用 `uint32_t(new_us - old_us)` 求差。IMU tick 和 MCU 微秒属于两个时钟域，不能直接相减。复位后重新起算。
- [units.cpp](units.cpp) 按二进制浮点尾数乘积及一次最近偶数舍入换算。加速度 0.244 mg/count、重力 0.061 mg/count，乘 0.001 × 9.80665 转成 m/s²。角速度 35 mdps/count、零偏 4.375 mdps/count，再从 °/s 转为 rad/s。
- 保留芯片原生右手坐标系。SFLP 输出 binary16 的 XYZ，扩展到 float32 后恢复 W。若舍入使 XYZ 平方和大于 1，归一化 XYZ 并取 W=0，否则 W 为剩余量的平方根。与上一帧点积为负时整体反号。采用 Hamilton 四元数，约定 `v_ref = q ⊗ v_sensor ⊗ q*`。参考系 Z 向上，偏航无绝对北向。重力字段是静止比力参考，理想方向为 `R(q)ᵀ·[0,0,1]`，与物理重力加速度方向相反。零偏为硬件估计。两者独立输出，不从原始六轴扣除。
- 本板有已知 Z 轴约 +0.6 g 的静态偏移，见[六面记录](measurements/six-faces.csv)。固件未引入补偿、人工标定、机身变换、附加滤波或软件融合。偏移会影响姿态估计，使用数据闭环前需评估。
