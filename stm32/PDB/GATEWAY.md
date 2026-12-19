# PDB 授权总线 v2

Orange Pi、PDB 及舵机共用单线。上层发送一条请求，停止发送并持续接收，PDB 只在校验通过后取得这次访问权。PDB 可以发出多条飞特指令，最后发送唯一的完成帧，硬件 DE 在停止位结束时释放，USART TC 恢复监听。上层收齐并校验对应操作码和序号的完成帧后才能发下一条请求。同一时间仅一笔在途。这里的授权是总线所有权协议，不做身份认证。

物理上仍会旁听到舵机报文。正式接口只识别 D5 52 开头、长度、地址、操作码、序号和 CRC 全部匹配的完成帧。没有合法完成帧时链路所有权不明，当前 Hardware 实例停止授权，必须检查总线及设备状态，不自动重发。校验失败的授权不触发任何发送。参数不合法时返回错误。

## 帧格式

1 Mbps 8N1。小端，CRC 除外。前缀 4 B 为 D5、类型（请求 51h，完成 52h）、线上总长度低 7 位、高 7 位。长度含前缀。香橙派在帧前另发一个 00h 换向字节，不计入长度和 CRC。PDB 接受换向字节为 00h、80h 或省略。单条请求小于 288 B，完成帧不超过 1418 B。请求用一次连续发送，IDLE 中断核对 DMA 实收长度，短于声明值时继续接收，5 ms 超时丢弃残帧。

正文后附 CRC-16/CCITT-FALSE，大端，多项式 1021h、初值 FFFFh、不反射、无结尾异或，仅覆盖未编码正文。正文和 CRC 一起采用反相 COBS，即逐字节取反、标准 COBS 编码（无终止符）、结果再逐字节取反。整帧无 FF，避免触发舵机的 FF FF 帧头。参考 [C++ 编解码](host/codec.h)。

请求正文依次为地址 200（C8h，保留）、操作码 u8、请求序号 u16、参数。表中参数除标注外均为 u8，寄存器地址为十进制。

|操作码|参数|作用|
|---|---|---|
|01h|ID|单播 Ping|
|02h|ID、起址、长度|读 1…253 字节|
|03h / 04h|ID、起址、等 ACK、数据|写 / 暂存 REG_WRITE，1…252 字节|
|05h|ID、等 ACK|ACTION 执行暂存，广播用 FEh|
|20h|EXCHANGE|先写后读，再返回完整 IMU|
|21h|INFO，无参数|完成帧头后为版本 2、最大设备数 15、最大回复 u16、舵机波特率 u32|
|22h|HEALTH，无参数|五个 u32，MCU 当前 µs、成功交换数、请求失败数、六轴及融合序号|
|11h|无|读取两路最新 IMU|
|12h|ID、寄存器、值|卸力检查、按需解锁、写入、锁定和验证。支持主 ID 5、应答等级 8、模式 33|
|82h|起址、宽度、数量、ID 列表|SYNC_READ|
|83h|起址、宽度、数量、多条 (ID、数据)|SYNC_WRITE|

批量操作为 1…15 只，单播 ID 在 0…253 内。SYNC_READ 每台数据宽度 L 满足 N × (L+7) + 8 ≤ 1418 且 N × (L+5) ≤ 1380，可一次授权读取 15 台的地址 0…86。实测长应答间隙会收窄，网关将单条 SYNC_READ 的应答限制到 420 B，超出时按列表分组，全部成功后统一回复。SYNC_WRITE 受飞特一字节 LEN 约束，N × (L+1) ≤ 251。寄存器范围不可越过 255。仅访问 HD-1910 实际支持的区间。上层应确保 ID 唯一、设备与应答配置匹配。不可广播改号。等级 1 的单播写需要等 ACK，等级 0 的写以及广播不等 ACK。无应答写只验证本机回显与 USART TC，动作是否执行要读回。**实测 Mode 0 下发送地址 42 的位置目标本身就会使能扭矩**，即使目标与当前位置相同。写之前先确认当前位置、速度、电流及机械条件。停机时先停止发送目标，再写 40 为 0，逐只核对。失联时本固件没有自主控制权，不能代替外部断电和停机措施。

### EXCHANGE

参数为 `<BBHHB`、N 个 ID 和本轮有变化的目标列表。小端，N 为 1…15，所有掩码的位 i 都对应请求列表下标 i。PDB 不保存 ID 映射、关节方向或机械零点。

|参数|语义|
|---|---|
|高频宽度与低频选择 u8|低四位为 2、4、6 或 15。从 56 开始读每台的位置，依次可增加速度、负载或全部字段。bit4 指定低频只读电流，其余位为 0|
|写宽度 u8|0 不写，1 扭矩开关，2 位置，6 位置 + 限流 + 限速，7 在六字节前加加速度|
|写掩码 u16|每个置位的 ID 对应一项，按下标递增排列。位置、限流、限速为三个小端 16 位原始计数|
|低频掩码 u16|置位设备另读 62…70，或仅 69…70。高频为 15 时应为 0|
|N u8|紧随其后的单播 ID 数，ID 不重复|

一笔授权依次执行可选 Sync Write、全部 N 台高频 Sync Read、选中设备的低频 Sync Read、取最新两路 IMU、返回完成帧。写完成以 USART TC 和回显为准，不能代表舵机内部已经执行目标。实际目标和运动状态以之后的读回为准。写成功而读失败时可能已经上力。紧急停机及断线处理须由更高层设计，通信断开后无法保证卸力。

推荐 100 Hz 使用两字节位置，6 B 高频，轮换两台 9 B 低频。全部 15 台位置更新时含换向字节共 64 B，典型回复 315～316 B。低频在每台上交替间隔 7 或 8 周期，约 13.33 Hz。少写目标时，应用显式提供变化掩码，PDB 不推算变化。需要先读再写时用两笔授权。

### 完成帧

正文头采用 Python struct 格式 `<BBHBBIIHBBB`，随后为设备记录和可选 IMU。

|偏移|字段|
|---|---|
|0…3|地址 200、原操作码、原序号|
|4…5|结果、舵机错误字。结果为 0 成功，1 参数错误，3 超时，4 回显不符，5 线路错误，6 帧错误，7 校验错误，8 设备报错，9 带力拒写配置，10 回读不符|
|6…9|授权帧 RX IDLE 入口的 MCU 微秒时间|
|10…13|EXCHANGE 成功组序号，失败不递增。通用 56…70 同步读使用独立序号|
|14…15|更新掩码，位 i 对应本次读列表的第 i 项。全组通过才发布，失败为 0|
|16…18|记录数、单台数据宽度、标志（bit0 已附 IMU）|

EXCHANGE 头后固定追加 5 B。依次为已发送写掩码 u16、已更新低频掩码 u16、低频宽度 u8。跟随 N 条高频记录，再按掩码从低到高排列低频记录，最后附完整 IMU。每条记录为本包 RX DMA TC 中断入口 µs u32 和等宽原始载荷，不重复 ID。失败不发布部分数据。高低频时间分别保留，不能用整组结束时间替代。

通用读操作的每台记录为 ID u8、本包 RX DMA TC 中断入口时间 u32、原始数据。最后一条的时间即整组完成时间，含 IRQ 响应误差，舵机内部采样时间未知。独立读有 1 条，写和 Ping 无记录。读取 56…70 时偏移 0/2/4 为位置、速度、负载，6/7/8/9/10 为电压、温度、暂存、状态、运动标志，11/13 为目标位置和电流。负载符号位 bit10，其他有符号字为 bit15，均为符号加幅值。位置乘 2π/4096 得 rad，速度乘 0.732×2π/60 得 rad/s，电压乘 0.1 得 V。电流保留计数，旧工程估值 0.65 mA/count 与表中 6.5 mA/count 不一致，未独立标定，不用于推算力矩。

IMU 为 108 B，包含 float32 微秒/刻度、六轴 `<QI7fI`、融合 `<QI11fI`。每组依次包含扩展 IMU tick、MCU 发布 µs、同类采样 dt 秒、物理量、独立序号 u32。六轴依次为加速度 xyz 和角速度 xyz。融合依次为四元数 wxyz、重力 xyz、零偏 xyz。单位为 m/s²、rad/s。两路任一首帧未到时 IMU 标志为 0。序号未变代表重复获取同一次发布。MCU 微秒时间作 uint32 无符号差。

## Orange Pi UART7 对接条件

[Orange Pi 6.6 BSP 设备树](https://github.com/orangepi-xunlong/linux-orangepi/blob/orange-pi-6.6-sun60iw2/arch/arm64/boot/dts/allwinner/sun60iw2p1.dtsi#L1729-L1742) 将 UART7 映射到 0x07080000，compatible 为 allwinner,uart-v100，64 字节 FIFO，默认 fake_tx/fake_rx。[R_CCU](https://github.com/orangepi-xunlong/linux-orangepi/blob/orange-pi-6.6-sun60iw2/bsp/drivers/clk/sunxi-ng/ccu-sun60iw2-r.c#L30-L36) 的 r-uart0 来自 r-apbs1，父源候选 dcxo、rtc32k、iosc、pll-peri0-200m、pll-ref，寄存器偏移 0x10。该时钟也供 R_UART1 和多个 R_TWI 使用，改动前要核对这些消费者。

[串口驱动](https://github.com/orangepi-xunlong/linux-orangepi/blob/orange-pi-6.6-sun60iw2/bsp/drivers/uart/sunxi-uart-ng-core.c#L1080-L1088) 用 uart_get_divisor 和 DLL/DLH，未发现分数分频配置。[A733 串口讨论](https://lkml.indiana.edu/2610.0/09099.html) 指出 0xC0 对应 RS485 控制，不能当作通用 DW UART 的 DLF。24 MHz / 16 / 2 = 750 kbit/s，分频 3 得 500 kbit/s。1 Mbps 需稳定的 16 MHz 整数倍，200 MHz 用整数分频 12 或 13 再除以 16 分别约为 1.042 和 0.962 Mbps。本机保留 200 MHz / 12。

### 已验证的 Zero 3W 配置

本次已在 A733 Orange Pi 6.6.98-sun60iw2 上安装 [pdb-uart7.dts](host/pdb-uart7.dts) 对应覆盖层，开机生效。只增加 user_overlays 条目，保留系统原有 uart7 及其他覆盖层。UART7 使用 TX DMA、RX 中断，r-apbs1 及 r-uart0 为 16666667 Hz。专用驱动直接设置 DLL=1，实际约 1041667 bit/s。PDB 和舵机仍为 1 Mbps，存在约 4.17% 偏差。BSP 对该时钟有范围告警，不能将短测结果作为量产容差结论。

### 原生 C++ 接口

[Hardware](host/pdb.h) 管理配置、解析和最近完整状态。[Periodic](host/periodic.h) 提供 100 Hz 异步运行。两者由同一个应用线程操作。链路先构造、最后析构。正式后端为 [Uart](host/uart.h)，由专用驱动接管 UART7。仅在受控实验中替换为 [E902 Loader](e902/loader.h)，其余调用相同。

以下示例不写目标，应用可以随时提交和取样。没有新结果时可继续其他工作，不应在空循环里反复查询。

```cpp
#include "uart.h"
#include "periodic.h"

int observe() {
    pdb::Uart port;
    pdb::Hardware io(port.link());
    uint8_t ids[15];
    for (unsigned i = 0; i < 15; ++i) ids[i] = 100 - i;
    if (!port.open_port() || !io.init(ids, 15)) return 1;
    pdb::Periodic loop(io);
    if (!loop.start()) return 2;
    pdb::Cycle cycle;
    for (unsigned k = 0; k < 100; ++k) {
        cycle.slow_mask = (1u << ((2*k)%15)) | (1u << ((2*k+1)%15));
        auto ticket = loop.submit(cycle);
        if (!ticket) return 3;
        // 此处可以计算。只想非阻塞取最新值时用 loop.latest()。
        if (!loop.wait(50) || io.result) return 4;
        const auto &state = io.latest();
        // loop.timing.ticket 标识实际消费的请求。state.items、axes 和 fusion 为本次状态。
        (void)state;
    }
    return loop.stop() ? 0 : 5;
}
```

1. 未启动周期任务时，用 io.init、info、health、read_imu、exchange 和配置接口同步访问。每次只允许一笔在途。开始周期会话后，专用线程或 E902 独占端口，直到 stop 完成本轮交接。先停止周期再单独配置或卸力。**停止周期本身不会卸力**。
2. start 建立一个持续的只读授权会话，执行端按绝对时间每 10 ms 发一条实际授权帧。submit 为下一拍生成目标和读取范围，返回本地票号，不等待 UART。同拍多次投递取最新。未赶上该拍的写入不补发，没有新命令时默认只读 6 B 和 IMU，票号 0，低频保持原时间。应用要维持低频轮换时也必须持续投递。PDB 未得到线上请求不会自行发起操作。
3. ARM 侧命令和返回各两个静态槽。生产者写非活动槽后用 release 发布序号，消费者 acquire 取得序号，读完再核对。E902 通过 SRAM 屏障和消息箱通知，Linux 线程使用同一交接结构及 eventfd。latest 只消费最近结果，慢消费者可能跳帧，wait 只在调用方明确选择时等待。tick 为本地调度序号，对应低 16 位的线上请求序号，反馈 sequence 为 MCU 的 32 位成功计数。三者与票号分开。
4. 周期及同步交换都用 io.outcome 查看最近一次完成结果。returned 表示收到合法完成帧，sequence 为本次请求号，transmitted 是已发到 USART TC 的目标掩码。回显错误或后续读失败也可能非零。它不证明舵机收到或执行。错误时不替换最近成功状态，旧状态的 written 和 updated 不能当作本轮结果。result=255 表示没有确认交接，写入情况未知，禁止继续发包。异步出错后停止排程，先取结果并调用 stop。
5. 应用可以在收到第 k 拍反馈后迅速准备 k+1 目标。需要超过当前 I/O 余量的计算时，先预填第二拍，随后 k 拍结果用于计算 k+2 目标。实际延迟见[测量记录](measurements/async.md)。应用对 io.latest() 的借用在下一次成功发布前有效，跨线程或跨更新使用需复制。

- 首次位置写入前先核实模式、当前实际位置和活动空间。limits(mask, limit_raw, speed) 单独设置限流计数与限速 rad/s。torque(mask, enable) 独立控制力矩。mode(id, value) 仅在卸力下改配置。通用事务用 access，参数按表格定义，响应指针仅在下次请求前有效。
- 正常目标通过 cycle.update、write_mask、goals[i] 提交。位置 rad，速度 rad/s，电压 V，温度 °C，负载及电流保留有向计数。限流和加速度为原始参数。Cycle 默认不写，Update::position 只发送位置，Update::goal 和 ramp 更新更多参数。Update::torque 时 torque_mask 中置 1 表示使能。
- 每条反馈的 fast、speed_stamp、load_stamp、slow、current 各自记录接收 µs 与更新组序号。slow_updated 和 current_updated 独立标记本轮更新。首次有效数据前时间与序号为 0。INFO 和 HEALTH 用 info、health 查询。主机不解析、不合并飞特帧。当前硬件不再使用 AA 首字节替换。
- 香橙派部署目录为 `~/duckbuddy-pdb/host`。只读执行 `sudo ./run-io.sh arm read 200 0 2`。参数依次为后端、操作、周期数、模拟计算 µs 和每拍轮换台数。hold 和 move **均会主动上力**，仅限确认空载、无遮挡的台架。非零负载基准为跨拍计算，实际控制算法应自行安排目标生效时隙。程序退出后恢复调频、延迟及 IRQ 设置。原同步测试入口 `./build/test-io read:6:2:0:1:100` 仍可用。
- 以 C++17 和 -pthread 编译 host/pdb.cpp、host/periodic.cpp 和 host/uart.cpp，使用 E902 时加 e902/loader.cpp。保留上级 imu.h 与 e902/shared.h。开机服务仅绑定驱动，不启动测试、周期访问或上力。

### 在同版本系统复现

先核对设备树为 sun60i-a733-orangepi-zero3w、BSP 时钟 ID 和 DMA 请求 50，确认 uart7 已启用。检查现有 user_overlays 后编译安装。不要在本次已配置的系统重复添加。

```sh
dtc -@ -I dts -O dtb -o pdb-uart7.dtbo pdb-uart7.dts
sudo install -D -m 644 pdb-uart7.dtbo /boot/overlay-user/pdb-uart7.dtbo
```

在 /boot/orangepiEnv.txt 的 user_overlays 列表追加 pdb-uart7，如原来没有该行则加 `user_overlays=pdb-uart7`，重启。先核对 /sys/kernel/debug/clk/r-apbs1/clk_rate，再按[驱动部署说明](host/driver/README.md)安装服务。正式后端使用 /dev/pdb-uart7，原 ttyS7 在驱动独占时不可用。撤销时先停用驱动服务，再移除覆盖层列表项并重启。当前板保留原配置副本 /boot/orangepiEnv.txt.pdb-original。没有设置开机自动访问或自动上力。
