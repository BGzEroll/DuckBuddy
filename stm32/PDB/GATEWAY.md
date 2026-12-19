# PDB 授权总线 v1

Orange Pi、PDB 及舵机共用单线。上层发送一条请求，停止发送并持续接收，PDB 只在校验通过后取得这次访问权。PDB 可以发出多条飞特指令，最后发送唯一的完成帧，硬件 DE 在停止位结束时释放，USART TC 恢复监听。上层收齐并校验对应操作码和序号的完成帧后才能发下一条请求。同一时间仅一笔在途。这里的授权是总线所有权协议，不做身份认证。

线上有飞特原始收发和完成帧，部分主机还会收到请求回显。上层按飞特 FF FF 帧头及 LEN 跳过飞特帧，按 D5 51 跳过本机请求回显，只接受 D5 52、地址、操作码、序号、长度及 CRC 全部匹配的完成帧。不能把其中的字节片段或线路暂时空闲当作完成。收不到完成帧时须停止发新事务，确认总线和设备状态后重新同步，不自动重放写操作。CRC 或封装错误的请求不会触发任何发送。语法正确但参数无效的授权会返回错误。

## 帧格式

1 Mbps 8N1。小端，CRC 除外。前缀 4 B 为 D5、类型（请求 51h，完成 52h）、线上总长度低 7 位、高 7 位。长度含前缀。单条请求小于 288 B，完成帧不超过 1418 B。请求用一次连续发送，IDLE 中断核对 DMA 实收长度，短于声明值时继续接收，5 ms 超时丢弃残帧。

正文后附 CRC-16/CCITT-FALSE，大端，多项式 1021h、初值 FFFFh、不反射、无结尾异或，仅覆盖未编码正文。正文和 CRC 一起采用反相 COBS，即逐字节取反、标准 COBS 编码（无终止符）、结果再逐字节取反。整帧无 FF，避免触发舵机的 FF FF 帧头。参考 [Python 编解码](host/gateway.py)。

请求正文依次为地址 200（C8h，保留）、操作码 u8、请求序号 u16、参数。表中参数除标注外均为 u8，寄存器地址为十进制。

|操作码|参数|作用|
|---|---|---|
|01h|ID|单播 Ping|
|02h|ID、起址、长度|读 1…253 字节|
|03h / 04h|ID、起址、等 ACK、数据|写 / 暂存 REG_WRITE，1…252 字节|
|05h|ID、等 ACK|ACTION 执行暂存，广播用 FEh|
|10h|下文 EXCHANGE 参数|独立选择写、读、IMU|
|11h|无|读取两路最新 IMU|
|12h|ID、寄存器、值|卸力检查、按需解锁、写入、锁定和验证。支持主 ID 5、应答等级 8、模式 33|
|82h|起址、宽度、数量、ID 列表|SYNC_READ|
|83h|起址、宽度、数量、多条 (ID、数据)|SYNC_WRITE|

批量操作为 1…15 只，单播 ID 在 0…253 内。SYNC_READ 每台数据宽度 L 满足 N × (L+7) + 8 ≤ 1418 且 N × (L+5) ≤ 1380，可一次授权读取 15 台的地址 0…86。实测长应答间隙会收窄，网关将单条 SYNC_READ 的应答限制到 420 B，超出时按列表分组，全部成功后统一回复。SYNC_WRITE 受飞特一字节 LEN 约束，N × (L+1) ≤ 251。寄存器范围不可越过 255。仅访问 HD-1910 实际支持的区间。上层应确保 ID 唯一、设备与应答配置匹配。不可广播改号。等级 1 的单播写需要等 ACK，等级 0 的写以及广播不等 ACK。无应答写只验证本机回显与 USART TC，动作是否执行要读回。**实测 Mode 0 下发送地址 42 的位置目标本身就会使能扭矩**，即使目标与当前位置相同。写之前先确认当前位置、速度、电流及机械条件。停机时先停止发送目标，再写 40 为 0，逐只核对。失联时本固件没有自主控制权，不能代替外部断电和停机措施。

### EXCHANGE

参数为 标志（bit0 请求 IMU，bit1 请求共享反馈）、读数量 R、写数量 W、写起址、写宽度、R 个读 ID、W 条 (ID、写数据)。两个列表独立，长度均可为 0。按写、读、取 IMU 的顺序执行。只更新变化项时主机仅列出变更的 ID，PDB 不缓存目标去猜测硬件状态。需要先读后写时上层分两次授权。

- 地址 42，宽 6，按位置、限流、限速三个小端字排列。
- 地址 41，宽 7，最前再加一字节加速度。
- 地址 40，宽 1，独立指定各设备的力矩开关。
- 读固定为 56…70，返回每台 15 B 原始寄存器。期间电压、温度、负载及状态均在线，不为这些字段另发低频请求。

通用编码器默认完整返回，实测板专用的 uart7.exchange 默认共享。使用 `exchange(..., shared=True)` 时，PDB 仍然收齐并校验每一包，只在完成帧返回各 ID 和接收时间，将数据宽度置 0。上层必须同时保留本轮 SYNC_READ 后、完成帧前的每个原始应答，调用 `shared_records(result, responses)` 核对顺序和校验和。缺包时放弃本组，下一事务回到完整回复。本次 Zero 3W 与 HAT 已验证共享直收，见[端到端记录](measurements/uart7.md)。

### 完成帧

正文头采用 Python struct 格式 `<BBHBBIIHBBB`，随后为设备记录和可选 IMU。

|偏移|字段|
|---|---|
|0…3|地址 200、原操作码、原序号|
|4…5|结果、舵机错误字。结果为 0 成功，1 参数错误，3 超时，4 回显不符，5 线路错误，6 帧错误，7 校验错误，8 设备报错，9 带力拒写配置，10 回读不符|
|6…9|授权帧 RX IDLE 入口的 MCU 微秒时间|
|10…13|完整 56…70 同步反馈组序号，其他操作为 0|
|14…15|更新掩码，位 i 对应本次读列表的第 i 项。全组通过才发布，失败为 0|
|16…18|记录数、单台数据宽度、标志（bit0 已附 IMU，bit1 为共享反馈）|

每台为 ID u8、本包 RX DMA TC 中断入口时间 u32、原始数据。最后一条的时间即整组完成时间，含 IRQ 响应误差，舵机内部采样时间未知。独立读有 1 条，写和 Ping 无记录。读取 56…70 时偏移 0/2/4 为位置、速度、负载，6/7/8/9/10 为电压、温度、暂存、状态、运动标志，11/13 为目标位置和电流。负载符号位 bit10，其他有符号字为 bit15，均为符号加幅值。位置乘 2π/4096 得 rad，速度乘 0.732×2π/60 得 rad/s，电压乘 0.1 得 V。电流保留计数，旧工程估值 0.65 mA/count 与表中 6.5 mA/count 不一致，未独立标定，不用于推算力矩。

IMU 为 108 B，包含 float32 微秒/刻度、六轴 `<QI7fI`、融合 `<QI11fI`。每组依次包含扩展 IMU tick、MCU 发布 µs、同类采样 dt 秒、物理量、独立序号 u32。六轴依次为加速度 xyz 和角速度 xyz。融合依次为四元数 wxyz、重力 xyz、零偏 xyz。单位为 m/s²、rad/s。两路任一首帧未到时 IMU 标志为 0。序号未变代表重复获取同一次发布。MCU 微秒时间作 uint32 无符号差。

## Orange Pi UART7 对接条件

[Orange Pi 6.6 BSP 设备树](https://github.com/orangepi-xunlong/linux-orangepi/blob/orange-pi-6.6-sun60iw2/arch/arm64/boot/dts/allwinner/sun60iw2p1.dtsi#L1729-L1742) 将 UART7 映射到 0x07080000，compatible 为 allwinner,uart-v100，64 字节 FIFO，默认 fake_tx/fake_rx。[R_CCU](https://github.com/orangepi-xunlong/linux-orangepi/blob/orange-pi-6.6-sun60iw2/bsp/drivers/clk/sunxi-ng/ccu-sun60iw2-r.c#L30-L36) 的 r-uart0 来自 r-apbs1，父源候选 dcxo、rtc32k、iosc、pll-peri0-200m、pll-ref，寄存器偏移 0x10。该时钟也供 R_UART1 和多个 R_TWI 使用，改动前要核对这些消费者。

[串口驱动](https://github.com/orangepi-xunlong/linux-orangepi/blob/orange-pi-6.6-sun60iw2/bsp/drivers/uart/sunxi-uart-ng-core.c#L1080-L1088) 用 uart_get_divisor 和 DLL/DLH，未发现分数分频配置。[A733 串口讨论](https://lkml.indiana.edu/2610.0/09099.html) 指出 0xC0 对应 RS485 控制，不能当作通用 DW UART 的 DLF。24 MHz / 16 / 2 = 750 kbit/s，分频 3 得 500 kbit/s。1 Mbps 需稳定的 16 MHz 整数倍，200 MHz 用整数分频 12 或 13 再除以 16 分别约为 1.042 和 0.962 Mbps。本机最终改用 200 MHz / 12，实测见下文。

### 已验证的 Zero 3W 配置

本次已在 A733 Orange Pi 6.6.98-sun60iw2 上安装 [pdb-uart7.dts](host/pdb-uart7.dts) 对应覆盖层，开机生效。只增加 user_overlays 条目，保留系统原有 uart7 及其他覆盖层。UART7 使用 TX DMA、RX 中断，r-apbs1 及 r-uart0 为 16666667 Hz。在 Linux 请求 B1000000，实际为约 1041667 bit/s。PDB 和舵机仍为 1 Mbps，存在约 4.17% 偏差。BSP 对该时钟有范围告警，不能将短测结果作为量产容差结论。

[uart7.py](host/uart7.py) 只适配本次 Zero 3W 和 HAT。HAT 在每次发送起点有首字节移位现象，主机提交给 UART 的第一个字节用 AA，实测在 PDB 侧收到的为协议要求的 D5。其余编码和 CRC 均不变。通用编码器不改动此字节。适配器在完成帧校验通过后才复位 tty 发送环，收到原始反馈时逐台验证次序和校验和。当前 HAT 没有请求回显。超时表示所有权不明，请停止发送并检查状态。上力时应断开舵机电源。不要同时启动两个主机程序。

已部署目录为香橙派的 `~/duckbuddy-pdb`。以下命令只读，默认旁听共享反馈。普通运行用 dialout 组权限即可。最后一条临时启用分核与实时调度，实际 Python 程序降回调用用户运行。

```sh
cd ~/duckbuddy-pdb
python3 -B uart7_bench.py --count 100
python3 -B uart7_bench.py --full --count 100
sudo ./run-uart7.sh --hz 100 --count 500
```

**只有空载且已确认运动空间时才用写入选项。** 加 `--hold` 会使 15 台上力并写原位目标，`--partial` 只写第一台。两者正常结束均对 15 台卸力并读回。不要在已安装的承重机构上运行。测试时序不包含应用计算。

应用可直接使用返回字典。例中每条记录为 ID、MCU 接收微秒和 15 字节数据，解码定义见上文。遇到共享包缺失时本次观测无效，只有收到了合法完成帧后才可再发新请求。

```python
from uart7 import open_uart, exchange

with open_uart() as fd:
    data = exchange(fd, 1, range(100, 85, -1))
    print(data["sequence"], data["axes"], data["fusion"])
    for device, received_us, registers in data["feedback"]:
        print(device, received_us, registers.hex())
```

### 在同版本系统复现

先核对设备树为 sun60i-a733-orangepi-zero3w、BSP 时钟 ID 和 DMA 请求 50，确认 uart7 已启用。检查现有 user_overlays 后编译安装。不要在本次已配置的系统重复添加。

```sh
dtc -@ -I dts -O dtb -o pdb-uart7.dtbo pdb-uart7.dts
sudo install -D -m 644 pdb-uart7.dtbo /boot/overlay-user/pdb-uart7.dtbo
```

在 /boot/orangepiEnv.txt 的 user_overlays 列表追加 pdb-uart7，如原来没有该行则加 `user_overlays=pdb-uart7`，重启。核对 /sys/kernel/debug/clk/r-apbs1/clk_rate、/sys/class/tty/ttyS7/device/status 和 ctrl_info。撤销时仅移除该列表项并重启。当前板保留原配置副本 /boot/orangepiEnv.txt.pdb-original。没有设置开机自动访问或自动上力。
