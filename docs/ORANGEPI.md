# Orange Pi Zero 3W 硬件访问

A733 使用原厂 SCP 和 `6.6.98-sun60iw2` BSP。UART7（07080000h）经 PL2/PL3 和 HAT 接单线总线。R-APBS1 与 R-TWI 共用时钟，保留 24 MHz。驱动核对时钟并读回 DLL=3、DLH=0，按 16 倍采样得到 500000 bps。不要在运行中调整共享时钟或全局 PLL。

## 构建与首次安装

开发机从仓库根目录执行。KDIR 指向与板端内核版本和配置对应、可在开发机运行构建工具的 BSP 头文件目录。默认使用 aarch64-linux-gnu 工具链，在 AArch64 主机上使用原生工具链。

```sh
make -C code/orangepi -j
make -C code/orangepi/driver KDIR="$KDIR"
dtc -@ -I dts -O dtb -o code/orangepi/build/pdb-uart7.dtbo code/orangepi/driver/pdb-uart7.dts
```

将 driver 下的 pdb_uart.ko、select-uart7、pdb-uart7.service 和 build 下的 pdb-uart7.dtbo 复制到板端独立目录。先确认整机固定、运动自启动已禁用、设备无人使用，保留已有有效备份。核对 uname、vermagic 后在该目录安装。

```sh
uname -r
modinfo -F vermagic ./pdb_uart.ko
sudo install -m644 pdb-uart7.dtbo /boot/overlay-user/pdb-uart7.dtbo
sudo install -Dm644 pdb_uart.ko /lib/modules/$(uname -r)/extra/pdb_uart.ko
sudo install -m755 select-uart7 /usr/local/sbin/
sudo install -m644 pdb-uart7.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable pdb-uart7.service
```

在 /boot/orangepiEnv.txt 的 overlays 中保留 uart7，user_overlays 中加入 pdb-uart7，其他项保持原值。设备树更新后受控重启。服务只绑定设备，正常使用时 ttyS7 不存在。内核升级时重新构建模块。

```sh
sudo dmesg | grep 'pdb-uart7 uart-ng7'
sudo grep -E 'r-apbs1|r-uart0|r-twi' /sys/kernel/debug/clk/clk_summary
cat /sys/module/pdb_uart/refcnt /sys/module/pdb_uart/parameters/rx_dma
```

## 访问与安全边界

驱动原子独占 /dev/pdb-uart7，用户态另取 flock。运行程序与维护工具必须互斥。入口检查 /run/duckbuddy-enable-motion 不存在，同时检查 /dev/shm/duck-policy.transaction 和 /run/duck-gateway/transaction。前一个事务标记在提交 TX 前置为一字节，完整确认回复后清零。不要删除非空标记或靠重开串口假定交接完成。

[发送白名单](../code/orangepi/driver/allow.h) 同时用于 C++ 和内核 DMA 出口。默认拒绝所有舵机写入。每次独占打开重新授权，运动会话仅放行[规定的 RAM 写帧](PROTOCOL.md)，同时拒绝 PDB 维护指令。

TX 每次提交单个连续描述符，最大 288 B。DMA 完成只归还缓冲区。RX 先行启动，一字节水位，16 KiB 单描述符 BMODE 环。100 µs 定时器按 residue 取实际进度，送入 4 KiB kfifo。关闭时取消定时器并同步终止 DMA。厂商控制器保留扩展描述符引用，其内存随提供者生命周期释放。

本实验分支中，原持有者可显式调用 robot_recover_read 恢复零字节读超时、本驱动在复制请求和提交 DMA 前返回的读 EBUSY，以及 15 轴周期反馈全部收齐、帧头长度及 ID 顺序正确、状态字全零、仅校验和错误的读取。错误反馈整拍丢弃。驱动核实 TX DMA 回调已过至少 70 ms、USR.BUSY 清零、LSR.TEMT 置位、RX FIFO 和软件队列为空，再恢复接收并用新序号检查 PDB。失败的周期保持无效，不自动补发。调试持有者只对周期采样启用这条恢复路径。写操作、写后回读未确认、部分应答和未知事务仍按故障处理，不清标记、不重发。已持力的独占会话在恢复读取前后保留原目标，不凭恢复结果启动动作。带力时不新开普通控制会话或进入维护。

## 50 Hz 整机接口

应用只需 [robot.h](../code/orangepi/io/robot.h) 和 `build/libio.a`。C、C++17 与 Rust FFI 共用一个不透明会话，结构按目标平台 C ABI 对齐，Rust 对应 `#[repr(C)]`，静态链接顺序为 `-lio -lstdc++ -lm`。不要把这些结构作为线格式。

**升级须配套更新 PDB APP、libio.a、libpdb.so 与 pdbctl。** 快照按长度区分，错配会导致事务失败。robot_imu 移除 dt_s 和 raw_gravity，连带改变 robot_sample 的 ABI。AArch64 上这两个结构分别从 216、968 B 缩至 200、952 B。函数调用不变，调用方和语言绑定须按新 robot.h 更新并重新编译、链接。

一个控制线程独占会话。`robot_read` 首次立即执行，之后按 Linux 单调时钟的绝对 20 ms 节拍等待，跳过错失的周期。舵机和 IMU 均按 50 Hz 读取，每拍先同步读取 15 台的 56 起 15 B，再读 92 B IMU，转换后交给上层。上层在同一线程内计算并提交，不再定时等待。下面的示例会写目标，不能当作只读测试。

```cpp
#include "robot.h"

// 在已授权、已接管的控制线程中调用。返回值交给上层处理。
int32_t step(robot_session *s)
{
    robot_sample x{};
    int32_t rc = robot_read(s, &x);
    if(rc != robot_ok)
    {
        return rc;
    }
    double q[robot_axes];
    for(uint32_t j = 0; j < robot_axes; ++j)
    {
        q[j] = x.joints[j].position; // 占位计算，替换为上层输出
    }
    return robot_write(s, x.tick, q);
}
```

```sh
aarch64-linux-gnu-g++ -std=c++17 -O3 -Icode/orangepi/io -c step.cpp
# 与调用方一起链接 code/orangepi/build/libio.a
```

1. `robot_init()` 无参数，调用方需使用新头文件重编。初始化失败返回空指针。默认只读，盘点身份、锁、位置模式与卸力状态。维护时单独使用 [pdbctl](IAP.md)。
2. 需要运动时，首拍前显式调用 `robot_authorize(s)`，检查返回 `robot_ok`。只授权本次独占会话，按原路径尝试将调用线程设为 SCHED_RR 10。它不会写舵机。
3. 只使用返回 `robot_ok` 的读取结果。姿态累计 25 个有效样本后 `ready` 置位。需要接管时，在读写之间用 `robot_set_torque(s, mask, kp)` 指定整组期望上力位。kp 是按下表排列的 15 个 uint8_t 原始比例增益，调度由上层决定。新轴先写增益并回读，重新采样，复采的新增轴位置也须通过接管行程判据，在 16 ms 窗口内按这份实测位置预填，再写扭矩并回读。接管使用已有下垂余量，常规写入不使用该余量或起坐专用放宽。
4. `robot_set_gain(s, kp)` 只改已上力轴并回读。每拍仅消费一次 `robot_write`，输入 15 个有限弧度值，未驱动轴可填实测值，组合判断直接使用当拍实测姿态。下发前处理髋膝踝、双足、头壳、喙和俯仰架间隙。仅调整并发送掩码内的轴。组合边界向内取可发送的位置码，单轴仍取最近码。已有被动冲突允许无关动作和退出冲突。若主动目标会新增或加剧干涉且无法避让，返回 robot_denied，不发目标。主动嘴兼顾当前和目标开度，被动嘴使用实测开度。
5. 低头与支撑动作归上层。颈部仍在高位时禁止卸颈。底层按躯干俯仰与颈角、点头角、屈膝、重力方向、角速度和头颈速度连续 15 拍判定 `head_low`，迟帧、读取失败或跳过控制拍会打断计数。移除颈位时要求本拍仍有效，距采样起点不超过 20 ms。此值只能估计低位稳定，不能证明实体支撑。上层确认支撑后，在读写之间以 `robot_set_torque(s, 0, nullptr)` 释放并检查回读结果。
6. `robot_shutdown(s)` 销毁会话，绝不自动卸力。已卸力时复核所有 ID，成功返回 `robot_ok`。仍持力返回 `robot_held`。停止发送、超时或进程退出均不代表卸力。异常时先支撑实体，保留事务现场。

|返回值|含义|
|---|---|
|robot_sent|本拍目标已排空。不能据此认定关节到位|
|robot_prefilled / robot_idle|本拍已预填实测位置 / 无上力轴，未再发送常规目标|
|robot_deferred|本拍增益回读成功，超过采样起点后 17 ms，保持原目标。下拍重新读算|
|robot_late / robot_expired|完整采集超过 20 ms，记住序号但废弃本拍 / 目标过期或已消费|
|robot_denied / robot_error / robot_unknown|权限或条件不符 / 读写或反馈错误 / 事务或扭矩未确认。不要重放。运动异常即停止本轮控制|

`robot_get_status` 不触发通信。sent 是按实际发送计数量化后的弧度，sent_tick、sent_mask 对应最近一笔目标。混合增减轴先释放再接管，接管失败时已确认的释放仍然生效。torque 表示已确认上力，uncertain 标识扭矩未确认，blocked 表示总线交接未完成。joints 的 target 是舵机回读，position 才是实际位置。

## 本机标定与坐标

|数组下标、掩码位|舵机 ID|CAD / MJCF ctrl 下标|关节顺序|
|---|---|---|---|
|0–4|10–14|0–4|左髋偏航、侧摆、俯仰、膝、踝|
|5–9|20–24|10–14|颈俯仰、点头、头偏航、头侧摆、嘴|
|10–14|15–19|5–9|右髋偏航、侧摆、俯仰、膝、踝|

- 固定映射及实测端点见 [servo.cpp](../code/orangepi/io/servo.cpp)。15 轴均以零位架 2048 为零，正向计数递减，4096 计数一圈。硬件中位已校正，不叠加旧偏移。CAD 站姿与此零点不同。拆换舵机后须重新核对对应轴。全轴掩码 0x7fff，实验策略的 0x7dff 排除了嘴。
- 反馈为当拍 rad、rad/s、带符号 mA、V、°C 和有符号负载计数。电流方向按寄存器，速度方向按关节。模型需要的上一拍速度、电流绝对值和观测加工归调用方。
- [imu.cpp](../code/orangepi/io/imu.cpp) 保留原始传感器值与 SFLP 零偏。安装变换为 y,x,−z，角速度仅扣偏一次。[旧板六面记录](measurements/pdb/six-faces.csv)仅供历史对照。q 为躯干到参考系的 wxyz，gravity 为世界向下单位向量投影到躯干系。该向量由安装变换后的 SFLP 四元数计算。
- start_ns、servo_ns、finish_ns 属于 Linux。snapshot_us、published_us 是 MCU 的 32 位微秒，按无符号差计算年龄。ticks 是 IMU 展开的采样计数。tick_us 从初始化时的一次 CONFIG 读取并缓存。用 tick 与 request 追溯控制拍和请求，不能跨时钟域直接相减。

标定依据为实验分支 [joints.csv](https://github.com/BGzEroll/DuckBuddy/blob/7a5358c24f88747625299b7559e58faaaecda088/docs/measurements/direct/joints.csv) 和 [center.csv](https://github.com/BGzEroll/DuckBuddy/blob/7a5358c24f88747625299b7559e58faaaecda088/docs/measurements/direct/center.csv)。该分支四组历史记录共 1199 帧、16786 个主动轴位置码。以最终位置码复算组合间隙，原本可行的 680 帧全部保持原码。其余 519 帧修正颈部 63 处、膝 323 处、髋侧摆 225 处、髋偏航 111 处。其中 716 处只变动一码，另 6 处因双足间隙改用最终姿态计算而变动 2–33 码。此处为离线回放，实机只读时延见[同步周期](ORANGEPI_CAPABILITIES.md#三种时间尺度)。
