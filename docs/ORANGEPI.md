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

[发送白名单](../code/orangepi/driver/allow.h) 同时用于 C++ 和内核 DMA 出口。只允许合法单播 PING、READ、明确 ID 的 SYNC_READ 和 PDB 帧。舵机写指令可组帧，真实发送被拒绝。

TX 每次提交单个连续描述符，最大 288 B。DMA 完成只归还缓冲区。RX 先行启动，一字节水位，16 KiB 单描述符 BMODE 环。100 µs 定时器按 residue 取实际进度，送入 4 KiB kfifo。关闭时取消定时器并同步终止 DMA。厂商控制器保留扩展描述符引用，其内存随提供者生命周期释放。

普通读取零字节超时后，原持有者可调用 recover_read。驱动核实 TX DMA 回调已过至少 70 ms、USR.BUSY 清零、LSR.TEMT 置位、RX FIFO 和软件队列为空，再恢复接收并用新序号检查 PDB。失败的周期保持无效，不自动补发。坏帧、冲突、扭矩非零或维护交接不明时停止操作，检查现场并重新建立确定的安全会话。

## C++17 接口

`build/libio.a` 用于直接链接硬件访问程序，`build/libpdb.so` 供 [pdbctl](../code/orangepi/tools/pdbctl) 加载。下面是仅依赖静态库的最小只读示例，保存为 read.cpp。

```cpp
#include "periodic.h"
#include <numeric>

int main() {
    direct::hardware hw{};
    direct::servo_ids ids{};
    std::iota(ids.begin(), ids.end(), 10);
    uint8_t regs[direct::count * 71];
    if (!hw.open(ids, regs)) return 1;
    direct::periodic io(hw);
    direct::observation sample{};
    io.start({});
    bool ok = io.wait(sample) && sample.updated == 0x7fff;
    io.stop();
    return ok && hw.finish() ? 0 : 1;
}
```

```sh
aarch64-linux-gnu-g++ -std=c++17 -O2 -Icode/orangepi/io read.cpp code/orangepi/build/libio.a -pthread -o read
```

|接口|语义|
|---|---|
|serial_bus|同步访问、超时恢复和统计。内存中保留 requests、timeouts、checksum_errors、frame_errors、device_errors 与 recoveries。stats 读取驱动中断、硬件 OE、线路错误、软件丢弃、DMA 错误及 RX 字节数|
|servo::frame|原生读写、延迟写及执行、批量目标和同步读写编码，反馈符号位及寄存器见[协议](PROTOCOL.md)|
|hardware|open 核对从机、身份、扭矩和锁，sample 组合反馈和两路 IMU，finish 复核 15 台|
|periodic|独立线程按绝对时间调度。latest 非阻塞，wait 等待新拍。submit 只接受下一拍的有效目标，过期不重放，stop 等当前传输完成|
|observation|检查 valid、updated、slow_mask、tick、skipped 和时间戳。组接收时间是 Linux 收齐时刻，慢字段保留各自更新时间。仅在采集停止后读取共享总线计数|

默认 50 Hz，每台读取 56 起 15 B，再取完整 IMU。典型往返合计约 11.2 ms。100 Hz 拆分读取曾因调度长尾出现超期，未达到稳定验收。正常运行不落盘保存原始通信。用 [IAP 工具](IAP.md) 的 verify 命令可直接执行 IMU 和 15 台舵机只读检查。
