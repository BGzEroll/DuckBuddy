# Orange Pi A733 硬件访问

仅用于 Orange Pi Zero 3W 的 6.6.98-sun60iw2 BSP 和已验证的 [UART7 设备树覆盖层](../code/orangepi/driver/pdb-uart7.dts)。Linux 内核模块使用内核 C API，ARM 应用、E902 和 PDB 仍为 C++。

有关调频与中断延迟、UART 接收方案、异构计算和整机并发基线，见 [A733 平台能力报告](ORANGEPI_CAPABILITIES.md)。本文描述主线的安装和使用方法。

## 所有权

- 正式模式由 pdb-uart7.service 在启动时将 7080000.uart 从 uart-ng 移交给 pdb-uart7。BSP 的设备目录为 7080000.uart，绑定操作使用驱动设置的 init_name，即 uart-ng7。此时 ttyS7 不存在。服务只绑定设备，不产生总线流量。
- `/dev/pdb-uart7` 只允许一个打开者。一个 write 对应一个不超过 288 B 的完整 DMA 描述符，发送完成回调仅归还缓冲区。用户态必须等到收到并验证网关的完成帧才可再次发送。RX 由硬件水位和字符超时中断推进。水位触发时保留最后一字节以确保整倍数包也有超时中断，内核按接收事件唤醒用户态。4 KiB RX FIFO 与原 tty 的 TX 环无关。
- 实验模式下驱动取得时钟、复位和引脚后不申请 Linux UART IRQ 或 DMA。仅创建 root 专用的 /dev/pdb-e902，由 [实验加载器](E902.md) 负责文件生命周期。退出后须切回 arm。切换时先停止应用并核实卸力。设备仍打开时不得强制卸载。
- `sudo select-uart7 stock` 归还原厂 tty 驱动，`sudo select-uart7 arm` 恢复正式模式。要取消开机绑定，执行 `sudo systemctl disable pdb-uart7.service` 后切回 stock。设备树覆盖层独立于模块，移除时先切回 stock，在 /boot/orangepiEnv.txt 的 user_overlays 中仅删除 pdb-uart7 一项，重启生效。内核升级时必须为新内核重建模块。

## 内核模块与设备树

以下构建命令从仓库根目录执行。

开发机使用匹配板上内核的 headers-current-sun60iw2 1.0.2 包及 AArch64 交叉 GCC。板上 /opt 的头文件包内 fixdep 和 modpost 是 x86-64 程序，解包到开发机编译。KDIR 指向解包后的目录。

```sh
make -C code/orangepi/driver ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- KDIR=/path/to/linux-headers-6.6.98-sun60iw2
dtc -@ -I dts -O dtb -o code/orangepi/driver/pdb-uart7.dtbo code/orangepi/driver/pdb-uart7.dts
```

将两个产物连同 [select-uart7](../code/orangepi/tools/select-uart7) 和 [pdb-uart7.service](../code/orangepi/driver/pdb-uart7.service) 按相同相对路径放到板上。在板上仓库根目录执行以下命令。先核实 `uname -r` 与 `modinfo -F vermagic code/orangepi/driver/pdb_uart.ko` 匹配，确认 UART7 空闲。

```sh
sudo install -D -m644 code/orangepi/driver/pdb-uart7.dtbo /boot/overlay-user/pdb-uart7.dtbo
```

在 `/boot/orangepiEnv.txt` 保留其他配置，确认 `overlays` 包含 `uart7`，`user_overlays` 包含 `pdb-uart7`。首次启用或更新覆盖层后重启。已使用相同覆盖层时无需重复操作。

```sh
sudo install -D -m644 code/orangepi/driver/pdb_uart.ko /lib/modules/$(uname -r)/extra/pdb_uart.ko
sudo install -m755 code/orangepi/tools/select-uart7 /usr/local/sbin/select-uart7
sudo install -m644 code/orangepi/driver/pdb-uart7.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now pdb-uart7.service
```

驱动仅用于此板的非控制台串口。不要移植到其他物理地址、时钟或内核。正常模式 measure 关闭。台架加载时传入 measure=1 才启用 hrtimer 采样 USR.BUSY，首次约 5 µs 后检查，未置位时约每 4 µs 再检查，最长约 100 µs。该时间只代表首次观察到忙的时刻。禁止同步等 BUSY，BSP DMA 使用 tasklet 发起，等待会干扰它的调度。

## ARM 用户态接口

Zero 3W 通过 HAT 连接 PDB，Linux 端口为 `/dev/pdb-uart7`。已验证上层端实际约 1.042 Mbps，PDB 和舵机保持 1 Mbps。两端偏差约 4.17%，接收容差有限，不应据此推断其他板卡或线束也可稳定运行。

C++ [Hardware](../code/orangepi/io/pdb.h) 通过 info、health、read_imu、exchange 和 access 访问设备。周期中由 [Periodic](../code/orangepi/io/periodic.h) 独占链路，submit 只对下一拍有效，latest 非阻塞取得新周期结果，wait 可等待通知。检查 outcome.returned、outcome.result 和 outcome.transmitted 后再使用最新完整快照。没有新目标时上层仍可发起只读授权，PDB 不重放旧目标。先停止周期再单独配置或卸力。链路对象须比使用它的 Hardware 和 Periodic 存活更久。

[Uart](../code/orangepi/io/uart.h) 打开设备，构造 `Hardware hw(port.link())`，调用 `hw.init(ids, count)` 检查 INFO 与 ID 列表。只有台架工具采用 100 至 86 的固定 ID，每支 5 台，分别接 J4、J6、J7。独立读取 IMU 可用 `hw.read_imu()` 和 `hw.latest()`。各类反馈的时间和序号分别更新，见 [Gateway](GATEWAY.md#exchange)。

在板上仓库根目录运行。也可以在开发机指定 `make -C code/orangepi CXX=aarch64-linux-gnu-g++`，将生成的工具连同脚本按原目录结构复制到板上。构建时保留仓库内的 `code/protocol/` 与 `code/orangepi/` 相对位置。

```sh
make -C code/orangepi -j2
cd code/orangepi/tools
./build/test-io read:6:2:0:1:100
sudo ./run-io.sh arm read 200 0 2
```

顺序执行同步和异步只读检查。第一条测试命令读取设备信息、诊断和 100 组反馈。第二条在独立线程调度 200 次交换，脚本临时设置 IRQ 亲和性、CPU 策略与唤醒延迟要求。核对 `status`、`result`、`received`、`gaps` 和 `missing`。测量口径见[异步调度记录](measurements/orangepi/README.md)。
