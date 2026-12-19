# A733 UART7 专用 Linux 驱动

仅用于 Orange Pi Zero 3W 的 6.6.98-sun60iw2 BSP 和已验证的 [UART7 设备树覆盖层](../pdb-uart7.dts)。Linux 内核模块使用内核 C API，ARM 应用、E902 和 PDB 仍为 C++。

## 所有权

- 正式模式由 pdb-uart7.service 在启动时将 7080000.uart 从 uart-ng 移交给 pdb-uart7。BSP 的设备目录为 7080000.uart，绑定操作使用驱动设置的 init_name，即 uart-ng7。此时 ttyS7 不存在。服务只绑定设备，不产生总线流量。
- `/dev/pdb-uart7` 只允许一个打开者。一个 write 对应一个不超过 288 B 的完整 DMA 描述符，发送完成回调仅归还缓冲区。用户态必须等到收到并验证网关的完成帧才可再次发送。RX 由硬件水位和字符超时中断推进。水位触发时保留最后一字节以确保整倍数包也有超时中断，内核按接收事件唤醒用户态。4 KiB RX FIFO 与原 tty 的 TX 环无关。
- 实验模式下驱动取得时钟、复位和引脚后不申请 Linux UART IRQ 或 DMA。仅创建 root 专用的 /dev/pdb-e902，由 [实验加载器](../../e902/README.md) 负责文件生命周期。退出后须切回 arm。切换时先停止应用并核实卸力。设备仍打开时不得强制卸载。
- `sudo select-uart7 stock` 归还原厂 tty 驱动，`sudo select-uart7 arm` 恢复正式模式。要取消开机绑定，执行 `sudo systemctl disable pdb-uart7.service` 后切回 stock。设备树覆盖层独立于模块，移除方法见 [GATEWAY](../../GATEWAY.md)。内核升级时必须为新内核重建模块。

## 构建与部署

本次开发机使用匹配板上内核的 headers-current-sun60iw2 1.0.2 包及 AArch64 交叉 GCC。板上 /opt 的头文件包内 fixdep 和 modpost 是 x86-64 程序，解包到开发机编译。以下命令在 host/driver 内运行，KDIR 指向解包后的目录。

```sh
make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- KDIR=/path/to/linux-headers-6.6.98-sun60iw2
```

将 pdb_uart.ko、select-uart7 和 pdb-uart7.service 放到板上，核实 uname -r 与模块 vermagic 相符，确认 UART7 空闲再安装。

```sh
sudo install -D -m644 pdb_uart.ko /lib/modules/$(uname -r)/extra/pdb_uart.ko
sudo install -m755 select-uart7 /usr/local/sbin/select-uart7
sudo install -m644 pdb-uart7.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now pdb-uart7.service
```

驱动仅用于此板的非控制台串口。不要移植到其他物理地址、时钟或内核。正常模式 measure 关闭。台架加载时传入 measure=1 才启用 hrtimer 采样 USR.BUSY，首次约 5 µs 后检查，未置位时约每 4 µs 再检查，最长约 100 µs。该时间只代表首次观察到忙的时刻。禁止同步等 BUSY，BSP DMA 使用 tasklet 发起，等待会干扰它的调度。
