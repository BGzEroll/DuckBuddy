# A733 E902 实时 I/O 实验

**已经实现硬件中断、异步调度和内核托管的短时接管。尚不能常驻替代原厂 SCP。** 当前正式系统开机保留原厂 SCP，ARM 运行独立 I/O 线程。下述实验只能在空载台架进行。不得在 E902 实验运行中挂起、关机或执行复位操作。

## 依赖与恢复

参考 [Cubie 的 A733 实测章节](https://github.com/tcmichals/cubie-a5e/blob/2e55462f734596df5e6c18bdfe159b520122ec80/docs/platforms/ALLWINNER_HETEROGENEOUS_RISCV_REFERENCE.md#13-a733-xuantie-e902-silicon-verified-bring-up-clocks-resets-rebuild--dram-glitch) 和 [Linux 社区的固件时钟讨论](https://lists.openwall.net/linux-kernel/2026/11/19/2859)。社区方案在其他板子用无 SCP 启动包和 remoteproc 驱动。当前板的 boot0、U-Boot、BL31 和原厂 SCP 均保留，启动区前 32 MiB 已与本地私有恢复副本核对。未重写引导区或修改 TF-A。

- 实板 6.6.98 BSP 的 REMOTEPROC 框架存在，AW_REMOTEPROC、RPMSG_VIRTIO 及 AW_RPMSG 未开启，无可供加载的 remoteproc 或 RPMsg 端点。两个消息箱有设备树资源，未绑定系统消息箱驱动。Linux 的 PSCI 1.1 来自固件，通过 SMC 调用。E902 原启动向量 0x40004000，配置与总线复位已释放。SRAM 有活动数据和 arisc 固件。
- Linux 可见 cpufreq-dt、调压器与温控框架，实测 E902 运行期间 CPU 0…7 在线、可读温度与频率。原厂 SRAM 字符串涉及 PMU、唤醒源、时钟挂起、看门狗、DRAM 待机和 DFS、复位。它们是职责线索，不能据此断言每次调频都经过 SCP，或 ARM 已能接管这些职责。公开资料及现有 BSP 不能证明长期撤掉 SCP 后仍能安全管理 DDR、休眠、PMIC、热保护和关机。
- 每次退出恢复原向量、复位和 R_APBS1。SCP 重启时会改动共用时钟。实际验证了恢复后的软件重启、poweroff、断电再启动、调频和 15 台通信。没有在撤掉 SCP 时验证完整电源管理，未验证深度休眠恢复。内核异常或掉电时由原厂启动链恢复。即使异常关闭文件能恢复 SCP，已上力舵机仍需人工断电保障安全。

## 运行方式

开发机在本目录执行 `make`，采用 RV32EMC、ilp32e、-O3 -flto。将 build/io.bin 安装为板上 root 持有的 /lib/firmware/duckbuddy-e902.bin。使用与其来自同一提交的内核模块与 ARM 客户端。先按 [驱动说明](../host/driver/README.md) 完成安装。在香橙派 ~/duckbuddy-pdb/host 运行以下只读检查。

```sh
sudo select-uart7 e902
sudo ./run-io.sh e902 read 100 0
sudo select-uart7 arm
```

内核仅在特权应用独占打开时通过 request_firmware_direct 装入固件，关闭并解除映射后恢复原向量。ARM 进程映射 8 KiB 共享 SRAM，经 read/poll 接收消息箱通知，无需 /dev/mem。冷启动不会自动替换 SCP。加载前检查启动向量、时钟、复位、未占用的消息箱和零填充试验区。**只适用于此版 BSP**，零填充检查不能代替新板内存归属核查。

## 硬件实测

- 0x60000…0x67fff 对应 E902 0x40020000…0x40027fff。前 24 KiB 放程序和栈，后 8 KiB 从 0x66000 起供通信使用。固件 text 3446 B、BSS 5828 B。早期探针的 mcycle 约 200 MHz，MTIME 约 26 MHz。本轮保持该频率，未改共享 PLL。
- UART7 0x07080000。分别开关发送空、接收中断观察到 CLIC 29 置位和清除，实机按 IIR、FIFO 水位与字符超时收发。CLIC 7 用于绝对时限和事务超时，CLIC 39 接收消息箱，优先级寄存器分别写 FFh、C0h、80h，未开启嵌套。等待期间使用 WFI。TX FIFO 空只用于补写，完成以 PDB 合法完成帧为准。
- ARM 向 0x07094000 通道 0 写通知，E902 向 0x03004000 通道 1 回复。Linux 驱动注册第一个消息箱中断。大块数据只走共享区，用对齐的 32 位访问、发布序号和内存屏障保证一致性。运行期间 Linux 不触碰 UART7 寄存器或 DMA 描述符。直接读到 DMA 控制器门控寄存器 0x04601028 为 4，未验证 E902 对整个 DMA 通道和中断的控制权。Linux 仍管理音频等 DMA，当前 UART 中断性能已满足要求。
- 本轮 400 次运动触发 400 次定时中断、17436 次 RX、1 次 TX 补写及 88 次消息箱中断（含校时和配置）。无故障、无跳拍。轮询版的 100 µs 固定检查和 Linux 共享内存 sleep 轮询均已删除。见 [对比记录](../measurements/async.md)。
