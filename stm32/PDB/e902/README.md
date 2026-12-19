# A733 E902 短时接管实测

**只用于当前 Zero 3W 的空载台架实验。正式系统由 ARM Linux 持有 UART7，E902 保留原厂 SCP。** 本目录不参与 STM32 构建，也没有开机部署。运行加载器会中断原厂电源管理，在挂起、调频、电源状态切换或异常退出时存在系统挂起风险。普通运行不应启动它。

## 现场核对

参考 [tcmichals/cubie-a5e](https://github.com/tcmichals/cubie-a5e) 的 [A733 章节](https://github.com/tcmichals/cubie-a5e/blob/2e55462f734596df5e6c18bdfe159b520122ec80/docs/platforms/ALLWINNER_HETEROGENEOUS_RISCV_REFERENCE.md#13-a733-xuantie-e902-silicon-verified-bring-up-clocks-resets-rebuild--dram-glitch) 和 [启动探针](https://github.com/tcmichals/cubie-a5e/blob/2e55462f734596df5e6c18bdfe159b520122ec80/tools/e902-probe/probe.S)。社区方案使用其他板卡的无 SCP 启动环境。当前板 6.6.98 BSP 的实际情况如下。

- 启动区含 boot0、monitor、U-Boot 和 SCP。系统报告 PSCI 1.1，保留 BL31 内存 0x48000000～0x48ffffff。R_CCU 0x0701021c 为 0x10003，R_CPUCFG 0x07050008 为 1，0x07032204 指向 0x40004000。SRAM 中有 RV32 程序及 arisc、时钟挂起和 DRAM DFS 字符串，多次快照有变化。E902 已在运行。
- 内核有 REMOTEPROC 框架，但 AW_REMOTEPROC、AW_RPMSG 和 RPMSG_VIRTIO 未启用。remoteproc 类为空，无 rpmsg 设备。消息箱有设备树节点，未绑定驱动。实验直接使用 SRAM A2、CLIC 和消息箱寄存器，未改内核、启动区、BL31 或持久化替换 SCP。
- 已将启动介质前 32 MiB 和运行时 SRAM 快照保存在开发机私有目录，未提交镜像。试验只在确认空白的 0x60000～0x67fff 载入程序，E902 对应 0x40020000，前 24 KiB 为程序和栈，余下 8 KiB 为共享区。没有尝试从 DDR 执行。
- Linux 以独占文件锁打开 ttyS7 使内核配置门控、引脚和分频，清空闲通道并关闭 IER，不提交 Linux TX DMA。切换 core reset 和启动向量后，E902 直接读写 0x07080000 的 FIFO。进程退出时停核、恢复原向量、清除试验区并重启 SCP。实测 SCP 会把 R_APBS1 改回 24 MHz，加载器等待其初始化后恢复实验前配置。
- 早期 Python 非对齐映射写入和读取触发过 SIGBUS，已通过独立 SSH 操作恢复原向量和复位位。最终加载器只用对齐的 32 位设备内存访问，临时阻塞普通终止信号，析构时恢复。强杀、进程崩溃或失电跳过析构时，应断电冷启动恢复原厂镜像。加载器不能保证恢复 SCP 的全部内部状态。

## 实测能力

- RV32EMC 裸机 C++，GCC 14.2.0，ilp32e，-O3 -flto。固件 1666 B，BSS 5520 B。用共享状态字段报告启动、异常原因、PC、接收量和错过的定时点。rdtime 会产生非法指令异常，改用 0xe000bff8 的 MTIME 与 0xe0004000 的比较寄存器。相对 Linux 单调时间短测为约 26 MHz，mcycle 约 200 MHz。
- CLIC 7 和 WFI 工作正常。空闲时约每 50 µs 查看共享请求，交易中约每 100 µs 按硬件 FIFO 实际水位续写和收取字节。只有长度、CRC、命令与序号正确的 PDB 完成帧才发布，超时只报失败。不依赖飞特报文。实读 DMA 控制器 0x04601028 为 4，未申请或驱动 DMA 通道，未验证 UART 外设中断路由。此版使用定时中断服务 FIFO。
- 不启用数据缓存。共享区用单请求、单完成序号和双端内存屏障按次交接。早期纯 SRAM 紧轮询探针 500 次往返均值 1.26 µs、P99 1.92 µs、最大 18.13 µs，含主机用户态读写。另测 ARM → E902 消息箱通道 2，返回通道 1，最终 128 次往返均值 50.42 µs、P99 51.21 µs、最大 51.25 µs，含约 50 µs 定时唤醒。另一轮曾出现 779 µs 峰值。消息箱只用于启动诊断，正式试验的数据放在共享 SRAM，Linux 睡眠复查完成序号。
- Linux 每轮提供一份请求，E902 在 260000 tick 的独立节拍发出，绝不自行重放旧目标。第一轮 Linux 交付过晚导致一次重新定相。分核与实时调度下 500 轮原位和 135 轮往返均未错过，详见[实测表](../measurements/io100.md)。ARM 同步调用会等到 E902 下一拍，调用时间与 E902 内部事务时间需要分开看。
- 实验后以原启动链重启，核对 SCP 向量、SRAM 动态变化、8 核在线、温度、调频、PSCI、UART7 和 15 台通信。未验证整个休眠唤醒流程，也未迁移 SCP 的电源与热管理功能。需要独立的系统管理替代方案和内核级外设所有权管理，才适合常驻部署。

## 构建

在开发机本目录用 `make` 生成 build/io.bin。ARM 端在同级 host 目录执行 `make build/test-e902`，需要保留 imu.h 和本目录源码。加载器从工作目录读 io.bin，要求本板寄存器、时钟和空白 SRAM 条件匹配。复现实验须先确认只有一个串口使用者、有可恢复的启动介质和断电条件，并保持台架空载。以 root 权限在 ARM 端短时执行 `chrt -f 20 taskset -c 6 ./build/test-e902 read:6:2:0:1:100` 可只读检查。实验需要 /dev/mem，不向常规应用提供此权限。
