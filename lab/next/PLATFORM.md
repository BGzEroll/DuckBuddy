# A733 通信、启动和协处理器

本次实机仍使用 Orange Pi 1.0.2 的 6.6.98-sun60iw2，SMP PREEMPT、HZ 250。已核查作者用户服务、启动脚本、当前占用、内核配置、运行时钟、DMA 和两轮归档。两个 RT 构建都没有启动，不能从下面的普通 PREEMPT 数据推断 RT 改善幅度。

## UART7 为什么丢回复

板端实时路径为 PL2/PL3 → 0x07080000 → uart-ng7 的同一 platform 设备。使用 [PDB 专用驱动](../../code/orangepi/driver/pdb_uart.c)。已核对 [STM32 入口](../../code/pdb/transport.cpp)，空载荷 INFO 和 IMU 在访问舵机前就返回。探针只生成这两种请求。未发 EXCHANGE，未开原运动服务，未改 PDB。新测量只解析完成帧结构、状态、序号和 CRC；不校验、不补偿 IMU 数值。

### 观测链

原内核关闭 CONFIG_FTRACE 和 CONFIG_KPROBES。新增 [PDB_WINDOW](../../code/orangepi/driver/uart_stats.h) ioctl，兼容原有统计接口。对每次授权记录内核发起、TX DMA 回调、第一次和最后一次接收、最大接收间隔、FIFO 水位、硬件 OE、软件丢字节、FE、PE、BREAK、实际接收核。可选的绑定 CPU 高精度定时器只测发起后 2.5 ms 内的调度间隙。CPUFREQ_TRANSITION_NOTIFIER 分开记录两域最近一次 PRECHANGE/POSTCHANGE 和实施 CPU。发生 OE 后不再用随后 60 ms 的变化覆盖异常窗口。开始时间在提交 TX 前，TX 回调只意味着 DMA 结束。硬件未提供逐字节物理时间戳，未测 DE 翻转及最后停止位。

[原始实验汇总](../results/deep/serial.csv)的 accepted 含首笔 INFO，RTT 分布排除 INFO 与失败样本。失败记录的短帧、CRC 和超时可同时归属于同一事务。没有完整包时不能判断其 CRC。CPU 比例只计用户进程消耗及其系统调用，不含全部中断开销。

|路径|条件|结果|
|---|---|---|
|普通 RX IRQ|CPU6 唤醒线程、IRQ 同核，动态调频，无探针|第 14 笔超时，仅 121 B，硬件 OE +1，软件丢弃 0|
|1/4 FIFO|同核，40 µs 探针|第 4 笔只收到 120 B，OE +1，软件丢弃 0|
|1/2 FIFO|同核，40 µs 探针|第 9 笔只收到 120 B，同样是硬件溢出|
|1/4 FIFO|调用核仍为 CPU6，IRQ 放 CPU4 或 7|分别完成 1,000 和 800 次 IMU，CPU6 探针仍见约 1.05 ms 间隙|
|单次 RX DMA|动态 100 Hz，2,000 次|P99 1.825 ms，未丢包|
|BMODE 循环 RX DMA|动态 100 Hz，2,000 次|P99 1.759 ms，未丢包|
|BMODE 循环 RX DMA|performance 500 Hz，3,000 次|P99 1.648 ms，最大 1.669 ms，未丢包|

最直接的一次故障在 TX 发起后 17.417 µs 开始从 2002 降至 780 MHz，约 3047 µs 后 POSTCHANGE。CPU6 上的 40 µs 探针最大间隔 1027.712 µs，首次发现硬件 OE 在 1034.67 µs。另一次下降相同，探针间隔 1044.587 µs。FIFO 寄存器报告过 65，按 DT 和 BSP 的标称 64 B 算，1 Mbps 8N1 整个 FIFO 约存 640 µs，达到 16 B 水位后只剩约 480 µs。移走 IRQ 后，调用核的间隙没有消失，但帧完整。说明影响接收的是调频窗口内的本核服务空窗，软件队列容量不能解决它。没有证据证明所有调频都导致丢帧。

源码线索为 [CPU PLL 定义](https://github.com/orangepi-xunlong/linux-orangepi/blob/2ac08e8c7cdc28abbdc5c9a9dd812f887ae9c79f/bsp/drivers/clk/sunxi-ng/ccu-sun60iw2-cpupll.c)及 [ccu_nkmp_set_rate](https://github.com/orangepi-xunlong/linux-orangepi/blob/2ac08e8c7cdc28abbdc5c9a9dd812f887ae9c79f/bsp/drivers/clk/sunxi-ng/ccu_nkmp.c#L278-L315)。大核使用带 CLEAR_MOD 的 NKMP 路径，普通内核在 spin_lock_irqsave 与恢复 IRQ 之间写入并原子轮询锁存，轮询步长 100 µs。cpufreq-dt 和 sugov:6 的执行位置与观测一致。通知窗口同时包括调压等步骤，不能把完整 3 ms 都算作关中断，也没有证明具体哪一条指令占了 1 ms。可观测内核应补抓 irqsoff 和函数图追踪。

### 波特率和 DMA

R-APBS1 的 5 位整数分频、父时钟和 R-UART0 门控见 [R-CCU 驱动](https://github.com/orangepi-xunlong/linux-orangepi/blob/2ac08e8c7cdc28abbdc5c9a9dd812f887ae9c79f/bsp/drivers/clk/sunxi-ng/ccu-sun60iw2-r.c#L28-L36)。当前取 200 MHz / 12，再经 UART 的 16 倍采样与除数 1，约 1.041667 Mbps。200 / 13 / 16 得 0.961538 Mbps，绝对误差只缩小约 0.32 个百分点。运行父时钟列表另有 dcxo 26 MHz、rtc32k、pll-ref 24 MHz 和 iosc 16 MHz。后者在算术上刚好，但 CCF 报精度 300,000,000 ppb，不能当作精密 16 MHz 源。独立 pll-peri0-16m 不在可选父源中。R-TWI0/1/2 也用 R-APBS1，关联 PMIC 等活动设备，未切换。未验证 UART 有可用分数分频器。现有通信数据不能充当示波器测量。

运行设备树保留 DRQ 50 的两个方向，RX 名称为 fake_rx。DMA 控制器另有音频和 TWI 流。专用模块经 dma_request_chan 申请真实独占通道，未直接操作其他描述符。关闭时同步终止、释放，未替换 /lib/modules 下原始文件。

- 早期大环轮询 residue 试验在 INFO 超时，采样见 residue=4096、RFL=0。普通 134 B 周期中断约 947 µs 就到，早于完整帧可能到达的时间，帧头是 d5 d5 52 52。错误模式仅为源码可重复对照。
- [厂商 DMA](https://github.com/orangepi-xunlong/linux-orangepi/blob/2ac08e8c7cdc28abbdc5c9a9dd812f887ae9c79f/bsp/drivers/dma/sunxi-dma.c#L1087-L1198) 的单次 SG 路径配置 IOSPEEDUP，循环路径看私有扩展 is_bmode。对照原厂 UART DMA 启用 BMODE，得到 d5 52 06 01 和约 1.60 ms 的完整包。新模式 3 先收 33 B INFO，再按 134 B IMU 进入 16 槽环，逐包通知。DMA 回调在 DMA 控制器所在核运行，与 UART IRQ 掩码无关。扩展描述符随 DMA 提供者分配，避免 BSP 在释放虚拟通道后仍持有悬空指针，代价是每次重新加载实验驱动都会保留一小块描述符到提供者撤销。原版 BSP 下仍有这个小额驻留成本。
- 500 Hz 时缩小 read 到 16 B 使每包读取从 1 次增加为 9 次，进程占用约从 0.66% 升到 1.05%。单笔请求只做一次 poll/read 通常够用。DMA 模式只适用于已知无回显的定长正常响应，不能推至错误短帧、变长多设备和带写入的事务。超时不重发，先关闭并重新核查。正式变长接口优先试 IRQ 放独立小核，或另行实现可验证的硬件空闲分帧。

### 定长接收不能直接覆盖所有命令

[开发机模拟](wire.cpp)按 transport.cpp 的反相 COBS 规则合成八种完成帧，每种覆盖全部 65,536 个序号，含全零、全 FF 及确定性伪随机正文。逐字节核对真实主机解码器，截断末字节、错误序号、末字节翻转各 524,288 次均拒收，ASan/UBSan 未报错。结果在原始包 wire.csv。没有打开硬件，没有生成实际执行器请求。模拟填充只检查长度和编解码，不评价载荷语义。

|模拟类型|完成帧线长 B|
|---|---:|
|INFO、正常 IMU、无附加数据的 IMU 错误|33、134、26|
|15 路 EXCHANGE，快速字段 2 或 4 B|229、259|
|快速字段 6 或 15 B|289–290、424–425|
|快速字段 6 B，另带 15 组 9 B 慢速字段|484–485|

即便字段数量固定，连续 254 个非 FF 字节也会让线上长度变化。134 B 环收到 26 B 时不能正常完成，若继续盲发，会把下一帧的一部分拼进前一槽。故实板只读测试遇到超时即关闭，正式全协议应依据帧头长度、序号、状态和校验确定完成。不能把本轮单类请求的零错误率直接套到多设备混合事务。

## 两套 RT 构建与回退

已用原镜像 /boot 下的 64 字节 U-Boot 头和 gzip newc 归档复建 uImage.rt、uInitrd.rt。保留加载、入口 0x41000000 和原头类型，重算 CRC。原始时间字段沿用模板，不能拿它判断编译时间。原 initramfs 中只有四个网卡相关 KO，全部按相对路径替换并重建索引。471 条归档逐项核对，非模块体不变。初查 322 模块的树缺少作者额外构建的 TLV320AIC3x 两个模块，已按板端实际装载集合补齐。

- 低开销版 6.6.98-rt58-duck-lab+，保留原时钟配置。观测版 6.6.98-rt58-duck-trace 另启 NO_HZ_FULL、RCU_NOCB_CPU、FTRACE、DYNAMIC_FTRACE、IRQSOFF_TRACER、KPROBES、KPROBE_EVENTS、BLK_DEV_IO_TRACE。各有 324 个 vermagic 一致的 KO，按 24 个已加载模块验证依赖，其中含 Wi-Fi、GPU、VIP、VIN、音频、UHID 与新串口模块。
- 仅在观测版应用 [DMA 释放补丁](trace_dma.patch)，在归还虚拟通道时清空 extend_desc。配套编译的 UART 模块把扩展描述符放回端口对象，终止 DMA 并释放通道后跟随端口回收。低开销版与实机均保留原有提供者生命周期。两种版本的模块不可混用。归档 rt-trace-before.txt 与 rt-trace.txt 分别记录改动前后构建。后续实机须特别验证循环收发、关闭、反复卸载以及通道改给音频后是否正常。
- 上述为构建和静态检查。普通 PREEMPT 的 spinlock、非线程化 IRQ 和 DMA 回调，切换到 RT 后锁语义、调度优先级和上下文会变化。尤其需实测 BMODE 的周期回调、VIN 统计队列、PVR 和音频 xrun，不能沿用普通内核的结论。观测版需分别在关闭和开启追踪时跑相同矩阵，比较探针对 P99.9 的影响。
- 现板 boot.cmd 直接加载固定 uImage、uInitrd 和 DTB。未找到已验证的 bootcount/altbootcmd、独立带外串口电源控制或从引导早期到 SSH 可用全过程的看门狗接管证据。看门狗设备节点不能保证回退。未执行远程重启、kexec、saveenv 或写启动介质。
- [试启动脚本生成器](boot_once.py)只在开发机生成 trial.scr。后续需要克隆启动卡、独立串口和断电恢复。先在备用卡验证原镜像能正常登录及运动服务隔离，再放置完整独立版本的 /lib/modules、原固件及同一版本的 lab-rt 目录。board.rt.dtb 已预合并四项覆盖层，不能再次套用。核对 U-Boot 提供的 devtype、devnum、prefix、脚本地址和内存范围，特别检查解压区与保留内存。仅在串口中手动加载并 source 试验脚本，不改变默认 boot.scr。失败时从串口复位或断电，用原卡确认 SSH 和服务恢复。若备用卡分区标识发生变化，必须同步检查 root 和 fstab。未实测这一回退链。
- 验收顺序为串口启动日志、存储只读检查、原厂 SCP 与调频、SSH、各驱动中断、单项验证、最后并发。观测版优先在独立 trace 实例执行 [trace.sh](trace.sh) 配合短测；先做无外设的周期测试。再比较只隔离 CPU7 和同时配置 nohz_full=7、rcu_nocbs=7 的版本，保留 0–5 为 housekeeping，按实机中断重查亲和性。

## E902

继续保留 SCP。该 BSP 的 bsp/include/sunxi-sip.h 定义 ARM64 SMC 入口，wakeupgen 和 pinctrl 调用 0xc0000025/26 清除、设置唤醒，standby_debug 有 0xc0000064 的 DRAM CRC 请求，ccu-ddr.c 含 0xc0000096 的频率 ID 接口。thermal/sunxi_critical_handler.c 还存在 DRAM 保持请求。它们证明存在固件调用路径，不能直接推断 BL31 一定转发给 E902 或这些路径目前全已活跃。历史板端 SRAM 副本中可见同步、异步、反馈、复位、唤醒、DDR 待机和 DFS 消息字符串，未发现公开注册第二任务、共享异常向量或保留完整电源状态的加载协议。[另一 A733 板的实测](https://github.com/tcmichals/cubie-a5e/blob/2e55462f734596df5e6c18bdfe159b520122ec80/docs/platforms/ALLWINNER_HETEROGENEOUS_RISCV_REFERENCE.md#13-a733-xuantie-e902-silicon-verified-bring-up-clocks-resets-rebuild--dram-glitch)还提示共享 DDR 的一致性问题，不能据此认定本板必现。

[新固件](scp/tick.cpp)只用 SRAM、CLIC 定时器和双向 SPSC，64 B 记录、双向各 32 槽、总共享结构 4,416 B。输出满时不消费请求，错过多拍按绝对时限向前跳过。RV32EMC 程序 text 1,154 B，BSS 8 B。QEMU RV32IMC 用户态模拟的是公共队列和调度函数，覆盖 10 万次定时计算、计数回绕、背压和错误注入；x86 双线程校验 100 万次往返。它们不提供新的实板延迟数据。保持原厂固件的并存方案仍需厂商的任务入口或可审计的 SCP 源码，外设交接还需处理 Linux DMA、IRQ、电源和时钟归属。此次未开启 E902 offload、未写共享 SRAM，历史短测见[上一轮 IPC 数据](../results/ipc.csv)。
