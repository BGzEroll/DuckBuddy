# DuckBuddy 板端操控与交接

> [!CAUTION]
> **严重事故 · 对 Codex 严重警告、记过批评。** 反复实机前扑撞击导致 SD 卡座脱落，用户深夜焊修。操作前必读[事故通报与停试要求](../../docs/起坐实机严重事故.md)。首次异常立即停止该批试验，禁止撞击重试。调试产物只放内存，经 SSH 回传，禁止写入 SD 卡。

适用分支 `test/r16-autonomous`，本轮基线 `1fc8fb2`，上游 r16 固定在 `4f95c077e11874ee2eae00cbe75e12a69ad4b0d1`。原电池仍在，另有背部外接供电板。已验证稳定坐姿分步起立。下坐可能后倒，休息后起立可能退步，仍需现场看护。实验前检查落脚空间、线与散热片，人在旁能防跌并立即断电。起坐不使用零位架。

## 板端入口

调试程序只在板端可执行的 tmpfs 中运行，模型和本机标定沿用原安装目录。记录通过 SSH 回到开发机。不要把二进制、临时脚本、日志、视频写到 SD 卡。板端曾出现 MMC 读写超时与 ext4 日志写入错误，现场报告撞击后卡槽附近部件脱落。原卡、卡座和文件系统未验明前不要上力。若原系统无法启动、配置读取失败或总线归属不明，应先恢复系统访问并检查现场，不要重复上力。

以下命令在开发机仓库根目录执行，`BOARD` 为已配置的 SSH 目标。首次准备基于已有的 duck-core.service，要求旧进程已安全停机。运行时覆盖只在本次启动有效，要求 /dev/shm 为可执行 tmpfs。务必先确认板上已有的服务处于 inactive、设备卸力、SD 上的模型与配置可读。脚本不替换原卡上的安装。

```sh
ssh "$BOARD" 'umask 077; mkdir -p /dev/shm/duck/stage'
tar -C compat/walk -cf - duck walk.py install-core.sh |
  ssh "$BOARD" 'tar xf - -C /dev/shm/duck'
ssh -t "$BOARD" 'cd /dev/shm/duck && ./install-core.sh'
```

之后只传有改动的新程序。首次运行或更新时，已确认稳定坐姿或有充足的下坐空间、周围无人接触、线束无干涉并能现场断电，才使用 `--stand`。可省略该选项，启动后先只读查询。仅在修改补丁、上游输入或首次构建时需要重新执行 prepare.sh。

```sh
compat/bringup/prepare.sh
compat/bringup/build.sh
bin=build/bring/aarch64-unknown-linux-gnu/robotd
sha256sum "$bin"
ssh "$BOARD" 'cat > /dev/shm/duck/stage/robotd && sha256sum /dev/shm/duck/stage/robotd' < "$bin"
ssh -t "$BOARD" 'cd /dev/shm/duck && ./duck deploy stage/robotd --stand --json'
ssh "$BOARD" 'cd /dev/shm/duck && ./duck status --json'
ssh "$BOARD" 'cd /dev/shm/duck && ./duck capture --ticks --time 8' > build/one.jsonl
ssh "$BOARD" 'cat /dev/shm/duck/controller.log' > build/controller.log
```

下面的板端命令都在 `/dev/shm/duck` 运行。只让 duck-core 持有 UART。运动和查询可分终端执行。

|操作|板端命令与确认方式|
|---|---|
|启动与查询|`./duck start` 启动控制和反馈，冷启动不上力。用 `./duck status --json` 查看反馈、IMU、扭矩 ID、策略、关节、温度、电压和周期。服务停用时只报告 shutdown，不推断物理扭矩。|
|坐姿接管|`./duck brace` 用于已观察过的自然折叠坐姿，从编码器位置向坐姿过渡 2 秒，再接 sit。托架、被压住、绕线或未知关节姿态不可直接使用。|
|坐姿起立|稳定坐姿下执行 `./duck stand`，默认左脚先落，右脚跟进，双腿伸展后交接 r16 stand。`--staged` 与默认相同。从已验证的卸力坐姿执行时会先自动接管。`--author` 是原版对照，本机曾后倒。|
|移动|`./duck move --vx 0.16 --time 1 --json`，可组合 `--vy` 和 `--yaw`，正方向为前、左、左转，单位 m/s、m/s、rad/s。板端计时并收步。看 motion、interrupted、实测关节和外部画面，指令值和里程计不能证明位移。|
|停步|`./duck stop` 使在途任务失效并调用 robot.stop，收步后保持上力。此命令无法中断起坐。关闭网页不会卸力。|
|中断与接回|`./duck abort` 从另一终端打断起坐，按实测位置保持扭矩。确认支撑后用 `./duck rejoin` 接回接近的坐姿或站姿策略，不自动再次起立。半蹲或不明支撑保持暂停，必须托牢后才可卸力。|
|网页|如需网页，先把 keys.sh 及 web/ 依赖放进同一内存目录。`./keys.sh` 在独立终端前台运行，只在可信局域网使用，打开打印的完整链接。可指定板端局域网地址。W/S/A/D 或方向键，均请求 0.16 m/s，空格、Esc、停止按钮可抢占。后退和横移在该速度可能原地不动。|
|头颈|`./duck head --yaw 15` 按度给模型请求，`./duck head` 清零。看 head_feedback_deg 和 joints，站立网络对偏航请求的响应很小。|
|坐下及休息|`./duck sit`，`./duck rest`，`./duck rest --deep` 分别以坐稳、仅 4 个头颈轴上力、全卸力为目标。电源板可能先触地。用 torque_ids 查看控制器报告的上力掩码，深休息仍可显示 enabled。|
|唤醒与恢复|主动深休息用 `./duck wake` 唤醒，先退出休息再按实测姿态重新接管。浅休息会先转深休息，头部会下垂。热保护期间不能这样唤醒。`./duck recover` 用于恢复。倒地冷接管调用作者 rise_on_standing。正常跌倒由原版 limp_fall 降增益、检测落地、limp_pose、交回站立网络。低增益时仍可能有扭矩。|
|退出|`./duck shutdown` 尝试坐下、深休息、确认卸力再停控制器，不关机。无法坐稳时先托住躯干，再 `./duck relax`，核实扭矩为空，最后 `./duck shutdown`。独立网页按 Ctrl+C 结束。|

命令等待超时仅表示未确认成功。若恢复无进展，停止试验，躯干有可靠支撑时卸力。掉线、异常发热、卡死或无法确认扭矩时支撑并切断电源。地面模式异常退出可能保持最后目标。异常后先经 SSH 读取内存中的 controller.log、`/sys/module/pdb_uart/refcnt` 和 `/dev/shm/duck-policy.transaction`。确认旧控制器已退出、驱动引用为 0、事务确定且有支撑，才能独立执行 `./bench relax` 并复读。不删除未知事务，不盲目重发。启动时检测到残余上力会拒绝接管。

## 本轮实测和限制

- 10 次历史下坐中三次后倒，均在仍有驱动力、落座过程中出现。以[原记录](../../docs/measurements/direct/sit-fall.jsonl.xz)为例，双膝接近 55° 时右踝实际仍滞后约 45°，后仰角速度一度超过 100°/s，随后网络反复改变髋和颈目标。未发现卸力先于后倒的证据。
- 继续用作者 SitStand。保留初始 −36° 的本机头颈请求，俯仰到 −7° 或平均屈膝达 10° 时临时请求 −65°，屈膝达 60° 且俯仰回到 −10° 以内再恢复保持请求。以 0.45 秒静稳和坐姿距离确认落地。最初保持请求 −36°，实际颈部停在约 −20°，改成 −24° 后约 −10°。这些角度通过头颈输入交给模型。实机没有独立足底、散热片接触或支撑力测量。
- [本轮记录](../../docs/measurements/direct/sit-trials.csv) 共 24 次下坐，均回到稳定坐姿，未观察到下坐后翻。实际腿部目标与反馈仍有明显瞬时差异。CSV 的坐下时间从首拍 sit 到折腿、俯仰和横滚均在 ±10° 内、角速度模小于 0.15 rad/s 连续 23 拍，按 50 Hz 计。电流为 0.65 mA/计数的单轴峰值。落座角度取卸力或清除头颈请求前一拍，交接跳变只比较 14 个上力轴。up_result 记录配对起立，不代表下坐结果。
- 早期调试中起立在右脚落地或伸膝阶段前扑。原参考、双脚顺序、切换条件和 50 Hz 交接保持不变。仅在右脚转平前用实测俯仰加 0.1 秒角速度预测检查提前前倾，必要时短时修正颈部，最多 14°。未加入全局限速或滤波。现场曾人工扶正。不能视为任意姿态都可靠。
- A1–A5 同一进程连续五次无人辅助起坐通过，起立 3.16–3.20 秒。B1、B3 深休息和唤醒通过，B2 中间人工移位后自行站起，单列。早期 swap 更新后起立跌倒。final_update 从正常站立执行 deploy --stand，旧进程退出，新进程重新接管，首次上力目标与实测相差 0 计数，3.18 秒交接站立。之后的 final1 起立失败。调低保持负载后的 V1–V4 连续通过，V5 再起立前扑，[V2 完整控制帧](../../docs/measurements/direct/sit-stand.jsonl.xz)。末轮 daily_down 坐下、卸力、停机通过，SD 故障中断了后续换版。以上实机数据来自切换内存部署之前。最后已验证的核心 SHA-256 为 `e2a3bef00dd2920e30562adfbc7774568f592e8703c645aea44943a973e79e00`。最后参与落盘但同步失败的候选未实机运行，不能据此判断卡上文件身份。WSL 使用模拟服务验证了内存换版和 SSH 回传，未在故障后的实机上验证。
- `status --json` 的 action 给出 phase、fraction、sole_pitch_deg、neck_recovery_deg、waiting_for、gap、idle_ticks 和 stopped。角度差为度，angular_speed 为度每秒。参考到末端后才检查未改善时间，达到 50 拍后自动冻结一帧实测位置，仍保持扭矩。不会强行跨阶段。左脚、右脚卡住和动作中断使用固定传感器输入验证。坐姿准备中断与接回已做实机验证。CLI 超时不等于停止，期间有跌倒的起立命令返回非零。
- 按需采集可用 `./duck capture --ticks --time 8 --out -`。相机用 `./duck camera --out -`，录像加 `--time 3`，在开发机用 SSH 重定向保存。仅控制帧有逐拍数据。普通 capture 通过 RPC 采集，可能漏帧。
- 仿真示例为 `python3 compat/walk/simulate.py --sit --landing --sit-neck -36 --duration 2.8 --rear-g 40 --shin-mm 3.5 --speed-lag 1 --delay 14 --vin 7.33 --actuator-scale 0.4 --vx 0`。只查看 sit 阶段，之后为原版 rise 对照。WSL 的 15 组执行器、延迟、载荷与接触变化下，按阶段切换头颈时 15 组坐稳，固定 −36° 时 2 组坐稳。仿真结果不代表实际成功率。

## 本机实测边界

- 14 轴承重站立，嘴卸力。在受保护的行走轮次，网页无方向键所有权时打断了 CLI 前进。采到 walk 48 拍、settle 100 拍，随后回到 stand。右移 −0.40、左移 +0.30 有可见位移及偏航，左右转向和前进左转有可见效果。以上为速度请求，非推荐固定值。后退 −0.16、−0.24 无明确迈步，−0.30 出现后退并在收步时摔倒。
- 电源曾在翻身时中断，主机和 PDB 重启，原因未确定。主机的文件系统提交间隔为 600 秒，重启后程序头损坏。重新部署已增加落盘与文件头检查。另一次跌倒，切换增益并回读后当拍目标过期，旧程序退出。修复后仅在增益已核实且时间不足时推迟当拍位置发送，下一拍重新取样，已观察到降增益、着地和交回策略完成。
- 原版下坐多次自主完成，也出现过后仰压到散热片。未验证任意倒地姿态的无人恢复。运行中搬动会触发恢复策略。

### 地面坐姿起立

`./duck start` 后从稳定屈膝坐姿执行 `./duck stand`。控制器必须看到机身接近直立、腿部接近作者坐姿。脚在前方、腿架着地、背部供电板不承重，前后留出调整步的余量。下坐使用上面的分段颈部请求，起立先清零并等颈部回到实测起始范围。关节接管从当前位置向坐姿内收，未放宽运动限位。默认入口是板端 CLI，直接发上游 sit_toggle 仍走原版网络。

[控制器](../policy/staged.rs) 每 20 ms 用 IMU 俯仰、横滚、角速度和编码器更新目标。根据左右髋、膝、踝角与机身俯仰估算两脚纵向倾角。左脚接近水平且右腿仍折叠时转入右脚跟进。两脚纵向角度的平方和开根小于 11°、俯仰和横滚角速度均小于 54°/s 时才开始双腿伸展，进度随实测膝角调整。沿用上游过渡逻辑，从最后的目标接入原作者站立策略。没有足底力传感器，仿真地面法向力只用于选参数。此前的固定 5 拍错位轨迹已替换。

[逐轮记录](../../docs/measurements/direct/rise-trials.csv) 来自同一份板端 robotd。时长按 50 Hz 连续控制帧计算，站立列只统计采集窗口内交接后的时长。电流为单轴峰值，使用 0.65 mA/计数。每次起立均结合外部录像复核。

|轮次|实机条件|结果|
|---|---|---|
|10|换版后从卸力地面坐姿接管|无人扶持，3.18 秒起立|
|11–14（A）|同一进程，原版自行坐下再起立|连续四轮通过，前三轮单独发 head 清零，第四轮由默认 stand 自动完成|
|15（B）|同一进程，主动深休息全卸力后 wake|自主站稳，交接时明显后退，未达到原地起立|
|16（C）|从稳定坐姿停服务、核实全卸力、重新部署、stand|自主站稳，录像覆盖接管到站立。该轮之前的下坐后倒，有人帮助摆回坐姿，未计入 A|

[原作者 r16](https://github.com/Animan-AI/DuckBuddy/blob/4f95c077e11874ee2eae00cbe75e12a69ad4b0d1/robotd/src/control.rs#L353-L358) 记录的是深休息后姿态未恢复时的后倒。本机在稳定上力坐姿也可复现。保留 SitStand 下坐和 StandUp 恢复，站立与行走网络未改。实机短时提高增益时曾掉电，未采用该参数。

### 起立控制帧

开发机用 SSH 执行 `./duck capture --ticks --time 7 --out -` 并将标准输出存到本地。此模式记录传感器、姿态、网络观察和动作、滤波、限位、实际发出的计数及当拍增益。仅在请求期间写入共享内存，读取结束后删除该次临时文件。对照记录执行以下命令。

```sh
python3 compat/walk/rise_check.py docs/measurements/direct/sitstand-fall.jsonl.xz
python3 compat/walk/simulate.py --rise-from docs/measurements/direct/sitstand-fall.jsonl.xz --entry replay --delay 14 --speed-lag 1 --vin 7.33 --actuator-scale 0.4 --rear-g 40 --shin-mm 3.5 --vx 0
```

实机原版 SitStand 从稳定 sit 开始，头颈请求已回零，前一帧动作历史一致。俯仰先前倾约 5°，约 220 ms 开始后仰，280 ms 俯仰角速度约 −94°/s。此时仍在执行 rise。髋踝跟踪误差达数十度，几何限位也在裁剪部分目标。去掉本机裁剪的仿真仍有后倒，不能据此认定限位是唯一原因。实测指令回放使用寄存器目标，和闭环重新推理分开统计。模型中的小腿接触余量是拟合参数，未改 CAD。

### 分步起立回放

按 [仿真环境](README.md) 准备依赖，从仓库根目录执行。第一条命令统计第 14 轮实测，第二条仅用同一记录的起始姿态启动闭环仿真。

```sh
python3 compat/walk/rise_check.py docs/measurements/direct/staged-stand.jsonl.xz --phase staged
python3 compat/walk/simulate.py --staged docs/measurements/direct/staged-stand.jsonl.xz --delay 14 --speed-lag 1 --vin 7.33 --actuator-scale 0.4 --rear-g 40 --shin-mm 3.5 --duration 0 --vx 0 --save staged
```

40 g 是外接板估重，按躯干原点后方 65 mm 的集中载荷处理。BAM 等效响应 0.4 来自实机跟踪误差拟合，仅用于仿真。此前固定轨迹的前 40 拍关节均方根误差由 5.49° 降至 1.55°。本轮通过实测右脚转动中段的关节角、角速度和姿态重建失败条件，搜索落脚阶段的反馈参数，再用完整轨迹和实机验证。上述成功起姿的十秒仿真中没有整机腾空，最终躯干高度约 115 mm。改变响应、间隙和支撑几何仍有失败工况。模型未包含散热片接地与线缆牵引。
