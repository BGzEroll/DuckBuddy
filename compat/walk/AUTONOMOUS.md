# DuckBuddy 板端操控与交接

适用分支 `test/r16-autonomous`，基线 `6549d6c`，上游 r16 固定在 `4f95c077e11874ee2eae00cbe75e12a69ad4b0d1`。原电池仍在，另有背部外接供电板。已验证稳定坐姿分步起立。下坐可能后倒，休息后起立可能退步，仍需现场看护。实验前检查落脚空间、线与散热片，人在旁能防跌并立即断电。起坐不使用零位架。

## 板端入口

SSH 到板端后执行 `cd ~/r16-walk`。从开发机也可以用 `ssh "$BOARD" 'cd ~/r16-walk && ./duck status --json'`。服务管理需要板端 sudo，必要时使用交互终端。只让 duck-core 持有 UART。不要同时起旧服务、串口工具或第二份 robotd。

|操作|板端命令与确认方式|
|---|---|
|启动与查询|`./duck start` 启动控制和反馈，冷启动不上力。用 `./duck status --json` 查看反馈、IMU、扭矩 ID、策略、关节、温度、电压和周期。服务停用时只报告 shutdown，不推断物理扭矩。|
|坐姿接管|`./duck brace` 用于已观察过的自然折叠坐姿，从编码器位置向坐姿过渡 2 秒，再接 sit。托架、被压住、绕线或未知关节姿态不可直接使用。|
|坐姿起立|稳定坐姿下执行 `./duck stand`，默认左脚先落，右脚跟进，双腿伸展后交接 r16 stand。`--staged` 与默认相同。从已验证的卸力坐姿执行时会先自动接管。`--author` 是原版对照，本机曾后倒。|
|移动|`./duck move --vx 0.16 --time 1 --json`，可组合 `--vy` 和 `--yaw`，正方向为前、左、左转，单位 m/s、m/s、rad/s。板端计时并收步。看 motion、interrupted、实测关节和外部画面，指令值和里程计不能证明位移。|
|停步|`./duck stop` 使在途任务失效并调用 robot.stop，收步后保持上力。此命令无法中断起坐。关闭网页不会卸力。|
|网页|`./keys.sh` 在独立终端前台运行，只在可信局域网使用，打开打印的完整链接。可指定板端局域网地址。W/S/A/D 或方向键，均请求 0.16 m/s，空格、Esc、停止按钮可抢占。后退和横移在该速度可能原地不动。|
|头颈|`./duck head --yaw 15` 按度给模型请求，`./duck head` 清零。看 head_feedback_deg 和 joints，站立网络对偏航请求的响应很小。|
|坐下及休息|`./duck sit`，`./duck rest`，`./duck rest --deep` 分别以坐稳、仅 4 个头颈轴上力、全卸力为目标。电源板可能先触地。用 torque_ids 判断实际驱动，深休息仍可显示 enabled。|
|唤醒与恢复|主动深休息用 `./duck wake` 唤醒，先退出休息再按实测姿态重新接管。浅休息会先转深休息，头部会下垂。热保护期间不能这样唤醒。`./duck recover` 用于恢复。倒地冷接管调用作者 rise_on_standing。正常跌倒由原版 limp_fall 降增益、检测落地、limp_pose、交回站立网络。低增益时仍可能有扭矩。|
|退出|`./duck shutdown` 尝试坐下、深休息、确认卸力再停控制器，不关机。无法坐稳时先托住躯干，再 `./duck relax`，核实扭矩为空，最后 `./duck shutdown`。独立网页按 Ctrl+C 结束。|

命令等待超时仅表示未确认成功。若恢复无进展，停止试验，躯干有可靠支撑时卸力。掉线、异常发热、卡死或无法确认扭矩时支撑并切断电源。地面模式异常退出可能保持最后目标。异常后先看 `journalctl -u duck-core -n 30`、`/sys/module/pdb_uart/refcnt` 和 `/dev/shm/duck-policy.transaction`。确认旧控制器已退出、驱动引用为 0、事务确定且有支撑，才能独立执行 `./bench relax` 并复读。不删除未知事务，不盲目重发。启动时检测到残余上力会拒绝接管。

## 观察、配置、更新

- `./duck capture --time 4 --out /tmp/one.jsonl` 按需记录到新文件。`python3 clipping.py /tmp/one.jsonl --phase plant_left` 统计实际采到的帧。trace.raw 为模型原始动作，trace.author 为处理后的目标，output.safe 经 r16 Safety，output.bounded 经本机几何或接管插值，output.sent 为最后发出的寄存器值，joints 为实测弧度。用 ids 和扭矩掩码对齐，非推理阶段没有 raw。trace 的累计统计来自控制线程，IPC 短采集可能漏帧。
- `./duck camera --out /tmp/head.jpg` 或 `./duck camera --out /tmp/head.mp4 --time 3` 使用机载相机。已有 tofd 时执行 `./duck depth`。本机可用 `systemd-run --user --collect --unit=duck-depth "$HOME/robot/tofd" --bus /dev/i2c-2 --socket /tmp/tofd.sock` 按需启动，结束后 `systemctl --user stop duck-depth`。
- 本机 current/profile.json 在原 verified 配置内设置 `"six_face": true` 和 `"sit_neck_deg": -36`。换板后复核六面补正，外接载荷变化后复核下坐头颈请求。两项缺省均关闭。下坐用 robot.head 让重心前移，起立清零。没有修改 PDB、舵机 EEPROM、增益、限流和模型权重。
- 已安装的 duck-core.service 不自启、不自动重启，CPU6，控制线程 SCHED_RR 10。首次安装见 [README](README.md) 的编译和配置准备。复制 duck、walk.py、keys.sh、clipping.py、duck-core.service、install-core.sh 到控制目录，在 web/ 放 remote.py 和 remote.html，web/deps 安装 websockets 15.0.1，执行 `./install-core.sh`。上层文件用同一文件系统临时文件再改名替换，单独重开网页即可，不重启核心。
- 核心更新先在开发机运行 `compat/bringup/prepare.sh && compat/bringup/build.sh`。将 `build/bring/aarch64-unknown-linux-gnu/robotd` 传到板端 staging 路径。执行 `./duck deploy stage-auto/robotd --json`。预检新二进制、坐下休息、释放总线、替换并落盘、启动并报告哈希。仅重启用 `./duck restart`。二者默认不上力，`--stand` 会实际起立，目前不宜无人执行。停止当前移动可随时用 stop。

## 本机实测边界

- 14 轴承重站立，嘴卸力。在受保护的行走轮次，网页无方向键所有权时打断了 CLI 前进。采到 walk 48 拍、settle 100 拍，随后回到 stand。右移 −0.40、左移 +0.30 有可见位移及偏航，左右转向和前进左转有可见效果。以上为速度请求，非推荐固定值。后退 −0.16、−0.24 无明确迈步，−0.30 出现后退并在收步时摔倒。
- 电源曾在翻身时中断，主机和 PDB 重启，原因未确定。主机的文件系统提交间隔为 600 秒，重启后程序头损坏。重新部署已增加落盘与文件头检查。另一次跌倒，切换增益并回读后当拍目标过期，旧程序退出。修复后仅在增益已核实且时间不足时推迟当拍位置发送，下一拍重新取样，已观察到降增益、着地和交回策略完成。
- 原版下坐多次自主完成，也出现过后仰压到散热片。未验证任意倒地姿态的无人恢复。运行中搬动会触发恢复策略。

### 地面坐姿起立

`./duck start` 后从稳定屈膝坐姿执行 `./duck stand`。控制器必须看到机身接近直立、腿部接近作者坐姿。脚在前方、腿架着地、背部供电板不承重，前后留出调整步的余量。下坐保留本机 −36° 颈部请求，起立先清零并等颈部回到实测起始范围。关节接管从当前位置向坐姿内收，未放宽运动限位。默认入口是板端 CLI，直接发上游 sit_toggle 仍走原版网络。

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

在板端的独立终端执行 `./duck capture --ticks --time 7 --out /tmp/up.jsonl`，或用 `--out -` 将原始控制帧流式传回开发机。此模式记录传感器、姿态、网络观察和动作、滤波、限位、实际发出的计数及当拍增益。仅在请求期间写入共享内存，读取结束后删除该次临时文件。对照记录执行以下命令。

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
