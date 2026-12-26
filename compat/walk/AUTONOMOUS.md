# DuckBuddy 板端操控与交接

适用分支 `test/r16-autonomous`，基线 `6549d6c`，上游 r16 固定在 `4f95c077e11874ee2eae00cbe75e12a69ad4b0d1`。原电池仍在，另有背部外接供电板。起立、后退、下坐和跌倒恢复均未达到无人看护条件。实验前检查落脚空间、线与散热片，人在旁能防跌并立即断电。起坐不使用零位架。

## 板端入口

SSH 到板端后执行 `cd ~/r16-walk`。从开发机也可以用 `ssh "$BOARD" 'cd ~/r16-walk && ./duck status --json'`。服务管理需要板端 sudo，必要时使用交互终端。只让 duck-core 持有 UART。不要同时起旧服务、串口工具或第二份 robotd。

|操作|板端命令与确认方式|
|---|---|
|启动与查询|`./duck start` 启动控制和反馈，冷启动不上力。用 `./duck status --json` 查看反馈、IMU、扭矩 ID、策略、关节、温度、电压和周期。服务停用时只报告 shutdown，不推断物理扭矩。|
|坐姿接管|`./duck brace` 用于已观察过的自然折叠坐姿，从编码器位置向坐姿过渡 2 秒，再接 sit。托架、被压住、绕线或未知关节姿态不可直接使用。|
|起立实验|`./duck stand` 走原版模型。识别为坐姿或坐姿卸力后颈部折下时先恢复坐姿。另有显式实验 `./duck stand --staged`，只用于有人在旁保护的分步起立。两条路径均曾跌倒。不要串行自动重试。|
|移动|`./duck move --vx 0.16 --time 1 --json`，可组合 `--vy` 和 `--yaw`，正方向为前、左、左转，单位 m/s、m/s、rad/s。板端计时并收步。看 motion、interrupted、实测关节和外部画面，指令值和里程计不能证明位移。|
|停步|`./duck stop` 使在途任务失效并调用 robot.stop，收步后保持上力。关闭网页不会卸力。|
|网页|`./keys.sh` 在独立终端前台运行，只在可信局域网使用，打开打印的完整链接。可指定板端局域网地址。W/S/A/D 或方向键，均请求 0.16 m/s，空格、Esc、停止按钮可抢占。后退和横移在该速度可能原地不动。|
|头颈|`./duck head --yaw 15` 按度给模型请求，`./duck head` 清零。看 head_feedback_deg 和 joints，站立网络对偏航请求的响应很小。|
|坐下及休息|`./duck sit`，`./duck rest`，`./duck rest --deep` 分别以坐稳、仅 4 个头颈轴上力、全卸力为目标。电源板可能先触地。用 torque_ids 判断实际驱动，深休息仍可显示 enabled。|
|唤醒与恢复|`./duck wake` 唤醒，`./duck recover` 请求站立。倒地冷接管调用作者 rise_on_standing。正常跌倒由原版 limp_fall 降增益、检测落地、limp_pose、交回站立网络。低增益时仍可能有扭矩。|
|退出|`./duck shutdown` 尝试坐下、深休息、确认卸力再停控制器，不关机。无法坐稳时先托住躯干，再 `./duck relax`，核实扭矩为空，最后 `./duck shutdown`。独立网页按 Ctrl+C 结束。|

命令等待超时仅表示未确认成功。若恢复无进展，停止试验，躯干有可靠支撑时卸力。掉线、异常发热、卡死或无法确认扭矩时支撑并切断电源。地面模式异常退出可能保持最后目标。异常后先看 `journalctl -u duck-core -n 30`、`/sys/module/pdb_uart/refcnt` 和 `/dev/shm/duck-policy.transaction`。确认旧控制器已退出、驱动引用为 0、事务确定且有支撑，才能独立执行 `./bench relax` 并复读。不删除未知事务，不盲目重发。启动时检测到残余上力会拒绝接管。

## 观察、配置、更新

- `./duck capture --time 4 --out /tmp/one.jsonl` 按需记录到新文件。`python3 clipping.py /tmp/one.jsonl --phase staged` 统计实际采到的帧。trace.raw 为模型原始动作，trace.author 为处理后的目标，output.safe 经 r16 Safety，output.bounded 经本机几何或接管插值，output.sent 为最后发出的寄存器值，joints 为实测弧度。用 ids 和扭矩掩码对齐，非推理阶段没有 raw。trace 的累计统计来自控制线程，IPC 短采集可能漏帧。
- `./duck camera --out /tmp/head.jpg` 或 `./duck camera --out /tmp/head.mp4 --time 3` 使用机载相机。已有 tofd 时执行 `./duck depth`。本机可用 `systemd-run --user --collect --unit=duck-depth "$HOME/robot/tofd" --bus /dev/i2c-2 --socket /tmp/tofd.sock` 按需启动，结束后 `systemctl --user stop duck-depth`。
- 本机 current/profile.json 在原 verified 配置内设置 `"six_face": true` 和 `"sit_neck_deg": -36`。换板后复核六面补正，外接载荷变化后复核下坐头颈请求。两项缺省均关闭。下坐用 robot.head 让重心前移，起立清零。没有修改 PDB、舵机 EEPROM、增益、限流和模型权重。
- 已安装的 duck-core.service 不自启、不自动重启，CPU6，控制线程 SCHED_RR 10。首次安装见 [README](README.md) 的编译和配置准备。复制 duck、walk.py、keys.sh、clipping.py、duck-core.service、install-core.sh 到控制目录，在 web/ 放 remote.py 和 remote.html，web/deps 安装 websockets 15.0.1，执行 `./install-core.sh`。上层文件用同一文件系统临时文件再改名替换，单独重开网页即可，不重启核心。
- 核心更新先在开发机运行 `compat/bringup/prepare.sh && compat/bringup/build.sh`。将 `build/bring/aarch64-unknown-linux-gnu/robotd` 传到板端 staging 路径。执行 `./duck deploy stage-auto/robotd --json`。预检新二进制、坐下休息、释放总线、替换并落盘、启动并报告哈希。仅重启用 `./duck restart`。二者默认不上力，`--stand` 会实际起立，目前不宜无人执行。停止当前移动可随时用 stop。

## 本机实测边界

- 14 轴承重站立，嘴卸力。在受保护的行走轮次，网页无方向键所有权时打断了 CLI 前进。采到 walk 48 拍、settle 100 拍，随后回到 stand。右移 −0.40、左移 +0.30 有可见位移及偏航，左右转向和前进左转有可见效果。以上为速度请求，非推荐固定值。后退 −0.16、−0.24 无明确迈步，−0.30 出现后退并在收步时摔倒。
- 电源曾在翻身时中断，主机和 PDB 重启，原因未确定。主机的文件系统提交间隔为 600 秒，重启后程序头损坏。重新部署已增加落盘与文件头检查。另一次跌倒，切换增益并回读后当拍目标过期，旧程序退出。修复后仅在增益已核实且时间不足时推迟当拍位置发送，下一拍重新取样，已观察到降增益、着地和交回策略完成。
- 下坐有一次独立成功，后续复试曾后仰压到散热片。浅休息、深休息、卸力退出、换程序、识别坐姿、无人工调整接回坐姿已实测。原版起立后倒，提前切模型及反向收颈均未解决，已撤销这两个试验。多种倒地姿态均未确认无人恢复。人工扶过的站立不能算自主起立。两次无人干预全流程尚未通过。

### 分步起立回放

按 [仿真环境](README.md) 配好依赖，在仓库根目录运行。

```sh
python3 compat/walk/simulate.py --staged docs/measurements/direct/seated.json --rear-g 40 --speed-lag 1 --vx 0 --duration 0 --save nominal
python3 compat/walk/simulate.py --staged docs/measurements/direct/seated.json --rear-g 40 --speed-lag 1 --vx 0 --duration 0 --actuator-scale 0.4 --save fitted
```

[起始姿态](../../docs/measurements/direct/seated.json) 的关节以弧度保存，俯仰横滚为度。[40 拍实测](../../docs/measurements/direct/staged.csv) 记录各 ID 的目标、反馈和采样到写入耗时。ID 24 被动，目标列为本机计算值。前倾后左右脚的转平请求错开 5 拍，俯仰反馈从第 43 个索引开始参与，最后 13 拍过渡到 Home，第 74 个索引交给原作者站立模型。没有足底压力反馈，不能据此确认承重。

40 g 是估重，仿真按躯干原点后 65 mm 集中载荷处理，不含电缆牵引和散热片接触。实机在 0.8 秒前倾触发保护，尚未走到俯仰修正。0.7 秒实测约 36°，原仿真约 15°。离线将 BAM 等效响应缩放至 0.4 后约 37°，同一批 40 拍的 14 轴角度均方根误差由 5.49° 降至 1.55°。这是同组数据拟合，不能据此反推实机增益或宣称已解决。再次试验先验证实际踝部跟踪和提前移重时机，避免原样重复摔倒。
