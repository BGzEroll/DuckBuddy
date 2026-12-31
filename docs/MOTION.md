# r16 基础运动

**状态：已通过离线闭环和实机只读 Shadow，尚未进行本版实机运动验收。** 动态操作需要单独授权。先读[事故通报](https://github.com/BGzEroll/DuckBuddy/blob/7a5358c24f88747625299b7559e58faaaecda088/docs/起坐实机严重事故.md)和[总线交接要求](ORANGEPI.md)。不启动旧控制器，不设开机上力或故障自动重启。

## 构建和静态检查

在开发机上从仓库根目录构建。需要 AArch64 GNU C++17 工具链和 ONNX Runtime 1.28.3 的 Linux AArch64 SDK。可从已装 r16 的板上只读取得 SDK，BOARD 为配置好的 SSH 目标。

```sh
mkdir -p code/orangepi/build/ort
ssh "$BOARD" 'cd ~/robot/onnxruntime-linux-aarch64-1.28.3 && tar cf - include lib' |
    tar xf - -C code/orangepi/build/ort
make -C code/orangepi -j4 all motion ORT="$PWD/code/orangepi/build/ort"
```

`make -C code/orangepi models` 可从固定 r16 发布包解出三个网络至 `build/policies` 并核对 SHA-256。板上已有匹配模型时直接使用，无需下载。构建和执行均不依赖实验分支。

现场已有实体支撑、控制服务未运行、UART7 无持有者、无运动许可文件和非空事务标记时，按[同步接口](ORANGEPI.md)检查卸力状态。以下仅在板上内存目录运行，只读命令不申请运动权限。

```sh
ram=$(ssh "$BOARD" 'test "$(findmnt -n -o FSTYPE /dev/shm)" = tmpfs && mktemp -d /dev/shm/duck.XXXXXX')
tar cf - -C code/orangepi/build duck -C ../motion models.sha256 |
    ssh "$BOARD" "tar xf - -C '$ram'"
ssh "$BOARD" "cd ~/robot/policies && sha256sum -c '$ram/models.sha256'"
ssh "$BOARD" "cd '$ram' && LD_LIBRARY_PATH=\$HOME/robot/onnxruntime-linux-aarch64-1.28.3/lib ./duck status"
ssh "$BOARD" "cd '$ram' && LD_LIBRARY_PATH=\$HOME/robot/onnxruntime-linux-aarch64-1.28.3/lib taskset -c 6 ./duck shadow ~/robot/policies 1000" > shadow.csv
```

`status` 单独开只读会话，列出逐轴角度和电流绝对值。已有交互会话时直接在该会话输入 `status`。Shadow 先预热三个网络，再逐拍运行站立网络、动作转换与同一份机械约束，全部存于内存。首行为会话状态，随后为 CSV。以 `planned_ns - start_ns` 计算读算耗时，`finish_ns` 为快照收齐时刻。关闭只读会话复查扭矩。总线或读数异常时停止，不重发、不清事务标记。

## 动作交接

仅在取得相应实机授权后，才可在板端内存目录用 `LD_LIBRARY_PATH=$HOME/robot/onnxruntime-linux-aarch64-1.28.3/lib taskset -c 6 ./duck run ~/robot/policies` 启动前台交互。此入口会申请会话运动权限，启动后仍卸力。逐项观察反馈，不串联批量命令。现场要能防跌、接住机身与头壳并立即断电。脚下平整，线缆、散热片、卡座和供电板不承重。首次异常立即终止当批试验。

|输入|前提和结果|
|---|---|
|`take`|仅用于已核实的卸力地面坐姿，等 `ready=1`。嘴保持卸力，其余 14 轴按增益回读后的复采值预填。从实际预填位置过渡 100 拍，折腿到位后稳定 30 拍再接坐姿网络。|
|`stand`|坐稳 `seated stable>=23` 后清除头颈请求，等实际颈部回到 12° 附近。左脚先落、右脚跟进、双腿伸展，最后 40 拍渐入站立目标。参考已到末端但支撑无进展 50 拍时进入 `paused`。|
|`move vx vy yaw seconds`|站稳 `stand stable>=50` 后发送有时长的速度请求。依次为前、左、左转，单位 m/s、m/s、rad/s 和秒。命令时长按采样起点计，实际位移需外部核实。|
|`stop`|提前结束移动。速度请求回零，沿用 r16 的指令平滑与 100 拍行走网络收步，再交给站立网络，保持扭矩。|
|`sit`|从稳站开始，站稳预备后切 SitStand。依照俯仰和屈膝，在 −36°、−65°、−24° 三个颈部请求间交接。|
|`rest`|从稳坐的最后已发目标开始，双腿继续支撑，150 拍带力低放头部。到 `parked` 仍然持力。|
|`release supported`|操作者明确确认头部已低放且有实体支撑。须同时满足 `parked` 和底层当拍 `head_low`，再解除扭矩并回读。低位估计不能证明实际接触。|
|`abort` / `resume`|中断动作，按实测姿态和普通机械约束保持。只有重新确认接近坐姿或站姿且躯干直立才接回对应网络。|
|`quit`、终端断开或信号退出|结束程序。已持力时保留最后目标，报告 `robot_held`，不会自动卸力。正常退出前先确认 `off` 和 `torque=0000`。|

跌倒预测或确认倒地后转入 `fallen`，低增益跟随实测姿态，不自动起立或卸力。低增益仍然有力。不要在悬空或半蹲时卸力，也不要用退出重启替代正常低放。超时、断线、供电或存储异常时保留现场，先托牢再处理电源。

## 实现与已验范围

- [policy.cpp](../code/orangepi/motion/policy.cpp) 复用本机六面修正、安装变换、单次扣偏后的角速度和单位重力投影。61 个 FP32 输入依次是 3 维角速度、3 维重力、14 个相对姿态角、14 个上一拍速度、14 个上次原始动作、13 个命令槽。电流绝对值用于状态查询，不进入这三个网络。模型和舵机按同一关节顺序跳过嘴。
- [control.cpp](../code/orangepi/motion/control.cpp) 的唯一周期来源是 `robot_read`。在同一线程完成推理和 `robot_write`。增益回读超窗时保留前一目标，下一拍重新计算。接管首拍只预填，不追加策略写帧。接管腿部落点复用低放时的支撑姿态。若低位稳定且颈角已低于普通 −65° 下界，颈部从 Kp 3 随插值回到 Kp 10，腿部不降增益。首个普通目标仍可能因几何约束跳变，不能假定预填无误就可以无人看护。
- [rise.cpp](../code/orangepi/motion/rise.cpp) 沿用本机 M6 支撑参考、足部倾角反馈和右脚转平前的颈部修正。无足底力传感器，阶段判据只估计支撑。
- [四组历史记录](https://github.com/BGzEroll/DuckBuddy/tree/7a5358c24f88747625299b7559e58faaaecda088/docs/measurements/direct) 共 1199 拍。按日志提供的初始历史、姿态及阶段命令重新推理 831 拍，另有 318 拍分步起立、50 拍旧跌倒处置。旧版直接起立和倒地后自动回姿只用于失败对照。每拍重建观测、动作和最终码，与 47efbcd3 的同输入基准比较，仅早期 staged-stand 第 202–205 行颈部因后加的前倾修正而不同。按采集时版本对照，16786 个主动轴码一致。
- MuJoCo 闭环使用 M6、40 g 后载、3.5 mm 小腿接触余量、14 ms 延迟、7.38 V。AArch64 模拟总线完成接管、起立、稳站、行走、转向、收步、下坐、低放和模拟支撑确认释放。实机没有验证力矩、实际支撑、步幅或带载时序。响应变化曾引起后倒，较低的速度请求可能原地踏步。
- 本机单线程 CPU6 静态 Shadow 1000 拍约 49.9998 Hz，读算 P50 / P99 / 最大为 10.957 / 11.223 / 11.274 ms，到 17 ms 提交时限最小余量 5.726 ms。零漏拍，无舵机写入。静态加速度模长平均 9.405 m/s²，均在原有重力融合窗口内。离线保持方向只改模长到 9.80665 m/s²，重力投影最大分量差低于 4×10⁻⁹，14000 个位置码不变。未按单姿态修改标定。
