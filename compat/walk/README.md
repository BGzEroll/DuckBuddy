# r16 直连实验

## 卸力标定

先在开发机按 [bringup](../bringup/README.md) 准备 r16 和 MuJoCo 环境。先停所有总线访问程序并确认支撑、卸力、事务和电池，再从仓库根目录运行。BOARD 是香橙派 SSH 别名。浏览器在同一可信局域网访问开发机的 8782 端口。默认只监听本机。

```sh
make -C code/orangepi -j4
mkdir -p build/walk
aarch64-linux-gnu-g++ -std=c++17 -O2 -Icode/orangepi/io compat/walk/capture.cpp code/orangepi/build/libio.a -o build/walk/capture
ssh "$BOARD" 'mkdir -p ~/r16-walk'
scp build/walk/capture "$BOARD:r16-walk/"
MUJOCO_GL=osmesa python3 compat/walk/calibrate.py --render
python3 compat/walk/calibrate.py --listen "$LAN_IP" ssh "$BOARD" ./r16-walk/capture
```

1. 仅首次放入零位架，确认头、躯干、双脚和闭嘴位置。按「记录全身零位」，一次采集 6 帧，按 ID 10–24 保存到 build/walk/jig.json。已有零位时直接进入方向页，页面不可覆盖零位。
2. 托稳躯干取下鸭子。在「方向」页点「记录起点」，读完再按绿色动图方向动 5–10°，停稳后点「确认方向」。按[舵机位置图](../../model/cad/previews/DuckBuddy-servo-ids.png)和 [mapping.toml](../policy/mapping.toml) 的固定 ID 单播读取当前舵机，其他关节可以自由活动。零位偏移取对应 ID 的架上零位减 2048。
3. 在「行程」页分别记录正向、反向能安全到达的位置。点两侧按钮可切换方向或单独重测一端。嘴只测张开，闭合端使用架上零位。动图仅示方向，遇阻即停。页面将显示实测范围和站姿参考，覆盖不足时保留测量并提示。重复测方向时，只有方向改变才清除本轴行程。
4. 结果逐次保存到 build/walk/manual.json。positive、negative 为两端编码器读数，limit_rad 为按正方向换算的弧度下限、上限，home_ok 表示是否覆盖作者站姿。只采集关节，无需 IMU，结果不自动应用。结束后检查 capture exit 0 和事务标记，再切换总线使用者。

`--render` 在开发机生成 29 段循环 WebP 到 build/walk/motions/。腿和头颈按作者 joint_align 关节轴渲染，左右腿分别取同侧视角。嘴使用本项目带下喙的 MuJoCo 装配模型。动图不送入控制程序。离线检查可执行 `python3 compat/walk/test_calibrate.py`。

### 2026-12-26 实机中位校准

[15 台校准前后和断电复读](../../docs/measurements/direct/center.csv)。全部校正值断电后保留，架上位置 2048–2049，锁 1、扭矩 0。日常操作无需重复写中位。更换舵机或重装舵盘后重新核对。

单独的 build_center.sh 仅在明确授权 EEPROM 校准时使用，KDIR 指向 BSP 头文件。临时 PDB_JIG 模块只放行舵机单播写 55 锁位和 0x0B 固定 2048，禁止上力、目标、同步写和直接写偏移。不要装成开机模块。备份原始寄存器，卸力固定，核实零位后逐台执行 `./center center ID 校准前读数`。先试一台，确认校正值、锁和位置后再继续。出现未确认事务立即停止。完成后恢复普通驱动，保持在架并断电复验，再采集全身零位。校准前读数不得作为校准后的软件偏移。

## 控制入口

从根目录执行 `compat/policy/prepare.sh`、`compat/bringup/prepare.sh`、`compat/bringup/build.sh`、`compat/walk/build.sh`。按 [UART7 安装说明](../../docs/ORANGEPI.md) 使用本分支的模块。板端独立目录放入以下文件。

- build/bring/aarch64-unknown-linux-gnu/robotd 和 build/walk 下的 bench、capture
- 本目录的 walk.py、bringup 的 calibration_store.py 与 stage 生成的 model.json
- policy 的 mapping.toml、models.sha256、原版 walk-hd1910.toml 和 policies 目录

首次执行 `python3 calibration_store.py init` 仅生成候选配置。保留原服务禁用状态。控制使用独立的 control.sock。只允许同时启动一个进程。用 `./walk.py run read` 看反馈，`./walk.py run shadow` 执行只读推理。可加 `--record /tmp/一次性文件名`，用 timing.py 分析。默认不记录。Ctrl+C 结束。

### 实机测试条件

须先完成现场逐轴测量及姿态确认。用 calibration_store 的 draft、verify 同步映射和实测限位。不得把候选值或模拟记录作为物理标定。机械行程应包含 Home，且软件偏移后不能跨圈。原版 0.65 mA/count 与资料有分歧，控制出口只接受 1–200 计数。使用前核实适用的比例与限流。原始配置产生 2000 计数，会被拒绝。

现场确认固定、无干涉、供电和急停后，先在支撑状态逐台用 `./bench nudge ID DELTA LOWER UPPER CURRENT_COUNTS` 验证。参数均用原始计数，DELTA 带方向，绝对值最多 36。以测得的安全范围约束位置。只给选定 ID 写临时增益、目标与扭矩，重新采集当前位置后先写同位置六字节目标，再确认上力。1.2 秒内平滑往返并卸力，核对全部扭矩。

通过单关节验证后，显式运行 `./walk.py run bench`。首次下地前另行确认支撑、断电和场地，才可使用 `./walk.py run ground`。启动不会上力。另一个终端按阶段操作。

|命令|效果|
|---|---|
|./walk.py status|检查反馈年龄、控制状态和电池。等 2S 识别与 IMU 就绪|
|./walk.py init|按原作者状态机上力并回 Home，坐姿可能启动起身策略|
|./walk.py enable|启用策略，从卸力状态也会触发上力。嘴保持卸力|
|./walk.py move 0.08 0.5|申请 0.5 秒短距离前进，然后清零速度。需已启用策略|
|./walk.py stop|停止速度指令，保留站立策略|
|./walk.py disable|关闭策略，按作者逻辑回 Home，仍有扭矩|
|./walk.py relax|托稳后才卸力|

台架模式正常退出会尝试卸力，地面退出保留最后目标，必须托稳并确认卸力后再退出。若守护程序发现控制线程停更，会终止进程，不自动重启。台架子进程被信号杀死时，仅在交接确定后尝试独立卸力。完全失联、事务未知或整机进程同时被杀时无法保证软件卸力。现场立即支撑并断电。不要删除事务文件。无其他持有者且交接正常时，托稳后可单独运行 `./bench relax`，以退出码 0 确认扭矩回读。
