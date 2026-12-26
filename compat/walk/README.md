# r16 直连实验

> [!CAUTION]
> **严重事故 · 对 Codex 严重警告、记过批评。** 反复前扑撞地和高位直接卸颈造成的头部撞击都是 SD 卡座脱落的事故因素。用户为此深夜焊修。
>
> **严重警告，禁止钻牛角尖。** 不得为凑次数反复起落，也不得把低位稳定曲解成必须证明零间隙，反复要求用户确认。操作前必读[事故通报与停试要求](../../docs/起坐实机严重事故.md)。首次异常立即停止该批试验，禁止撞击重试。调试产物只放内存，经 SSH 回传，禁止写入 SD 卡。

当前实验分支请先读[整机操控与交接](AUTONOMOUS.md)。下文的台架命令和历史验收不能和常驻控制器同时运行。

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

## 关节标定与组合限位

[卸力测量记录](../../docs/measurements/direct/joints.csv)按 r16 顺序保留 ID、架上零位、方向测试位移和两端原始计数。所有正向动作读数均减小，ID 23 按实测将原候选 +1 修正为 −1。15 台中位已由硬件校准，软件偏移均为零。在板端实验目录用 `python3 calibration_store.py measured joints.csv` 导入，生成 measured 配置，只供读数和 Shadow 使用。实测两端没有同步记录其他关节姿态，不代表可以同时到达。

[控制限位](../policy/travel.rs)使用 r16 关节角，单位为度。下表是初筛的单轴范围，还要满足下方组合条件，不能当作已在实物上验证的极限。所有轴都用以 2048 为中心的绝对位置，不对大角度取模，拒绝跨圈反馈。

|关节|左侧 ID 与角度|右侧 ID 与角度|
|---|---|---|
|髋偏航|10　−19…27|15　−27…19|
|髋侧摆|11　−22…22|16　−22…22|
|髋俯仰|12　−82…65|17　−65…82|
|膝|13　−55…70|18　−70…55|
|踝|14　−18…67|19　−67…18|

- 右腿先整体反号按左腿计算，再反号还原。内收时用足部到中面的余量限制转髋，髋外转还受躯干和电池壳约束。根据髋和踝俯仰联合约束屈膝，勾起脚尖可增加部分屈膝余量，避免脚壳靠近髋架。角度约束是由几何扫描选取的保守线性近似。
- 颈俯仰 ID 20 为 −65…48，头俯仰 ID 21 为 −45…90。颈俯仰不得超过头俯仰加 20°，控制头壳到躯干的距离。
- 偏航 ID 22 为 ±145，侧摆 ID 23 为 −9…13。偏航超过 ±10° 时，侧摆收至 ±3°。实测单轴都能达到的 −45° 偏航和 −9° 侧摆同时出现时，模型中俯仰架与头底壳相交。切换区域时依据反馈和上次目标先经过两者重合的范围。下喙 ID 24 参考范围 0…21，行走策略不驱动嘴，卸力下实际开度不受软件控制。
- 上力前检查当前姿态，Shadow 与真实控制共用组合限位。实机复用原作者的动作平滑、增益和关节限制，另按本机装配收窄关节范围，直接发送换算后的寄存器值。软限位无法控制卸力关节、惯性或卡线，也无法阻止手动绕圈。线材未作拉力或长度拟合。

### 离线复核

先执行 bringup 的 prepare.sh，在有 Rust、NumPy、MuJoCo 4.2.0、python-fcl 0.7.0.11 的开发机运行 `python3 compat/walk/check_travel.py`。脚本直接编译控制器中的限位函数，按 4096 计数取整。装配 CAD 的零姿态对应 r16 Home，先减 Home 再按轴方向转换。14 根公共轴在 Home 下的轴线间距最大约 1.37 mm，嘴另按闭合零位处理。

2026-12-26 检查架上零位、Home 与 8000 个随机、边界及镜像组合。176 对简化碰撞几何的抽样最小间隙约 0.12 mm。排除相邻刚体及 Home 已重叠的凸包，另外用原始三角网格检查俯仰架与头底壳的 873 个角度组合，最小间隙约 0.58 mm。张嘴 21° 时另扫 885 个姿态，下喙到选定颈部和头架零件的最小间隙约 3.01 mm。这是有限静态筛查，未覆盖全部零件、实际装配公差及带载变形。动态起坐、翻滚仍可能出现碰撞。

## r16 原作者模型闭环仿真

从仓库根目录执行。仅在开发机使用，仿真子命令通过标准输入输出逐拍交换数据，不连接机器人。使用项目固定的 r16 源码、HD-1910 2S 的 806 g 完整碰撞场景和五份校验过的权重。复测使用 Python 3.13、MuJoCo 4.2.0、ONNX Runtime 1.32.0、NumPy、colorama 及 [BAM](https://github.com/Rhoban/bam/tree/a3d02daa3d97c0af5736bc9f47b3209537db7141)。Python 环境需要可供 Rust 加载的 libonnxruntime。

```bash
compat/policy/prepare.sh
(cd compat/policy && source env.sh && cargo build --locked --release)
git clone https://github.com/Rhoban/bam.git build/walk/simulation/bam
git -C build/walk/simulation/bam checkout a3d02daa3d97c0af5736bc9f47b3209537db7141
export ORT_DYLIB_PATH=$(python3 -c 'import pathlib,onnxruntime as o;print(next((pathlib.Path(o.__file__).parent/"capi").glob("libonnxruntime.so.*")))')
python3 compat/walk/simulate.py --vx 0.12 --save low
python3 compat/walk/simulate.py --vx 0.20 --save walk
```

[仿真入口](simulate.py)采用实测关节 ID、方向、零位和理想机身 IMU。默认 full 仅在原作者基础上应用本机关节范围；reference 使用原作者关节范围。HD-1910 M6，7.4 V，1.3 A，目标延迟 12 ms，±1° 齿隙。运行 `python3 compat/walk/simulate.py --vx 0.16 --duration 2`，从 STAND 起步，两脚各落地四次，前移 21.0 cm、侧移 9.7 cm；reference 前移 23.0 cm、侧移 9.3 cm。两组跟踪误差均可达 505 计数。未覆盖实际载荷、线束与板载姿态偏差。

## 控制入口

从根目录执行 `compat/policy/prepare.sh`、`compat/bringup/prepare.sh`、`compat/bringup/build.sh`、`compat/walk/build.sh`。按 [UART7 安装说明](../../docs/ORANGEPI.md) 使用本分支的模块。板端独立目录放入以下文件。

- build/bring/aarch64-unknown-linux-gnu/robotd 和 build/walk 下的 bench、capture
- 本目录的 walk.py、bringup 的 calibration_store.py 与 stage 生成的 model.json
- policy 的 mapping.toml、models.sha256、原版 walk-hd1910.toml 和 policies 目录

首次执行 `python3 calibration_store.py init` 仅生成候选配置。保留原服务禁用状态。控制使用独立的 control.sock。只允许同时启动一个进程。用 `./walk.py run read` 看反馈，`./walk.py run shadow` 执行只读推理。可加 `--record /tmp/一次性文件名`，用 timing.py 分析。默认不记录。Ctrl+C 结束。

### 实机测试条件

须先完成现场逐轴测量及姿态确认。用 calibration_store 的 draft、verify 同步映射和实测限位。不得把候选值或模拟记录作为物理标定。机械行程应包含 Home，且软件偏移后不能跨圈。HD-1910 2S 按[原作者 r16 配置](https://github.com/Animan-AI/DuckBuddy/blob/d958628a8398960a5dbfc39c9d9d9fb04913a5a6/deploy/opi-image/r16/README.md)使用 0.65 mA/计数，目标与反馈共用此比例。控制出口接受 1–2000 计数，上限对应 1300 mA。

现场确认固定、无干涉、供电和急停后，先在支撑状态逐台用 `./bench nudge ID DELTA LOWER UPPER CURRENT_COUNTS [KP]` 验证。KP 默认 5，可指定 1–20，单轴试验只写 RAM，不改变策略增益。CURRENT_COUNTS 以原始计数输入，首次验证从较低限流开始。DELTA 带方向，绝对值最多 36。以测得的安全范围约束位置。只给选定 ID 写临时增益、目标与扭矩，重新采集当前位置后先写同位置六字节目标，再确认上力。1.2 秒内平滑往返并卸力，核对全部扭矩。

[首次左踝 ID 14 实测](../../docs/measurements/direct/ankle14-kp5.csv)共 60 拍，Kp 5、Kd 0、速度码 16、限流码 200。目标从 2053 到 2077 再回到 2053，下一拍目标回读与上一拍发送值一致。位置未变化，峰值电流绝对值 38 计数，约 24.7 mA。结束后 15 台扭矩均读回 0。本次通过通信与卸力检查，未通过运动检查。

[左踝后续对照](../../docs/measurements/direct/ankle14-trials.csv)在左脚移出零位架后进行。保持限流 200 计数、速度码 16，Kp 8 下两次动作方向都与目标一致，回位或位移量未达验收条件。Kp 20 下从 2074 发到 2050，实际最低 2060，回程结束 2068。峰值 49 计数约 31.85 mA，电压 7.3 V，温度 22°C。保持段末同向位移至少为指令的三分之一，回程误差不超过 10 计数才记为通过。每次均核对全部卸力。该结果只说明这一个关节在诊断增益下可受控往返，策略增益未变。

通过单关节验证后，显式运行 `./walk.py run bench`。首次下地前另行确认支撑、断电和场地。只要有人托住主要重量且能承接随时卸力，仍使用 bench。独立承重时才使用 `./walk.py run ground`。两种模式启动均不上力。另一个终端按阶段操作。

|命令|效果|
|---|---|
|./walk.py status|检查反馈年龄、控制状态和电池。等 2S 识别与 IMU 就绪|
|./walk.py hold|在卸力且未启用策略时保持实测位置，嘴保持卸力。命令应答只表示收到请求，需用 status 确认 powered 为真|
|./walk.py init|按原作者状态机上力并回 Home，坐姿可能启动起身策略|
|./walk.py enable|启用作者策略。按原状态机，从卸力状态执行也可触发上力，严禁在架上执行。嘴保持卸力|
|./walk.py move 0.16 2|向作者控制器申请前进 2 秒，结束时清零速度。需先启用策略|
|./walk.py steps|同上，使用相同的 robot.move 和 robot.stop|
|./walk.py stop|停止速度指令，保留站立策略|
|./walk.py disable|关闭策略，按作者逻辑回 Home，仍有扭矩|
|./walk.py relax|托稳后才卸力|

台架模式正常退出会尝试卸力，地面退出保留最后目标，必须托稳并确认卸力后再退出。若守护程序发现控制线程停更，会终止进程，不自动重启。台架子进程被信号杀死时，仅在交接确定后尝试独立卸力。完全失联、事务未知或整机进程同时被杀时无法保证软件卸力。现场立即支撑并断电。不要删除事务文件。无其他持有者且交接正常时，托稳后可单独运行 `./bench relax`，以退出码 0 确认扭矩回读。


### 零位架辅助回中

卸力后头颈会下垂，折叠姿态不能直接拉到 Home。先在零位架摆正，确认支撑、供电、现场断电和手已离开关节，再用 `hold` 保持。只在闭嘴端允许被动嘴多出最多 4 个计数，驱动轴限位不变。确认保持平稳后托住躯干取出，遇阻时托稳并卸力。架上禁止 init 和 enable。完全脱架、脚底轻触地面后才用 `init`，从实测位置用 2 秒过渡到 Home。托住整机再用 `relax`，确认 powered 为假。未通过承重验证前保持人工支撑。正常保持和策略运行不定时卸力。

首次原位保持时，普通调度下出现反馈耗时超过 17 ms 的周期，控制器拒绝过期写入并退出。独立卸力并逐台确认后复测。复测只将 robotd 的 control 线程设为 SCHED_RR 优先级 10，进程退出即失效。控制器启动后、上力前，在板端执行并确认只选中一个线程。

```bash
tid=$(ps -T -p "$(pgrep -x robotd)" -o tid=,comm= | awk '$2=="control"{print $1}')
sudo chrt -r -p 10 "$tid"
chrt -p "$tid"
```

实机由零位架取出后人工托住回中，100 拍完成过渡，随后保持约 0.45 秒并卸力。回中和保持的 124 拍从读取到写完平均 13.72 ms，最大 14.51 ms。单轴电流峰值约 98 mA，保持末期误差最大约 3.5°（颈俯仰）。控制器退出及独立复读均确认 15 台扭矩为 0。上力时临时增益、采样、目标预填和扭矩确认跨过一个周期，期间不执行策略。


### 运行方式与历史对照

旧版台架入口为 `./walk.py run bench --six-face`。从原作者控制器得到的目标经 r16 Safety 和本机行程检查后，按 ID、方向、零位转换，使用原作者 6 字节目标块逐拍写入。取消测试时附加的 Home 附近限幅、逐拍位移上限、足底替代姿态、目标超前窗口、320 计数停机、倾角截断与速度命令上限。仍保留硬件通信、供电、温度、电流异常处理。不要从无保护的姿态直接上力；现场需要有人能承接意外卸力。

当前优先读 profile.json 中的 six_face，可用 `--no-six-face` 禁用或 `--six-face` 临时启用[当前 PDB 的六面补正](../policy/tilt.rs)，换板请去掉。姿态估计先用[历史数据](../../docs/measurements/pdb/six-faces.csv)扣除加速度计三轴中点并校正增益，再用陀螺减芯片实时零偏积分，静态比力近 1 g 时用 0.6 秒时间常数校正倾斜。保持原始固件和控制器权重不变。架上同一批 512 帧 Shadow 平均倾角由 10.69° 降到 0.98°，不代表精密角度真值。

历史记录保存在 `c088552`。当时用补正和额外限幅完成了受保护站立、独立承重。两次试走未成功。第二轮实机 40 拍步态推理中，39 次目标变化有 32 次至少一个腿部关节达到 35 计数的单拍上限。左膝目标跨度 321，实测只动了 97 个计数。现场观察脚底擦地、机身前倾，人工扶正后恢复站立。该版本的 balance 和 steps 启动模式已删除。

### 实机自主行走与停止

实验分支 `1117b73`，供电板已固定，500 kbps，HD-1910 2S。行走权重 `hd1910_walk_m6_lateral_9497.onnx` 的 SHA-256 与作者文件一致。未改权重或手写轨迹。电流换算 0.65 mA/计数，限流 1300 mA，速度码 250，作者增益，嘴卸力。启用此 PDB 专用六面补正。现场有人员在旁防跌，确认双脚交替离地、自主向前移动并收步站稳。未用外部定位测量距离。

|阶段|结果|
|---|---|
|起步与行走|发送 0.16 m/s 前进请求 2 秒，原版平滑下 walk 持续 104 拍，约 2.08 秒|
|停止|robot.stop 清零速度，settle 100 拍，自动回到 stand，未卸力|
|行走 104 拍采样至写完|平均 13.86 ms，P99 14.77 ms，最大 14.87 ms，50 Hz|
|目标与实际反馈|左膝目标跨度 856 计数，位置跨度 364 计数；右膝分别为 821 和 377。单轴电流绝对值峰值约 269 mA|

历史前进实验使用板端独立部署目录内的 `./walk.py run bench --six-face`。从另一终端依次执行上表的 hold、脱架后 init、现场在旁保护时 enable，站稳且前方有空间才执行 steps。要中途停步时用 stop。结束时必须托稳躯干，再用 relax，确认 status 返回 powered 为假，最后关闭控制程序。控制线程按前文设置临时实时优先级。此记录只覆盖一次短程前进和停止，未验收转向、长距离或反复起停。

## 局域网键盘遥控

将 [remote.py](remote.py) 和 [remote.html](remote.html) 放在板端 `walk.py` 同一目录，安装 Python 依赖 `websockets==15.0.1`。在控制器已运行的情况下，用 `python3 remote.py --host "$LAN_IP" --port 8784` 启动，其中 LAN_IP 是板端局域网 IPv4 地址。用浏览器打开启动时打印的完整链接。默认每次启动生成新密钥。仅在更新网页服务时，可用 `--token-file` 读取受保护的当前会话密钥来保留原链接。仅限可信局域网，HTTP 传输没有加密，不要转发链接或将端口暴露到公网。本次部署使用独立的临时用户服务 duck-keys，重启不自启。

- 按住 W / ↑ 前进，S / ↓ 后退，A / ← 左移，D / → 右移，松开停步。四个方向速度请求均为 0.16 m/s，左右按鸭子自身方向，左移为正 vy，右移为负 vy，转向速度为零。每次一个方向。手机可长按对应按钮。首次后退、横移请短按并在旁保护。
- 空格、Esc、停止按钮、松键、页面失焦或隐藏都会停止遥控请求。页面每 60 ms 刷新按住状态，服务端在 240 ms 内未收到新操作时请求停步；控制进程还保留 r16 自身的指令超时。收步仍由原模型完成，机身可能继续移动一段距离。停步保持上力，现场断电用于紧急情况。
- 页面只访问现有 control.sock 的状态、速度及停止接口，不打开 UART，不提供上力、卸力或启动策略的操作。只允许一个页面同时发送方向，其他已授权页面可停步。断线重连后需重新按键。关网页不会关闭站立策略，结束时先托住躯干，再在板端执行 `./walk.py relax` 并确认卸力。
- 开发机安装相同 Python 依赖后可执行 `python3 compat/walk/test_remote.py`，用模拟控制接口验证抢占、松键、状态过期和心跳丢失。
