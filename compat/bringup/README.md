# DuckBuddy r16 装机工作台与正式 robotd 只读版

[台架报告与准入结论](../../docs/measurements/bringup/README.md) · [资格 JSON](../../docs/measurements/bringup/qualification.json) · [上一阶段协议和策略审计](../../docs/measurements/policy/README.md)

**本页的工作台与服务使用 [500 kbps 直连](../../docs/ORANGEPI.md)，仅限只读。** 另见独立的[实机实验入口](../walk/README.md)。 上轮未知交接经现场断电检查后已另建会话。 机器人需保持固定。不要清空事务文件、启动旧装机程序、重试发送、只重启 Linux 或用其他程序打开 UART。停止进程不会使已上力的舵机卸力。

## 部署的组成

开发机运行原版 tools/bringup 与 tools/joint_align 的适配版，使用 SSH 连接板端。板端程序位于 `~/r16-ro`，与原版 `~/robot` 分开。通过 500 kbps UART7 独立访问舵机和 PDB，沿用 r16 板载 ORT 1.28.3。系统没有新的开机自启项。原作者的装机工具、直接串口后端、运动服务和 `duck-services on` 不适用于本阶段。

|模式|如何选择|设备与程序行为|
|---|---|---|
|FakeIo|独立临时 socket 上的 `--fake`|完整 robotd 生命周期，关节与执行状态全为模拟|
|记录回放|单元 duck-r16-replay，`--read-only --replay capture.jsonl --shadow`|不打开 UART。循环读已采集文件，每轮重建传感器解码历史。状态标签 replay，记录时钟不改写|
|实机只读|单元 duck-r16-ro，`--read-only --shadow`|真实全量反馈，50 Hz。原版控制状态保持未上力。Safety 对虚拟目标的处理只连接 FakeIo|
|实机控制|仅独立实验目录显式选择|工作台及只读服务没有这个入口|

默认启动不选择后端时拒绝运行。两个服务共享原版 /tmp/robotd.sock，不可并行启动。工作台开标定页只检查已有服务，绝不自动接管。网页端不下载 PDB 固件。不得用原厂升级工具切换控制机型。

## 构建与回归

Linux，Rust 2024、AArch64 Rust target、交叉 GCC/G++、C++17、Python 3.11+、Git、patch、xz、curl。需有 test/r16-compat 的 fcc3490 对象，浅克隆时先获取该分支。固定上游 opi-image-r16。prepare 由 git archive 解出副本，只在 build/ 中改造。工作台与原作者 EEPROM 回归需要原作者资料仓库中有该提交，程序不修改资料。

```bash
# 仓库根目录
compat/policy/prepare.sh
cd compat/bringup
./prepare.sh
./build.sh
./stage.sh
./package-workbench.sh
```

输出位于本目录 build/ 下，分别为 duck-r16-ro-arm64.tar.gz 和 duck-r16-workbench.tar.gz。版本由 [构建脚本](prepare.sh)、[只读补丁](robotd.patch) 和 [模型哈希](../policy/models.sha256) 固定。原作者代码的 LICENSE 和 NOTICE 在展开的上游项目内。包仅用于自己的装机验证。

可在开发机 venv 安装 numpy、pillow、mujoco、onnxruntime、matplotlib，按需设置 `MUJOCO_GL=osmesa` 并安装 libOSMesa。ARM_ORT 指向从板载同版本目录复制到开发机的 ARM64 libonnxruntime.so.1.28.3，以 QEMU 运行，缺省不跑 QEMU。设置好本机 Python 环境后从 compat/bringup 运行。

```bash
export PYTHON=$(command -v python3)
export ORT_DYLIB_PATH=$(python3 -c 'import pathlib,onnxruntime as o;print(next((pathlib.Path(o.__file__).parent/"capi").glob("libonnxruntime.so.*")))')
./regression.sh
```

脚本仅本机运行。模拟器中的写入、EEPROM 及回中均与真实设备隔离。禁止把临时 PTY 构建部署到香橙派。

## 安装、恢复和隔离回放

将 ARM64 包复制到板上的空目录，解包后在该目录执行 `./install.sh`。若已有适配目录，脚本保留版本、草稿和回放，输出旧目录路径。脚本只安装静态用户单元，不启动。恢复时先停止本次应用和适配单元，再从解包目录运行 `./install.sh rollback 备份目录绝对路径`。不传备份路径则移出适配目录并撤掉两个单元。注意保留标定版本。板载 ext4 的 commit 间隔为 600 s，升级和标定提交显式执行文件系统同步。断电前仍需正常关闭系统。

仓库已提供 [完整 robotd 原始日志](../../docs/measurements/bringup/robotd.jsonl.gz)。解压为板上的 `~/r16-ro/capture.jsonl`。当前装机目录已经保留该文件。板端运行以下回放命令，无需 PDB。

```bash
cd ~/r16-ro
systemctl --user start duck-r16-replay
./apps.sh replay
python3 inspect_board.py
```

开发机解包工作台，或从仓库根目录运行以下命令。DUCK_HOST 是本机 SSH 配置的设备别名。浏览器打开 http://127.0.0.1:8780 ，零位页使用 8781。开发机未配置 SSH 公钥时用本机 SSH agent 或安全的交互式认证，凭据不进入参数文件。

```bash
export MUJOCO_GL=osmesa
python3 build/bring/src/tools/bringup/app.py --host "$DUCK_HOST" --replay
```

在另一个终端执行 `python3 compat/bringup/workbench_test.py` 会在回放模式写独立草稿、核对运动入口拒绝、渲染三种姿态，并使用板上真实 ToF 与摄像头做独立检测。不会写舵机。完成后在板上执行 `~/r16-ro/apps.sh stop`，再用工作台停止回放服务或运行 `systemctl --user stop duck-r16-replay`。

## 直连只读装机流程

robotd 默认每拍同步读取所有关节的完整 15 B 和 IMU。可用单元临时环境变量 DUCK_IO_HZ=100 选择位置速度和分组慢读，策略仍按 50 Hz 取样。每次调用使用更新的观测，跳过的采集拍由底层 tick 与 wire 中的 C 记录核对。IPC 名称 gateway.status 保留兼容工作台，direct 字段标识直连。禁止启动其他访问 UART 的工具。

1. **先处理故障。** 确认供电、HAT 接触、PDB、线束、支撑和没有其他控制者。对未知交接须完整切断 PDB、主控及舵机电源再重新上电。标记非空时禁止继续，临时标记因重启消失也不代表实物已断电。不要直接重复本次失败长测，应先独立验证接收修复。
2. **启动。** 查看 `systemctl --user is-active robotd-dev`、`cat /sys/module/pdb_uart/refcnt`、原作者服务禁运动条件与设备所有权。板上不应有 ttyS7、其他 robotd 或总线客户端。工作台去掉 --replay，点「启动 robotd」或板上 `systemctl --user start duck-r16-ro`，只选其一。先按已核实 ID 列表读取 40，确认 15 台都卸力，再读取各台 0–70，拒绝异常。默认单次运行上限 40 分钟，不自动重启。观察 `journalctl --user -fu duck-r16-ro`。失败立即查标记与日志，不能循环拉起。
3. **体检。** 总览核对后端、版本及 RAM 差异。舵机页显示本次实际发现的 ID 快照，0–55 是本次启动时读取，56–70 是最近一次周期反馈。HD-1910 电流按 0.65 mA/计数显示。总线体检统计 IPC 可见的不同样本，丢帧和时序以 robotd 全量日志为准。IMU 体检必须报告静态偏差。整机测试的麦克风及扬声器使用原版音频工具，后者会发声。拍摄、ToF 和音频须避免与其他服务争用。板端 `python3 status.py` 采集进程资源；开发机 `python3 compat/bringup/live_view.py` 只读取工作台及渲染结果。
4. **应用。** 只读 daemon 正常后才可执行 `~/r16-ro/apps.sh live console` 覆盖原网页的只读显示，或 `~/r16-ro/apps.sh live` 联调原作者全组应用。原端口 8088，网页禁止 POST。临时单元用原版程序，关闭主动语音、远程大脑和真实运动。检查真实服务名用 `systemctl --user list-units 'duck-ro-*'`。原版服务页仍可能按旧单元名统计，优先看 inspect_board.py 输出。出现任何停测条件执行 apps.sh stop 撤掉临时服务和覆盖层。
5. **标定预览。** 先看原始计数和映射图，不把当前台架姿态设为 Home。后续人工标定集中进行，逐轴小幅辨认 ID、正方向和参考位。总览可对调 ID 槽并另存映射草稿，不改硬件 ID。零位页点击「载入草稿」，把对应关节摆到作者零位后才记单轴或全身粗零位。反向、±0.5° 和滑杆只更新预览，Home 只能作参考。标定模型来自作者 joint_align/model，嘴不在参考网格内，仍需独立核对读数和闭合止挡。若位置跨圈或超范围，停下检查，禁止取模后直接放行。
6. **保存与恢复。** current 指向生效版本，draft 与 draft-replay 分离。每个版本包含 profile.json、原版 robotd.toml 和 policy-shadow 的 mapping.toml。后者在同一版本目录中使用，模型及 walk 配置仍取已校验副本。不要分别手改生成文件。运行 `python3 calibration_store.py show` 查看版本。由 history.jsonl 找回版本号，用 `restore-draft 版本号` 恢复草稿；停机后 `restore 版本号` 切换已生效过的版本。验证命令为 `verify 草稿版本号 record.json`，需要实测记录，不能应用回放草稿。版本切换后重新启动工作台和只读服务，使读取一致。
7. **停止。** 先停应用，再停止适配 robotd，检查日志中全 15 台的终态扭矩回读。成功时进程只完成确认，不执行卸力写入。若已上力或交接未知，保持固定，使用现场独立断电措施，禁止以退出程序代替卸力。检查 `/dev/shm/duck-policy.transaction`、`/run/duck-gateway/transaction` 和故障计数，保存 /tmp/duck-r16-ro 下的日志。

### 证据格式和复查

实测人工记录要求 date、operator、draft、joints。joints 用作者的 15 个关节名索引，每项含 id、id_checked、direction_checked、zero_checked、limits_checked、limit_rad 两个数，需人工验证并覆盖 Home。此操作仅更新软件版本。试验脚本只在开发机临时目录验证该流程。

```bash
# 从仓库根目录运行，当前记录预计非零退出
d=docs/measurements/bringup
python3 compat/bringup/qualify.py "$d"
python3 compat/bringup/audit.py "$d"
python3 compat/bringup/imu_check.py "$d/robotd.jsonl.gz"
python3 compat/bringup/plot.py "$d" "$d/timing.png"
```

新一轮使用独立证据目录。放入本轮 robotd.jsonl 或压缩版本、status.py 输出 monitor.log、inspect_board.py 输出 live-board.json 和 live_view.py 输出 live-workbench.json。若有故障保留 fault.log。正常结束时由末次回读和退出记录确认 evidence.json 中的 clean_exit、final_torque_off。使用 `--profile 对应版本的profile.json`；输入映射不一致则拒绝评估。用 compare.json、board.json、workbench.json、simulation.json、imu.json 分别保留同一构建的模型、板端回放、工作台回归、模拟、姿态复测证据。后续真实验证的 motion 各检查项须与当前标定版本绑定，记录 revision、operator、reference 和 verified。没有依据不填，资格报告不是授权机制。

六面流程要求在独立外部姿态基准和卸力支撑下采集，每个静止窗口至少 250 个连续反馈，分别保存 plus_x、minus_x、plus_y、minus_y、flipped（+Z）、unloaded（−Z）的同名 .jsonl 文件。只传目录给 imu_check.py 即计算三轴中点、比例与残差。使用芯片坐标系，须独立测量躯干与芯片安装关系，不能直接把静态结果当成动态补偿。

### 未来运动阶段

本版本没有可由配置解锁的写通路。只有后续独立获准、确认限流和机械安全条件，才可在单轴固定台架验证软件偏移、RAM 参数、读回、掉电和保护。先独立验证扭矩切断和去目标掩码，再验证恢复时采用当前位置、限制电流速度的回零和回 Home。实测通过后才讨论支撑下首次站立，最后才接入实际手柄与整机生命周期。可写后端必须在停机时停止目标、确认交接、逐台卸力并回读 40。通信失效时依靠独立断电。不要在本轮的板上尝试这些操作。
