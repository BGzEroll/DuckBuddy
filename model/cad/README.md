# DuckBuddy 装配模型

[FreeCAD 整机](DuckBuddy.FCStd) · [前视预览](previews/DuckBuddy.png) · [后视预览](previews/DuckBuddy-rear.png) · [内部装配](previews/DuckBuddy-open.png)

打开 `DuckBuddy.FCStd` 即可查看站立整机，约高 273.2 mm。全部物理件默认显示，无外部文件依赖。选中头部上壳和躯干左右外壳，按空格可查看内部。[装配前动力学模型](../README.md)从同一文件导出，[源文件哈希与核对方式](../README.md#源文件与导出对应关系)用于追溯每次导出。

## 查看数据

模型树从躯干开始，下面有左腿、右腿、颈部三条运动链。颈部经过头部俯仰、偏航和侧摆连接到下喙。每个刚体组都含本级物理件及下级刚体组。舵盘和机壳分开显示，可分别选中。

选中对象，在属性编辑器的「数据」面板中查看以下分组。CAD 使用 g、mm、g·mm² 和 rad。惯量均绕自身质心，轴向平行于对象的局部坐标轴。六项按对称矩阵的实际元素存放，包括非对角项的符号。

| 分组 | 属性 | 含义 |
|---|---|---|
| Measurements | `Mass_g`、`MassBasis` 等 | 实测或抽称折算输入。板卡整重在模组节点，舵机双盘整重及两种盘的套重在根节点 |
| Dynamics | `RigidBody`、`MassStatus`、`InertiaBasis` | 运动归属、质量来源、惯量算法 |
| Dynamics | `DynMass_g`、`DynCoM{X,Y,Z}_mm`、`DynI{xx,yy,zz,xy,xz,yz}_gmm2` | 本零件、本模组或本刚体的质量、质心和惯量。刚体含余量，不含子刚体。根节点为完整装配 |
| Kinematics | `JointServo`、`AxisX/Y/Z`、`Min_rad`、`Max_rad` | 驱动器、局部正轴和暂用角度范围。转轴穿过本级原点 |
| Allowances | `Screws`、`Jumpers`、`Misc_g` | 紧固件等效数量、线束等效根数、其他估算质量 |
| Assembly | `Extra*`、`Tree*` | 仅本级余量、含下级的装配汇总，两者均在本级坐标系中表达 |

例如查看左大腿运动刚体用 `LeftThigh` 的 `DynMass_g`，查看从左大腿到脚底的总质量用它的 `TreeMass_g`。不能再把下级质量加到 `TreeMass_g`。镜头随摄像头模组计重。

根节点的 `Measurements` 记录[散件实测](../../docs/measurements/mechanical/README.md)的五个尺寸和质量输入。尺寸记录供核对，改数值不会拉伸网格。修改几何或称重后，按[导出步骤](../README.md)刷新派生字段，直接修改 `Dyn*`、`Tree*` 或 `Extra*` 会在刷新时被覆盖。

## 辅助显示

在模型树的三个「辅助」分组上按空格，可查看 16 套刚体坐标系（红 X、绿 Y、蓝 Z）、15 根橙色关节正轴、16 个刚体质心及 1 个整机质心（粉色球）。标记默认关闭，不参加质量计算和 MJCF 导出。转动关节请用 MuJoCo，CAD 只保存参考姿态。

## 打印件

采用 2026-12-18 的 `最新打印件.3mf`，SHA-256 为 `911eb6552b2c9dbc99240d9a74963e0746cc89255f25716a938cced111d01f94`。装入 5 盘中的 37 件，保留原网格和左右镜像。摄像头自带镜头座，未使用的 56 号打印件已从工程移除。各打印件的 `PrintSource` 记录盘号和对象编号。

电池壳、盖子和两片 PDB 垫片按支架及安装孔定位。电池组按壳内空间绘为 65 × 34 × 17 mm 的近似外形。风扇暂放在头部右侧散热槽内，外形按约 20 × 20 × 6 mm 建模。喇叭按 35 × 25 × 7 mm 估算。三者的质量取实测值，位置与外形待实物装配后复核。

## 板卡

[头部传感器](previews/DuckBuddy-camera.png) · [主板与 HAT](previews/DuckBuddy-hat.png) · [PDB 与减震垫](previews/DuckBuddy-pdb.png)

板框参考 DuckBuddy 的硬件接口说明、物料清单和装配照片。孔位取自前脸安装柱及躯干减震垫。各板的基板和元件分开建模，尺寸单位为 mm。

| 板卡 | 板框 | 定位依据 |
|---|---|---|
| Orange Pi Zero 3W | 65 × 30 | 前脸四柱，孔距 58 × 23 |
| DuckBuddy HAT | 65 × 30 | 与主板同轴，孔距 58 × 23，板间净距暂取 10 |
| PDB / IMU | 55 × 28 | 两个大孔间距 35，两个小孔间距 51，前后两排相距 22.5 |
| IMX219 摄像头 | 约 24 × 25 | 孔距 13.6 × 21，按实物正反面照片估算，光轴相对板中心偏 3 |
| ToF 测距板 | 约 24 × 11 | 双孔间距 19.8，感光窗口对准前脸开口 |

摄像头使用自带的两螺钉镜头座，排线座与镜头同面。镜头外径暂取 13.9 mm 示意值，未计保护盖。

主板、HAT 和 PDB 的板厚暂取 1.6 mm，两块传感器板暂取 1.2 mm。板厚、元件位置及高度均为估值。模型用于检查外廓和估算质量分布，器件示意位置不能用作 IMU 安装标定或制板数据。

## 舵机

15 台舵机采用[飞特 HD-1910-C001 资料页](https://ftservo.github.io/ftservo-wiki/en/products/models/hd-1910-c001/main/)提供的 [STEP](https://ftservo.github.io/ftservo-wiki/en/products/models/hd-1910-c001/images/HD-1910-C001-20260902.stp) 外形。文件内部装配名含 `HL-2915-C002`，已对照[安装图](https://ftservo.github.io/ftservo-wiki/en/products/models/hd-1910-c001/images/drawing.webp)核对 34 × 20 × 23 mm 壳体、30 × 16 mm 安装孔距、约 Ø16 mm 舵盘及 Ø12 mm 孔分布圆。模型按颈部两台双盘、其余单盘布置，未核实实物批次、插座及内部结构。

### 舵机位置与建议 ID

[查看舵机位置图（头部俯视、颈部与双腿正视）](previews/DuckBuddy-servo-ids.png)

[空载台架](../../docs/measurements/pdb/README.md)已验证 100 至 86 这 15 个 ID 的通信，装机位置待逐个核对。图中左右以机器人自身为准。建议沿用 [MuJoCo 执行器](../mjcf/robot.xml)的顺序，按下表从左到右对应。编号递减是为了沿用台架工具的列表，已装机可直接保留各舵机原 ID。

| 部位与建议 PDB 接口 | `ctrl` 下标 | 关节名 | 建议总线 ID |
|---|---|---|---|
| 左腿 J4 | 0–4 | `left_yaw`、`left_roll`、`left_pitch`、`left_knee`、`left_ankle` | 100、99、98、97、96 |
| 右腿 J6 | 5–9 | `right_yaw`、`right_roll`、`right_pitch`、`right_knee`、`right_ankle` | 95、94、93、92、91 |
| 颈、头、嘴 J7 | 10–14 | `neck`、`nod`、`pan`、`tilt`、`beak` | 90、89、88、87、86 |

三个接口[共用一条总线](../../docs/PDB.md)，15 个 ID 必须互不重复。接线顺序不决定关节顺序。建议由香橙派按表中关节顺序排列实际 ID，再传给 [`Hardware::init(ids, count)`](../../code/orangepi/io/pdb.cpp)。反馈和写掩码按列表下标对应。例如左膝实际为 93，就让 `ids[3] = 93`，左膝仍对应 `ctrl[3]`。其余位置也按实机填写，不能在右髋俯仰处重复使用 93。

核对时支撑整机，确认舵机扭矩已关闭，只读位置反馈。每次轻动一个关节，往返确认同步变化的 ID，遇到阻力就停。不要用台架的 `hold` 或 `move` 识别装机关节。

后续每个关节分别记录实际 ID、正方向、零位和可用范围。以 CAD 站姿和闭嘴为零，方向按模型正轴核对。使用已换算为弧度的 `position` 时，跨圈读数先展开到与零位连续的区间，再计算 `q = sign × (position − zero)`，其中 `sign` 为 +1 或 −1。模型中的暂用行程仍需实机复核。

## 校核范围

在 FreeCAD 26.3 中重新打开后，已核对网格面数、全局位姿及五组板卡的实体有效性和外廓。静态检查覆盖板卡、安装柱和邻近零件，未包含排线弯折和动态间隙。脚掌与脚踝、头部下壳与舵机等处仍有局部交叠。头部上壳和两件大腿支架的源网格存在开放边，未做实体修补。加工或改孔前需对照实物复核。
