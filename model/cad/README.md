# DuckBuddy 装配模型

[FreeCAD 整机](DuckBuddy.FCStd) · [前视预览](DuckBuddy.png) · [后视预览](DuckBuddy-rear.png)

整机采用 Rev-A 的站立姿态，约高 273.2 mm。FreeCAD 文件内嵌 73 个网格，按关节分组，可单独隐藏外壳查看内部。模型用于静态查看，未设置运动约束。

## 打印件

采用 2026-12-18 的 `最新打印件.3mf`，SHA-256 为 `911eb6552b2c9dbc99240d9a74963e0746cc89255f25716a938cced111d01f94`。5 盘的 38 个对象全部装入，保留原网格和左右镜像。选中零件后，`PrintSource` 记录盘号与对象编号，`Label2` 记录源名称。

小腿按新件的 43 mm 膝踝轴距定位。电池壳、盖子和两片 PDB 垫片按支架及安装孔定位，未补画电芯、风扇、PDB 电路板或线束。两片颈部侧板、轴承、扬声器和头部板卡沿用 Rev-A 参考模型。旧镜头与新饰圈冲突，镜头示意件的最大外径缩至 13.9 mm，打印件尺寸保持原值。

## 舵机

15 台舵机采用[飞特 HD-1910-C001 资料页](https://ftservo.github.io/ftservo-wiki/en/products/models/hd-1910-c001/main/)提供的 [STEP](https://ftservo.github.io/ftservo-wiki/en/products/models/hd-1910-c001/images/HD-1910-C001-20260902.stp) 外形。文件内部装配名含 `HL-2915-C002`，已对照[安装图](https://ftservo.github.io/ftservo-wiki/en/products/models/hd-1910-c001/images/drawing.webp)核对 34 × 20 × 23 mm 壳体、30 × 16 mm 安装孔距、约 Ø16 mm 舵盘及 Ø12 mm 孔分布圆。模型按颈部两台双盘、其余单盘布置，未核实实物批次、插座及内部结构。

## 校核范围

在 FreeCAD 26.3 中重新打开后，已逐件核对网格面数和全局位姿。脚掌与脚踝、头部下壳与舵机等处仍有局部交叠。头部上壳和两件大腿支架的源网格存在开放边，未做实体修补。加工或改孔前需对照实物复核。
