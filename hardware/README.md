> **A1 集成版** · [新一代免焊接节点](A1/README.md) 将 PPG、IMU、ESP32-C6 和 USB-C 充电管理集成在同一块板上。下方保留原 A0 外接传感器设计。

# PPG Node · Rev A0

面向原五节点 ESP-NOW 系统的四层采集载板、可拆腕带与模拟轮圈夹具。**当前是台架原型，尚未实物验证。禁止直接投板或用于道路驾驶。**

![A0 机械装配概览](mechanical/overview.jpg)

## 从这里开始

1. **先试装。** 按 [打印和装配指南](mechanical/README.md) 选用 [STL](mechanical/stl/)。先打印模拟板、探头和 IMU 量规，再试腕带与轮圈。腕部和 IMU 座共用上盖。用 [STEP 装配体](mechanical/step/) 在 Fusion 360 检查结构，或编辑 [尺寸表](mechanical/dimensions.json) 并运行 [CadQuery 生成器](mechanical/build.py)。
2. **再接线。** 查看 [电路图 PDF](schematics/PPG-Node-A0.pdf)、[顶面焊盘图](pcb/pads.svg)、[引脚分配](pcb/README.md) 和 [KiCad 10 工程](pcb/PPG-Node-A0.kicad_pro)。载板 22 × 19.6 × 1.0 mm，连天线 22 × 25 mm。原 PPG 与 IMU 以短线接入。A0 采用外部稳压 3.3 V，未集成电池、充电管理、裸光学前端或裸 IMU。新板固件尚未移植。
3. **最后验证。** 先只换固定方式，再只换载板。见 [复装记录与检查](validation/README.md)、[板级 BOM](bom/carrier.tsv)、[输入分压计算](simulation/divider.py)、[元件来源](components/README.md) 及 [投板前清单](manufacturing/README.md)。

## 兼容范围

旧 Master 保留，Wrist 与 Other 采用腕带结构。Finger 光学探头与 Wheel IMU 分开，调整握持点时保留 IMU 基准。三种轮圈座按局部截面直径 30、34、38 mm 建模，按测量选件，不保证全车型通用。更多细节见 [设计输入](requirements/README.md)。

原采集程序、现有固件和串口格式均未更改。Git 中只记录硬件与合成测试，禁止提交真实采集数据。导出新 PCB 版次前同步记录对应的机械版次、固件提交号和校准配置。
