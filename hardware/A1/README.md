# PPG Node A1 · 集成式无线采集节点

**工程试装版，未投板。** 目标是使用者全程免焊接。工厂负责双面贴装、USB 外壳固定脚、首件电测和可选预烧录，电池厂负责保护板、热敏电阻和压接线束。收货后仅需插接核准的电池、用螺丝装壳和穿带。暂不发布生产 Gerber。无道路或人体试用许可。

![A1 机械结构](mechanical/overview.jpg)

| 入口 | 内容 |
|---|---|
| [电池、充电与功耗](power/README.md) | 500 mAh 定制目标，8 h 的电池端均值上限 50 mA，含 [实测积分脚本](power/budget.py) |
| [电路图 PDF](pcb/schematic.pdf) · [KiCad 10](pcb/) | 32 × 32 × 1.0 mm 四层板，模块天线另伸出 5.4 mm |
| [BOM](assembly/bom.tsv) · [坐标](assembly/placement.tsv) | 48 个装配位号，含连接器和按键，TP1–TP5 为裸测试点 |
| [打印及装配](mechanical/README.md) · [STL](mechanical/stl/) · [STEP](mechanical/step/) | 腕带面盖、模拟轮圈面盖、三种轮圈背盖和共用托板 |
| [DRC](validation/drc.txt) · [ERC](validation/erc.txt) · [网格](validation/stl.txt) · [装配检查](validation/fit.txt) | 软件检查范围见下方。台架验证待完成 |

## 系统边界

每个采集位置一块相同的 A1。腕部采集 Wrist，轮圈位置同时采集 Finger 与 Wheel，Other 可复用腕部结构。接收端沿用原 Master 硬件和 USB 供电。同板只共享时基，不等于两个传感器同时采样。轮圈按安装方位保留 IMU 到车体的旋转标定，手腕和轮圈用定期对时和漂移估计。

- U1 ESP32-C6-MINI-1-N4，GPIO21 SDA、22 SCL，GPIO20 接 U2 中断，GPIO19 接 U3 INT1。USB D−/D+ 分别用 GPIO12/13。EN 与 GPIO9 为复位和引导，GPIO8 上拉。3.3 V 总线，先低速检查，再评估 400 kHz 的上升时间。
- U2 [MAX30102](https://www.analog.com/media/en/technical-documentation/data-sheets/max30102.pdf)，I²C 7 位地址 0x57。3.3 V 供 LED，U4 MCP1700 独立输出 1.8 V 供核心。传感器直贴背面。红光和红外替代旧 Pulse Sensor 绿光及模拟 ADC，18 bit 模式仍会削顶，需单独记录光电流范围、LED 电流、脉宽、直流量和削顶标志。不要直接混入 A0 训练集。
- U3 [LSM6DSL](https://www.st.com/resource/en/datasheet/lsm6dsl.pdf)，I²C 7 位地址 0x6A，CS 接高，SDO/SA0 接低，未用的辅助接口 SDx 和 SCx 接地。KiCad 将 SA0 与 SDx 标为双向引脚，连接到地的电源标记产生两条 ERC 警告。按 ST 引脚表仅限当前模式，不启用 SPI 或辅助主接口。保留警告供复核。
- USB-C 5 V 接 BQ24074，SYS 经 SW1 控制的 TPS63031 输出 3.3 V。SW1 只控制使能。板上不存在独立电量计、手指压力传感器或 USB 转串口芯片。
- A0 工程、采集 GUI 和旧固件保持原状。A1 仍需实现传感器驱动、带时间戳的分批传输、接收解析和节电策略。不可将旧 12 bit 字段直接装入 18 bit 数据。保留逻辑角色并为两组数据单独编号。

## 交给装配厂前

1. 先审查 BOM 和图纸。坐标采用 PCB 顶视图，X 原点在板宽中点、向右为正，Y 原点在天线端板边、向 USB 端为正。KiCad 绝对坐标为 (150+X, 80+Y) mm。底面仍为顶视投影。旋转是 KiCad 源角度，须按工厂规则转换并预览，不能把 TSV 直接用于贴片机。核实 LED、被动件偏压降额、光学器件回流、贴片方向、通孔补焊工艺及可采购料号。J2 必须接预压好线且极性验过的成品包。
2. 四层顺序为信号/地/3V3/信号，外层覆地。先让板厂复核板厚、最小线距 0.13、过孔 0.51/0.25、阻焊桥、散热焊盘钢网和 USB 阻抗。复核射频天线周边、开关电流回路、回流路径、LED 脉冲余量和 USB 插拔受力。PPG.pretty 沿用 A0 的 C6 模块并派生 PCM12，移除越界丝印，核对原厂尺寸。库源为 KiCad 官方库，沿用 [KiCad 库许可与例外](https://www.kicad.org/libraries/license/)。
3. 先用断电量规试装。首件由工程人员限流上电，先不接真实电芯，测短路和插头极性，使用带吸收能力的电池模拟器及温度模拟夹具。TP1 3V3、TP2 地、TP3 SYS、TP4 1V8、TP5 BAT。验证 OFF 关断、冷热暂停、故障、充电限流、拔插切换、复充和终止。核对满电到低电时的射频突发、电压跌落和温升，确认后再用批准的电池包实测。
4. 拨到 RUN，使用 USB 数据线测试下载，必要时按住 BOOT 轻按 RESET 再释放 BOOT。检查两个传感器标识、FIFO、中断、光窗串扰、丢包、双节点同步、重复安装与续航。新旧设备做同期对照，先确定信号质量和身份匹配结果，再冻结节电参数。
5. 安装 KiCad 10 标准符号和封装库并初始化库表后，在 A1 目录运行 sh validation/recheck.sh。检查包含电气规则、网表一致性、已布线电路板、BOM/坐标、机械定位点、打印网格及积分脚本测试。仅模型包络通过干涉检查，未验证电气性能、充电安全、人体工学或行车安全。
