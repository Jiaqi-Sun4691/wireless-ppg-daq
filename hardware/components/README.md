# 型号、来源及复核

- [乐鑫 ESP32-C6-MINI-1 数据手册](https://documentation.espressif.com/esp32-c6-mini-1_mini-1u_datasheet_en.pdf) · 核对模组版本、布局、EN、启动和串口。这里用板载天线款，不能直接换成 MINI-1U。
- [乐鑫布局指南](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32c6/pcb-layout-design.html) · 既要检查天线悬挑，还要检查盖内 IMU、螺丝、线材与人体的影响。
- [Pulse Sensor Amped 开放硬件](https://pulsesensor.com/pages/open-hardware) · 原版直径约 16，整体厚约 3。以本批传感器实测为准。保留完整模块，未复制其模拟电路。
- [原系统接线](../../ESP32状态固件/接线说明.md) · 0x23 无法唯一确定 IMU 料号，原模块不能凭地址直接替换为另一款裸芯片。
- [KiCad 库许可](https://www.kicad.org/libraries/license/) · KiCad 10 标准库符号、封装由 KiCad 库贡献者提供，适用 CC BY-SA 4.0 及其设计例外。本地 PPG.pretty 中的 ESP32-C6-MINI-1-A0 基于 RF_Module:ESP32-C6-MINI-1，移除悬空段的顶丝印、缩短侧丝印、修正板载天线描述。焊盘与天线禁布区不变。该派生封装沿用原库许可。
