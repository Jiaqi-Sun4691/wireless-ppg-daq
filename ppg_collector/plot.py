"""三路 PPG 实时波形图的唯一定义。

界面（app.py）和录屏重建（rebuild.py）都从这里取图，所以两边永远长得一样。
如果这份图分成两处各写一遍，改了界面而忘了重建，就会得到"看着像但对不上"
的视频——那种偏差最难发现。

布局沿用原采集脚本 dual-imu-_timeadded_副本.py：400 点窗口、三路 PPG、
Y 轴固定 0–4095、3 秒滑窗相关性。用 MAX30102 的那几路读数是 18 位，画之前先
去直流挪到图中间（sensors.display_values），Y 轴照样固定——重建录屏靠固定的
坐标轴做 blitting。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Iterable

import numpy as np
from matplotlib.figure import Figure
from matplotlib.transforms import offset_copy

from .sensors import MAX30102

PLOT_WINDOW = 400            # 曲线上保留多少个采样点
SIM_WINDOW_MS = 3000         # 相关性用多长的滑窗
Y_LIMITS = (0, 4095)         # Pulse Sensor 是 12 位 ADC；MAX30102 去直流后画在中间

# 重建录屏时附带生成的帧号↔时间戳对照表。名字定义在这里，因为扫描历史采集
# 的那边也要认得它——它同样是 .csv，不排除掉就会被当成又一次采集列出来。
MAPPING_SUFFIX = "_帧时间对照.csv"

# 重建出来的录屏单独占一个文件名，不覆盖采集时实时录的那份。两者内容不同
# （实时的掉帧、播放偏快；重建的时间轴准），都留着让人自己挑。
REBUILT_SUFFIX = "_重建.mp4"

CHANNELS: tuple[tuple[str, str, str], ...] = (
    ("finger", "Finger PPG", "tab:blue"),
    ("wrist", "Wrist PPG", "tab:orange"),
    ("other", "Other PPG", "tab:green"),
)


@dataclass(slots=True)
class PlotParts:
    """出图需要动的那些对象。"""

    figure: Figure
    axis: Any
    lines: dict[str, Any]
    time_text: Any
    status_text: Any
    corr_texts: dict[str, Any]

    @property
    def dynamic_artists(self) -> list[Any]:
        """每帧会变的那些，其余（坐标轴、刻度、标题）一帧都不变。

        顺序就是绘制顺序：线先画，图例后画——否则波形会盖住右上角的图例。
        重建录屏靠这个做 blitting，只重画这几样，比整图重绘快约 8 倍。
        """
        artists = list(self.lines.values())
        legend = self.axis.get_legend()
        if legend is not None:
            artists.append(legend)
        artists.append(self.time_text)
        artists.append(self.status_text)
        artists.extend(self.corr_texts.values())
        return artists


def build_ppg_figure(figsize: tuple[float, float] = (10, 6), dpi: int = 100) -> PlotParts:
    figure = Figure(figsize=figsize, dpi=dpi, facecolor="#FFFFFF")
    axis = figure.add_subplot(1, 1, 1)
    x_data = list(range(PLOT_WINDOW))
    initial = [0] * PLOT_WINDOW

    lines: dict[str, Any] = {}
    for key, label, color in CHANNELS:
        lines[key], = axis.plot(x_data, initial, label=label, color=color)

    axis.set_title(" ")
    axis.set_xlabel("Sample Index")
    axis.set_ylabel("Amplitude")
    axis.legend(loc="upper right")
    axis.set_ylim(*Y_LIMITS)

    # 文字竖直方向按"离图框上沿多少磅"摆，不按图高的百分比摆。按百分比的话
    # 图一变矮行距就跟着缩——界面加了标注栏、波形图变矮之后，三行相关系数就
    # 挤成一团，System time 也压到了图框线上。字号本身是磅，间距也用磅，排版
    # 才不随图的高低变形。
    # 这几个磅数是在重建录屏的尺寸（1560×550、dpi 120，图框高 264 磅）下由
    # 原来的百分比换算来的，所以那个尺寸下画面和原来逐像素一致。
    def text(x, offset_points, label, **style):
        transform = offset_copy(axis.transAxes, fig=figure, y=offset_points, units="points")
        return axis.text(x, 1.0, label, transform=transform, va="top", color="black", **style)

    time_text = text(0.02, 10.56, "System time: --", fontsize=11, fontweight="bold")
    status_text = text(0.70, 10.56, "Status: PAUSED", fontsize=11, fontweight="bold")
    text(0.02, -7.92, "Real-time similarity", fontsize=11, fontweight="bold")
    corr_texts = {
        "fw": text(0.02, -26.4, "Finger ↔ Wrist: N/A", fontsize=10),
        "fo": text(0.02, -39.6, "Finger ↔ Other: N/A", fontsize=10),
        "wo": text(0.02, -52.8, "Wrist ↔ Other: N/A", fontsize=10),
    }

    figure.subplots_adjust(left=0.09, right=0.98, bottom=0.10, top=0.90)
    return PlotParts(figure, axis, lines, time_text, status_text, corr_texts)


def amplitude_label(sensors: Iterable[str]) -> str:
    return "Amplitude (MAX30102: IR, DC removed)" if MAX30102 in set(sensors) else "Amplitude"


def correlation(first: np.ndarray, second: np.ndarray) -> float:
    if first.size < 10 or second.size < 10:
        return float("nan")
    # 常数序列的相关性没有定义，numpy 会给 nan 外加一条警告。
    if np.allclose(first, first[0]) or np.allclose(second, second[0]):
        return float("nan")
    return float(np.corrcoef(first, second)[0, 1])


def format_correlation(value: float) -> str:
    return "N/A" if np.isnan(value) else f"{value:.2f}"
