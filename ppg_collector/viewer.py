"""「数据查看」页的数据部分：读一次采集、按勾选组织子图，以及「存成图片」。

界面上交互的那张图在 tk_viewer.py（直接用 Tk 画，拖起来跟手）；这里的
SubplotView 用 matplotlib 按当前窗口画一张，存成 PNG / PDF / SVG 放进汇报和论文。
两边都是同一根时间轴、同样的子图，严格时间对齐。

IMU 的 x / y / z 可以单独勾，也可以每个轴分开画一个子图——三条线叠在一起时
什么也看不清。另外可以勾「mag」，画三轴的合成量 √(x² + y² + z²)：加速度的合成
不管手腕、方向盘怎么转都一样，看整体动得多厉害比看单轴直观。

「前后加速度」「上下加速度」是把方向盘 IMU 换到车的坐标里（vehicle.py）：前后看踩油门、
刹车，上下看路面颠簸。要这次采集时方向盘校准过；打开时现算，不写回 CSV。

一趟 100 分钟约 13 万行。窗口很长时每条线按画面宽度抽稀：每一小段只留最大、最小
值，峰一个都不丢；窗口短了就是原始的每一个点。图上的字用英文；标注名是中文，单独
用能显示中文的字体。
"""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Callable

import numpy as np
from matplotlib.collections import PolyCollection
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle
from matplotlib.ticker import MaxNLocator
from matplotlib.transforms import blended_transform_factory

from .labels import ENVIRONMENT, MANEUVER
from .steering import SteeringCalibration
from .timing import interval_from_timestamps
from .vehicle import vehicle_acceleration

CJK_FONTS = ["Hiragino Sans GB", "STHeiti", "Arial Unicode MS", "sans-serif"]
MAX_POINTS = 4000            # 每条线最多画这么多点（按画面宽度来说已经够细）
DEFAULT_WINDOW_S = 60.0      # 打开时先看 1 分钟
MIN_WINDOW_S = 2.0
AXIS_COLORS = {"x": "#1f77b4", "y": "#ff7f0e", "z": "#2ca02c", "mag": "#B03A2E"}
MAGNITUDE = "mag"                # 三轴合成量 √(x² + y² + z²)
SINGLE_COLOR = "#1f3a5f"
MANEUVER_COLOR = "#534AB7"
ENVIRONMENT_COLOR = "#0F6E56"
WINDOW_COLOR = "#E8590C"


@dataclass(frozen=True)
class Signal:
    key: str
    label: str                       # 勾选框上的中文名
    title: str                       # 子图里写的英文名
    columns: tuple[str, ...]
    names: tuple[str, ...] = ()      # 多轴信号每一轴的名字（x / y / z）
    zero_line: bool = False          # 子图里画一条 0 线


SIGNALS = (
    Signal("finger", "指端 PPG", "Finger PPG", ("finger",)),
    Signal("wrist", "手腕 PPG", "Wrist PPG", ("wrist",)),
    Signal("other", "对照 PPG", "Other PPG", ("other",)),
    Signal("wrist_acc", "手腕加速度", "Wrist acc", ("wrist_ax", "wrist_ay", "wrist_az"), ("x", "y", "z")),
    Signal("wrist_gyro", "手腕角速度", "Wrist gyro", ("wrist_gx", "wrist_gy", "wrist_gz"), ("x", "y", "z")),
    Signal("wheel_acc", "方向盘加速度", "Wheel acc", ("wheel_ax", "wheel_ay", "wheel_az"), ("x", "y", "z")),
    Signal("wheel_gyro", "方向盘角速度", "Wheel gyro", ("wheel_gx", "wheel_gy", "wheel_gz"), ("x", "y", "z")),
    Signal("steering", "方向盘转角", "Steering (deg)", (), zero_line=True),
    Signal("vehicle_forward", "前后加速度", "Longitudinal acc (g)", ("vehicle_forward",), zero_line=True),
    Signal("vehicle_vertical", "上下加速度", "Vertical acc (g)", ("vehicle_vertical",), zero_line=True),
)
VEHICLE_KEYS = ("vehicle_forward", "vehicle_vertical")
SIGNAL_BY_KEY = {signal.key: signal for signal in SIGNALS}


@dataclass
class SessionData:
    csv_path: Path
    seconds: np.ndarray                                  # 每一行离开始多少秒
    columns: dict[str, np.ndarray]
    labels: dict[str, list[tuple[float, float, str]]] = field(default_factory=dict)
    steering: np.ndarray | None = None
    started: str = ""
    steering_note: str = ""                              # 方向盘转角从哪来的，或者为什么没有
    vehicle_note: str = ""                               # 前后、上下加速度同上

    def has(self, signal: Signal) -> bool:
        if signal.key == "steering":
            return self.steering is not None
        return all(column in self.columns for column in signal.columns)

    def series(self, column: str) -> np.ndarray:
        if column == "steering":
            return self.steering
        if column.endswith(":" + MAGNITUDE) and column not in self.columns:
            # 三轴合成量：第一次用到时算，之后存着。
            signal = SIGNAL_BY_KEY[column.split(":")[0]]
            stacked = np.column_stack([self.columns[c] for c in signal.columns])
            self.columns[column] = np.sqrt((stacked ** 2).sum(axis=1))
        return self.columns[column]

    @property
    def has_labels(self) -> bool:
        return any(self.labels.values())

    @property
    def duration(self) -> float:
        return max(float(self.seconds[-1]), 1.0) if self.seconds.size else 1.0


@dataclass(frozen=True)
class Panel:
    """一个子图：标题，以及画在里面的几条线 (列名, 图例名, 颜色)。"""

    title: str
    series: tuple[tuple[str, str | None, str], ...]
    zero_line: bool = False


def build_panels(data: SessionData, selection: dict[str, set[str]], split_axes: bool) -> list[Panel]:
    """勾选 → 子图。selection[key] 是勾上的轴（x / y / z / mag）；单个信号勾上时是 {""}。"""
    panels: list[Panel] = []
    for signal in SIGNALS:
        chosen = selection.get(signal.key) or set()
        if not chosen or not data.has(signal):
            continue
        if signal.key == "steering":
            panels.append(Panel(signal.title, (("steering", None, SINGLE_COLOR),), zero_line=True))
        elif not signal.names:
            panels.append(Panel(signal.title, ((signal.columns[0], None, SINGLE_COLOR),),
                                zero_line=signal.zero_line))
        else:
            picked = [(column, name, AXIS_COLORS[name])
                      for column, name in zip(signal.columns, signal.names) if name in chosen]
            if MAGNITUDE in chosen:
                picked.append((f"{signal.key}:{MAGNITUDE}", MAGNITUDE, AXIS_COLORS[MAGNITUDE]))
            if split_axes:
                panels += [Panel(f"{signal.title} {name}", ((column, None, color),))
                           for column, name, color in picked]
            elif picked:
                panels.append(Panel(signal.title, tuple(picked)))
    return panels


def _spans(seconds: np.ndarray, values: list[str], step: float) -> list[tuple[float, float, str]]:
    """一列标注 → 每段连续相同标签的 (起点秒, 终点秒, 标签)。"""
    spans, start = [], None
    for i, value in enumerate(values + [""]):
        if start is not None and value != values[start]:
            spans.append((float(seconds[start]), float(seconds[i - 1]) + step, values[start]))
            start = None
        if start is None and value:
            start = i
    return spans


def load_session_data(csv_path: Path) -> SessionData:
    with csv_path.open(encoding="utf-8-sig", newline="") as handle:
        reader = csv.reader(handle)
        header = next(reader)
        rows = [row for row in reader if len(row) == len(header)]
    if "timestamp(ms)" not in header or not rows:
        raise ValueError(f"{csv_path.name} 里没有数据（或者没有 timestamp(ms) 列）。")
    index = {name: i for i, name in enumerate(header) if name}
    stamps = np.array([float(row[index["timestamp(ms)"]]) for row in rows])
    seconds = (stamps - stamps[0]) / 1000
    step = interval_from_timestamps(stamps[:2000]) / 1000
    columns: dict[str, np.ndarray] = {}
    wanted = {column for signal in SIGNALS for column in signal.columns} | {"steering_deg"}
    for name in wanted & index.keys():
        try:
            columns[name] = np.array([float(row[index[name]]) for row in rows])
        except ValueError:
            continue
    labels = {
        group: _spans(seconds, [row[index[group]] for row in rows], step)
        for group in (ENVIRONMENT, MANEUVER) if group in index
    }
    started = rows[0][index["system_time"]] if "system_time" in index else ""
    data = SessionData(csv_path, seconds, columns, labels, started=started)
    calibration = _session_calibration(csv_path)
    _attach_steering(data, stamps, calibration)
    _attach_vehicle(data, calibration)
    return data


def _session_calibration(csv_path: Path) -> SteeringCalibration | None:
    """这次采集时记下的方向盘校准（session.json 里），没有就是 None。"""
    try:
        meta = json.loads((csv_path.parent / "session.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        meta = {}
    return SteeringCalibration.from_dict(meta.get("steering_calibration")) if isinstance(meta, dict) else None


def _attach_steering(data: SessionData, stamps: np.ndarray, calibration: SteeringCalibration | None) -> None:
    """方向盘转角：点过「校准标注」的 CSV 里就有；没有的话用这次采集记下的校准现算。"""
    if "steering_deg" in data.columns:
        data.steering = data.columns.pop("steering_deg")
        data.steering_note = "来自「校准标注」写进 CSV 的 steering_deg"
        return
    acc_columns = ("wheel_ax", "wheel_ay", "wheel_az")
    if not all(column in data.columns for column in acc_columns):
        data.steering_note = "这次采集没有方向盘 IMU"
        return
    if calibration is None:
        data.steering_note = "这次采集时方向盘还没校准"
        return
    acc = np.column_stack([data.columns[column] for column in acc_columns])
    data.steering = calibration.angles(acc, interval_from_timestamps(stamps[:2000]))
    data.steering_note = "用这次采集时记下的方向盘校准算的"


def _attach_vehicle(data: SessionData, calibration: SteeringCalibration | None) -> None:
    """前后、上下加速度：方向盘 IMU 按校准的转向柱方向换到车的坐标，逐点算。"""
    acc_columns = ("wheel_ax", "wheel_ay", "wheel_az")
    if not all(column in data.columns for column in acc_columns):
        data.vehicle_note = "这次采集没有方向盘 IMU"
        return
    if calibration is None:
        data.vehicle_note = "这次采集时方向盘还没校准，不知道转向柱朝哪"
        return
    acc = np.column_stack([data.columns[column] for column in acc_columns])
    result = vehicle_acceleration(acc, calibration.axis)
    if result is None:
        data.vehicle_note = "方向盘 IMU 没有读数"
        return
    data.columns["vehicle_forward"] = result.forward
    data.columns["vehicle_vertical"] = result.vertical
    data.vehicle_note = f"方向盘 IMU 按校准换到车的坐标，逐点算、没平滑（转向柱倾角 {result.tilt_deg:.1f}°）"


def decimate(x: np.ndarray, y: np.ndarray, limit: int = MAX_POINTS) -> tuple[np.ndarray, np.ndarray]:
    """点太多就按段只留最小、最大值（顺序不乱），峰不会被抽掉。"""
    n = x.size
    if n <= limit:
        return x, y
    bucket = int(np.ceil(n / (limit // 2)))
    usable = (n // bucket) * bucket
    xs, ys = x[:usable].reshape(-1, bucket), y[:usable].reshape(-1, bucket)
    rows = np.arange(xs.shape[0])
    low, high = ys.argmin(axis=1), ys.argmax(axis=1)
    first, second = np.minimum(low, high), np.maximum(low, high)
    out_x = np.column_stack([xs[rows, first], xs[rows, second]]).ravel()
    out_y = np.column_stack([ys[rows, first], ys[rows, second]]).ravel()
    return np.concatenate([out_x, x[usable:]]), np.concatenate([out_y, y[usable:]])


class SubplotView:
    """用 matplotlib 画一张多子图（存图用）：共用时间轴、总览条，按可见范围抽稀。"""

    def __init__(
        self,
        figure: Figure,
        data: SessionData,
        panels: list[Panel],
        show_labels: bool,
        window: tuple[float, float] | None = None,
        on_change: Callable[[float, float], None] | None = None,
        autoscale_y: bool = True,
    ) -> None:
        self.figure = figure
        self.data = data
        self.duration = data.duration
        self.on_change = on_change
        self.autoscale_y = autoscale_y
        self.lines: list[tuple[object, np.ndarray]] = []           # (线, 完整的 y)
        self.panel_series: list[tuple[object, list[np.ndarray]]] = []
        self.timeline_texts: list[tuple[object, float, float]] = []
        self.axes: list = []
        self.overview = None
        self._window_patch = None
        self._shown: tuple[float, float] | None = None
        figure.clear()
        timeline = show_labels and data.has_labels
        rows = len(panels) + (1 if timeline else 0)
        if rows == 0:
            figure.text(0.5, 0.5, "Nothing selected", ha="center", va="center", color="#8A97A8")
            return

        ratios = ([0.6] if timeline else []) + [1.0] * len(panels)
        outer = figure.add_gridspec(2, 1, height_ratios=[sum(ratios), 0.5], hspace=0.32)
        inner = outer[0].subgridspec(rows, 1, height_ratios=ratios, hspace=0.07)
        for i in range(rows):
            # 全部共用第一个子图的时间轴：任何一个动了，其余的到完全相同的范围。
            self.axes.append(figure.add_subplot(inner[i], sharex=self.axes[0] if self.axes else None))
        # 拖动时每帧都要把所有刻度线、网格线重画一遍：中间的子图不画横轴刻度，
        # 网格只留竖线，刻度少一点。
        for axis in self.axes[:-1]:
            axis.tick_params(axis="x", labelbottom=False, bottom=False)
        self.axes[-1].xaxis.set_major_locator(MaxNLocator(nbins=7))
        panel_axes = self.axes[1:] if timeline else self.axes
        if timeline:
            self._draw_timeline(self.axes[0])
        maneuvers = data.labels.get(MANEUVER, []) if show_labels else []
        for axis, panel in zip(panel_axes, panels):
            self._draw_panel(axis, panel)
            if maneuvers:
                # 所有操作段合成一个图形：几十段各画一个的话，拖一下要多画几百个图形。
                shading = PolyCollection(
                    [[(start, 0), (start, 1), (end, 1), (end, 0)] for start, end, _ in maneuvers],
                    transform=axis.get_xaxis_transform(), facecolors=MANEUVER_COLOR,
                    alpha=0.10, linewidths=0, zorder=0,
                )
                axis.add_collection(shading, autolim=False)
        # 不用 set_xlabel：共用横轴时它每画一次都要量一遍所有子图的刻度字，拖起来很卡。
        self.axes[-1].annotate("Time (s)", xy=(0.5, 0), xycoords="axes fraction", xytext=(0, -20),
                               textcoords="offset points", ha="center", va="top", fontsize=9)
        self.overview = figure.add_subplot(outer[1])
        self._draw_overview(panels)
        title = data.csv_path.stem + (f"   ·   start {data.started}" if data.started else "")
        figure.suptitle(title, fontsize=10)
        figure.subplots_adjust(left=0.07, right=0.985, top=0.95, bottom=0.06)

        # 共用横轴时，只有被改的那个子图会发 xlim_changed，所以每个都要接。
        for axis in self.axes:
            axis.callbacks.connect("xlim_changed", self._on_xlim)
        start, length = window or (0.0, min(DEFAULT_WINDOW_S, self.duration))
        self.set_window(start, length)

    # ---- 画 ----

    def _draw_panel(self, axis, panel: Panel) -> None:
        series = []
        for column, name, color in panel.series:
            values = self.data.series(column)
            line, = axis.plot([], [], lw=0.8, color=color, label=name)
            self.lines.append((line, values))
            series.append(values)
        self.panel_series.append((axis, series))
        axis.text(0.004, 0.95, panel.title, transform=axis.transAxes, va="top", ha="left",
                  fontsize=8, fontweight="bold", color=SINGLE_COLOR, zorder=5,
                  bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.8))
        axis.yaxis.set_major_locator(MaxNLocator(nbins=3))
        axis.tick_params(labelsize=8)
        axis.grid(axis="x", alpha=0.25)
        self._fit_y(axis, series, None)
        if panel.zero_line:
            axis.axhline(0, color="#8A97A8", lw=0.6)
        if len(panel.series) > 1:
            axis.legend(loc="upper right", ncol=3, fontsize=7, framealpha=0.7,
                        handlelength=1.2, borderpad=0.2, columnspacing=0.8)

    def _draw_timeline(self, axis) -> None:
        """最上面一条：环境、操作两行，每段一个色块，块上写标签名（块太窄就不写）。"""
        for row, group, color in ((1, ENVIRONMENT, ENVIRONMENT_COLOR), (0, MANEUVER, MANEUVER_COLOR)):
            spans = self.data.labels.get(group, [])
            axis.broken_barh([(start, end - start) for start, end, _ in spans], (row - 0.35, 0.7),
                             facecolors=color, alpha=0.75, linewidths=0)
            for start, end, label in spans:
                text = axis.text((start + end) / 2, row, label, ha="center", va="center", fontsize=8,
                                 color="white", fontfamily=CJK_FONTS, clip_on=True, visible=False)
                self.timeline_texts.append((text, start, end))
        axis.set_yticks([0, 1])
        axis.set_yticklabels(["操作", "环境"], fontfamily=CJK_FONTS, fontsize=8)
        axis.set_ylim(-0.6, 1.6)
        axis.tick_params(axis="x", length=0)

    def _draw_overview(self, panels: list[Panel]) -> None:
        axis = self.overview
        seconds = self.data.seconds
        if panels:
            values = self.data.series(panels[0].series[0][0])
            axis.plot(*decimate(seconds, values, 1500), lw=0.5, color="#8A97A8")
            self._fit_y(axis, [values], None)
        axis.set_xlim(0, self.duration)
        axis.set_yticks([])
        axis.tick_params(labelsize=7)
        axis.text(0.004, 0.92, "Overview — click or drag", transform=axis.transAxes, va="top",
                  fontsize=7, color="#5B6B7F", zorder=6,
                  bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.85))
        blend = blended_transform_factory(axis.transData, axis.transAxes)
        self._window_patch = Rectangle((0, 0), 1, 1, transform=blend, fc=WINDOW_COLOR, alpha=0.35,
                                       ec=WINDOW_COLOR, lw=1.8, zorder=5)
        axis.add_patch(self._window_patch)

    def _fit_y(self, axis, series: list[np.ndarray], visible: slice | None) -> None:
        parts = [v[visible] if visible is not None else v for v in series]
        finite = np.concatenate([p[np.isfinite(p)] for p in parts]) if parts else np.array([])
        if finite.size < 2:
            return
        bounds = [0.5, 99.5] if visible is not None else [0.1, 99.9]
        low, high = np.percentile(finite, bounds)
        pad = (high - low) * 0.08 or max(abs(high) * 0.01, 1.0)
        axis.set_ylim(low - pad, high + pad)

    # ---- 时间窗口 ----

    @property
    def window(self) -> tuple[float, float]:
        low, high = self.axes[0].get_xlim()
        return low, high - low

    def set_window(self, start: float, length: float) -> None:
        if not self.axes:
            return
        length = float(np.clip(length, min(MIN_WINDOW_S, self.duration), self.duration))
        start = float(np.clip(start, 0.0, self.duration - length))
        self.axes[0].set_xlim(start, start + length)

    def _on_xlim(self, axis) -> None:
        low, high = axis.get_xlim()
        if self._shown == (low, high):
            return
        self._shown = (low, high)
        seconds = self.data.seconds
        first, last = self._visible_rows(low, high)
        for line, values in self.lines:
            line.set_data(*decimate(seconds[first:last], values[first:last]))
        if self.autoscale_y:
            for panel_axis, series in self.panel_series:
                self._fit_y(panel_axis, series, slice(first, last))
        for text, start, end in self.timeline_texts:
            # 只写看得见、而且宽得放下字的那几段：画不出来的字也要排版，拖起来费时间。
            text.set_visible(end > low and start < high and end - start >= 0.03 * (high - low))
        if self._window_patch is not None:
            # 窗口相对整段很短时（1 分钟 / 半小时）框会细得看不见，至少画这么宽。
            width = max(high - low, 0.008 * self.duration)
            self._window_patch.set_x((low + high) / 2 - width / 2)
            self._window_patch.set_width(width)
        if self.on_change is not None:
            self.on_change(low, high)

    def _visible_rows(self, low: float, high: float) -> tuple[int, int]:
        seconds = self.data.seconds
        first = max(0, int(np.searchsorted(seconds, low)) - 1)
        last = min(seconds.size, int(np.searchsorted(seconds, high)) + 1)
        return first, last
