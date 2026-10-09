"""「数据查看」页：选一次采集、勾要看的信号，画成上下排列、共用时间轴的子图。

所有子图严格时间对齐：共用同一根时间轴（sharex），不管是拖进度条、滚轮缩放、
按住拖动，还是用工具栏放大其中一个，其余的都到完全相同的时间范围。

像剪辑软件的时间轴：一次只看一个时间窗口（默认 1 分钟），下面的进度条拖着走，
窗口可以拉长看趋势、缩短看每一拍。最下面一条「总览」是整段采集的缩略波形，橙色
框是现在看的那一段，点一下跳过去、按住拖。鼠标：滚轮放大缩小（以鼠标处为中心），
Shift + 滚轮或触控板左右滑平移，按住波形左右拖。

IMU 的 x / y / z 可以单独勾，也可以每个轴分开画一个子图——三条线叠在一起时
什么也看不清。

一趟 100 分钟约 13 万行。窗口很长时每条线按屏幕宽度抽稀：每一小段只留最大、最小
值，峰一个都不丢；窗口短了就是原始的每一个点。图上的字用英文，方便直接放进汇报；
标注名是中文，单独用能显示中文的字体。
"""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
import json
from pathlib import Path
import sys
from typing import Callable

import numpy as np
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle
from matplotlib.ticker import MaxNLocator
from matplotlib.transforms import blended_transform_factory

from .labels import ENVIRONMENT, MANEUVER
from .steering import SteeringCalibration
from .timing import interval_from_timestamps

CJK_FONTS = ["Hiragino Sans GB", "STHeiti", "Arial Unicode MS", "sans-serif"]
MAX_POINTS = 4000            # 每条线最多画这么多点（按屏幕宽度来说已经够细）
DEFAULT_WINDOW_S = 60.0      # 打开时先看 1 分钟
MIN_WINDOW_S = 2.0
AXIS_COLORS = {"x": "#1f77b4", "y": "#ff7f0e", "z": "#2ca02c"}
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


SIGNALS = (
    Signal("finger", "指端 PPG", "Finger PPG", ("finger",)),
    Signal("wrist", "手腕 PPG", "Wrist PPG", ("wrist",)),
    Signal("other", "对照 PPG", "Other PPG", ("other",)),
    Signal("wrist_acc", "手腕加速度", "Wrist acc", ("wrist_ax", "wrist_ay", "wrist_az"), ("x", "y", "z")),
    Signal("wrist_gyro", "手腕角速度", "Wrist gyro", ("wrist_gx", "wrist_gy", "wrist_gz"), ("x", "y", "z")),
    Signal("wheel_acc", "方向盘加速度", "Wheel acc", ("wheel_ax", "wheel_ay", "wheel_az"), ("x", "y", "z")),
    Signal("wheel_gyro", "方向盘角速度", "Wheel gyro", ("wheel_gx", "wheel_gy", "wheel_gz"), ("x", "y", "z")),
    Signal("steering", "方向盘转角", "Steering (deg)", ()),
)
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

    def has(self, signal: Signal) -> bool:
        if signal.key == "steering":
            return self.steering is not None
        return all(column in self.columns for column in signal.columns)

    def series(self, column: str) -> np.ndarray:
        return self.steering if column == "steering" else self.columns[column]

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
    """勾选 → 子图。selection[key] 是勾上的轴（x/y/z）；单个信号勾上时是 {""}。"""
    panels: list[Panel] = []
    for signal in SIGNALS:
        chosen = selection.get(signal.key) or set()
        if not chosen or not data.has(signal):
            continue
        if signal.key == "steering":
            panels.append(Panel(signal.title, (("steering", None, SINGLE_COLOR),), zero_line=True))
        elif not signal.names:
            panels.append(Panel(signal.title, ((signal.columns[0], None, SINGLE_COLOR),)))
        else:
            picked = [(column, name, AXIS_COLORS[name])
                      for column, name in zip(signal.columns, signal.names) if name in chosen]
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
    _attach_steering(data, stamps)
    return data


def _attach_steering(data: SessionData, stamps: np.ndarray) -> None:
    """方向盘转角：点过「校准标注」的 CSV 里就有；没有的话用这次采集记下的校准现算。"""
    if "steering_deg" in data.columns:
        data.steering = data.columns.pop("steering_deg")
        data.steering_note = "来自「校准标注」写进 CSV 的 steering_deg"
        return
    acc_columns = ("wheel_ax", "wheel_ay", "wheel_az")
    if not all(column in data.columns for column in acc_columns):
        data.steering_note = "这次采集没有方向盘 IMU"
        return
    try:
        meta = json.loads((data.csv_path.parent / "session.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        meta = {}
    calibration = SteeringCalibration.from_dict(meta.get("steering_calibration"))
    if calibration is None:
        data.steering_note = "这次采集时方向盘还没校准"
        return
    acc = np.column_stack([data.columns[column] for column in acc_columns])
    data.steering = calibration.angles(acc, interval_from_timestamps(stamps[:2000]))
    data.steering_note = "用这次采集时记下的方向盘校准算的"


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


def _wheel_amount(step: float) -> float:
    """一次滚轮事件滚了多少格。macOS 上 Tk 报的是很小的数（不是 120 的倍数）。"""
    raw = abs(step) * (120 if sys.platform == "darwin" else 1)
    return float(np.clip(raw, 1.0, 3.0))


class SubplotView:
    """画好的一张多子图：时间窗口、总览条、鼠标拖动缩放，以及按可见范围抽稀。"""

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
        self._drag: tuple | None = None
        self._cids: list[int] = []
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
        for axis in self.axes[:-1]:
            axis.tick_params(labelbottom=False)
        panel_axes = self.axes[1:] if timeline else self.axes
        if timeline:
            self._draw_timeline(self.axes[0])
        for axis, panel in zip(panel_axes, panels):
            self._draw_panel(axis, panel)
            if show_labels:
                for start, end, _label in data.labels.get(MANEUVER, []):
                    axis.axvspan(start, end, color=MANEUVER_COLOR, alpha=0.10, lw=0, zorder=0)
        self.axes[-1].set_xlabel("Time (s)", fontsize=9)
        self.overview = figure.add_subplot(outer[1])
        self._draw_overview(panels)
        title = data.csv_path.stem + (f"   ·   start {data.started}" if data.started else "")
        figure.suptitle(title, fontsize=10)
        figure.subplots_adjust(left=0.07, right=0.985, top=0.95, bottom=0.06)

        # 共用横轴时，只有被操作的那个子图会发 xlim_changed，所以每个都要接。
        for axis in self.axes:
            axis.callbacks.connect("xlim_changed", self._on_xlim)
        canvas = figure.canvas
        self._cids = [
            canvas.mpl_connect("scroll_event", self._on_scroll),
            canvas.mpl_connect("button_press_event", self._on_press),
            canvas.mpl_connect("motion_notify_event", self._on_motion),
            canvas.mpl_connect("button_release_event", self._on_release),
        ]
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
        axis.grid(alpha=0.25)
        self._fit_y(axis, series, None)
        if panel.zero_line:
            axis.axhline(0, color="#8A97A8", lw=0.6)
        if len(panel.series) > 1:
            axis.legend(loc="upper right", ncol=3, fontsize=7, framealpha=0.7,
                        handlelength=1.2, borderpad=0.2, columnspacing=0.8)

    def _draw_timeline(self, axis) -> None:
        """最上面一条：环境、操作两行，每段一个色块，块上写标签名（块太窄就不写）。"""
        for row, group, color in ((1, ENVIRONMENT, ENVIRONMENT_COLOR), (0, MANEUVER, MANEUVER_COLOR)):
            for start, end, label in self.data.labels.get(group, []):
                axis.barh(row, end - start, left=start, height=0.7, color=color, alpha=0.75, lw=0)
                text = axis.text((start + end) / 2, row, label, ha="center", va="center", fontsize=8,
                                 color="white", fontfamily=CJK_FONTS, clip_on=True)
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
        self.figure.canvas.draw_idle()

    def zoom(self, factor: float, center: float | None = None) -> None:
        low, length = self.window
        center = low + length / 2 if center is None else center
        new_length = float(np.clip(length * factor, min(MIN_WINDOW_S, self.duration), self.duration))
        self.set_window(center - (center - low) * new_length / length, new_length)

    def pan(self, fraction: float) -> None:
        low, length = self.window
        self.set_window(low + fraction * length, length)

    def _on_xlim(self, axis) -> None:
        low, high = axis.get_xlim()
        if self._shown == (low, high):
            return
        self._shown = (low, high)
        seconds = self.data.seconds
        first = max(0, int(np.searchsorted(seconds, low)) - 1)
        last = min(seconds.size, int(np.searchsorted(seconds, high)) + 1)
        for line, values in self.lines:
            line.set_data(*decimate(seconds[first:last], values[first:last]))
        if self.autoscale_y and not self._toolbar_busy():
            for panel_axis, series in self.panel_series:
                self._fit_y(panel_axis, series, slice(first, last))
        for text, start, end in self.timeline_texts:
            text.set_visible(end - start >= 0.03 * (high - low))
        if self._window_patch is not None:
            # 窗口相对整段很短时（1 分钟 / 半小时）框会细得看不见，至少画这么宽。
            width = max(high - low, 0.008 * self.duration)
            self._window_patch.set_x((low + high) / 2 - width / 2)
            self._window_patch.set_width(width)
        if self.on_change is not None:
            self.on_change(low, high)

    # ---- 鼠标 ----

    def _toolbar_busy(self) -> bool:
        """工具栏的放大镜、拖动开着时，鼠标交给工具栏。"""
        toolbar = getattr(self.figure.canvas, "toolbar", None)
        return toolbar is not None and getattr(toolbar, "mode", "") not in ("", None)

    def _on_scroll(self, event) -> None:
        if self._toolbar_busy() or event.inaxes not in (*self.axes, self.overview):
            return
        direction = 1.0 if event.step > 0 else -1.0
        amount = _wheel_amount(event.step)
        if "shift" in (event.key or ""):
            self.pan(-direction * 0.08 * amount)          # 触控板左右滑、Shift + 滚轮：平移
        else:
            self.zoom(0.85 ** (direction * amount), event.xdata)

    def _on_press(self, event) -> None:
        if self._toolbar_busy() or event.button != 1 or event.xdata is None:
            return
        if event.inaxes is self.overview:
            self._drag = ("overview",)
            _low, length = self.window
            self.set_window(event.xdata - length / 2, length)
        elif event.inaxes in self.axes:
            low, length = self.window
            self._drag = ("pan", event.x, low, length, event.inaxes.bbox.width)

    def _on_motion(self, event) -> None:
        if self._drag is None:
            return
        if self._drag[0] == "overview":
            if event.inaxes is self.overview and event.xdata is not None:
                _low, length = self.window
                self.set_window(event.xdata - length / 2, length)
        else:
            _, x0, low, length, width = self._drag
            self.set_window(low - (event.x - x0) / max(width, 1.0) * length, length)

    def _on_release(self, _event) -> None:
        self._drag = None

    def close(self) -> None:
        """换一张图之前把鼠标事件解绑，不然旧图还在响应。"""
        for cid in self._cids:
            self.figure.canvas.mpl_disconnect(cid)
        self._cids = []
