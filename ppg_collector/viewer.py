"""「数据查看」页：选一次采集、勾要看的信号，画成上下排列、共用时间轴的子图。

和 MATLAB 的 subplot 一样：每个信号一个子图，横轴都是"从采集开始的秒数"，放大
或拖动其中一个，其他的跟着走（sharex）。图上的字用英文，方便直接放进汇报和
论文；标注名是中文，单独用能显示中文的字体。

一趟 100 分钟约 13 万行，几个子图每个都画全部点，拖动会卡。所以按当前看到的
时间范围抽稀：每一小段只留最大值和最小值，峰一个都不丢；放大以后看到的点少
了，就自动换回原始分辨率。
"""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
import json
from pathlib import Path

import numpy as np
from matplotlib.figure import Figure

from .labels import ENVIRONMENT, MANEUVER
from .steering import SteeringCalibration
from .timing import interval_from_timestamps

CJK_FONTS = ["Hiragino Sans GB", "STHeiti", "Arial Unicode MS", "sans-serif"]
MAX_POINTS = 4000            # 每条线最多画这么多点（按屏幕宽度来说已经够细）
AXIS_COLORS = ("#1f77b4", "#ff7f0e", "#2ca02c")
MANEUVER_COLOR = "#534AB7"
ENVIRONMENT_COLOR = "#0F6E56"


@dataclass(frozen=True)
class Signal:
    key: str
    label: str                       # 勾选框上的中文名
    title: str                       # 子图的 y 轴名（英文）
    columns: tuple[str, ...]
    names: tuple[str, ...] = ()      # 多条线时的图例（x / y / z）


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

    @property
    def has_labels(self) -> bool:
        return any(self.labels.values())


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


class SubplotView:
    """画好的一张多子图，并负责放大缩小时按可见范围重新抽稀。"""

    def __init__(self, figure: Figure, data: SessionData, keys: list[str], show_labels: bool) -> None:
        self.figure = figure
        self.data = data
        self.lines: list[tuple[object, np.ndarray]] = []      # (线, 完整的 y)
        self._shown: tuple[float, float] | None = None
        figure.clear()
        signals = [SIGNAL_BY_KEY[key] for key in keys if data.has(SIGNAL_BY_KEY[key])]
        timeline = show_labels and data.has_labels
        rows = len(signals) + (1 if timeline else 0)
        if rows == 0:
            self.axes = []
            figure.text(0.5, 0.5, "Nothing selected", ha="center", va="center", color="#8A97A8")
            return
        ratios = ([0.45] if timeline else []) + [1.0] * len(signals)
        axes = figure.subplots(rows, 1, sharex=True, gridspec_kw={"height_ratios": ratios})
        self.axes = list(np.atleast_1d(axes))
        signal_axes = self.axes[1:] if timeline else self.axes
        if timeline:
            self._draw_timeline(self.axes[0])
        for axis, signal in zip(signal_axes, signals):
            self._draw_signal(axis, signal)
            if show_labels:
                for start, end, _label in data.labels.get(MANEUVER, []):
                    axis.axvspan(start, end, color=MANEUVER_COLOR, alpha=0.10, lw=0, zorder=0)
        self.axes[-1].set_xlabel("Time (s)")
        self.axes[-1].set_xlim(0, float(data.seconds[-1]) if data.seconds.size else 1)
        title = data.csv_path.stem + (f"   ·   start {data.started}" if data.started else "")
        figure.suptitle(title, fontsize=10)
        figure.subplots_adjust(left=0.08, right=0.98, top=0.95, bottom=0.10, hspace=0.12)
        # 共用横轴时，只有被操作的那个子图会发 xlim_changed，所以每个都要接。
        for axis in self.axes:
            axis.callbacks.connect("xlim_changed", self._on_xlim)
        self._on_xlim(self.axes[0])

    def _draw_signal(self, axis, signal: Signal) -> None:
        if signal.key == "steering":
            series = [(self.data.steering, None)]
        else:
            series = [(self.data.columns[column], name or None)
                      for column, name in zip(signal.columns, signal.names or (None,) * len(signal.columns))]
        for k, (values, name) in enumerate(series):
            line, = axis.plot([], [], lw=0.8, color=AXIS_COLORS[k % 3] if len(series) > 1 else "#1f3a5f",
                              label=name)
            self.lines.append((line, values))
        axis.set_ylabel(signal.title, fontsize=9)
        axis.grid(alpha=0.25)
        finite = np.concatenate([v[np.isfinite(v)] for v, _ in series]) if series else np.array([])
        if finite.size:
            low, high = np.percentile(finite, [0.1, 99.9])
            pad = (high - low) * 0.08 or 1
            axis.set_ylim(low - pad, high + pad)
        if signal.key == "steering":
            axis.axhline(0, color="#8A97A8", lw=0.6)
        if len(series) > 1:
            axis.legend(loc="upper right", fontsize=8, ncol=3, framealpha=0.7)

    def _draw_timeline(self, axis) -> None:
        """最上面一条：环境、操作两行，每段一个色块，块上写标签名。"""
        for row, group, color in ((1, ENVIRONMENT, ENVIRONMENT_COLOR), (0, MANEUVER, MANEUVER_COLOR)):
            for start, end, label in self.data.labels.get(group, []):
                axis.barh(row, end - start, left=start, height=0.7, color=color, alpha=0.75, lw=0)
                axis.text((start + end) / 2, row, label, ha="center", va="center", fontsize=8,
                          color="white", fontfamily=CJK_FONTS, clip_on=True)
        axis.set_yticks([0, 1])
        axis.set_yticklabels(["操作", "环境"], fontfamily=CJK_FONTS, fontsize=9)
        axis.set_ylim(-0.6, 1.6)
        axis.tick_params(axis="x", length=0)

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
