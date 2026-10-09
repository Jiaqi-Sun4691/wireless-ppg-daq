"""数据查看页的画布：直接用 Tk Canvas 画，不用 matplotlib。

为什么：拖进度条要跟手。在这台 Mac（Retina）上实测每拖一下：
  matplotlib 整张重画                ≈ 210 ms（5 帧/秒）
  matplotlib 只重画会动的部分再贴图  ≈ 60 ms（16 帧/秒）——慢在把整张图贴进 Tk 窗口
  Tk 自己画线                        ≈ 12 ms（80 帧/秒），而且是屏幕原生分辨率
所以交互用 Tk 画；存图时再用 matplotlib（viewer.SubplotView）按当前窗口画一张。

所有子图共用同一个时间窗口 (low, length)，左右边界在屏幕上是同一列像素，竖着的
时间刻度线一直贯穿所有子图——严格时间对齐。

播放：窗口按真实时间往前走（1× 就是 1 秒走 1 秒），速度用 SpeedKnob 旋钮调。
"""

from __future__ import annotations

import math
import sys
import time
import tkinter as tk
from typing import Callable

import numpy as np

from .labels import ENVIRONMENT, MANEUVER
from .viewer import (
    DEFAULT_WINDOW_S,
    ENVIRONMENT_COLOR,
    MANEUVER_COLOR,
    MIN_WINDOW_S,
    SINGLE_COLOR,
    WINDOW_COLOR,
    Panel,
    SessionData,
    decimate,
)

FONT = ("Helvetica Neue", 10)
SMALL = ("Helvetica Neue", 9)
TITLE = ("Helvetica Neue", 10, "bold")
FRAME = "#9AA5B4"
GRID = "#E3E8EF"
TEXT = "#3B4A5C"
MUTED = "#7B8794"
SHADE = "#ECE9F7"            # 操作时间段的浅紫（Tk 画布不支持半透明，用实色铺在最底下）
DOT_MIN_SPACING_PX = 4       # 相邻采样点隔这么多像素以上，每个采样点画一个小圆点
DOT_RADIUS = 1.8


def nice_ticks(low: float, high: float, count: int = 5) -> list[float]:
    """[low, high] 里大约 count 个"整齐"的刻度（1、2、5 × 10 的幂）。"""
    span = high - low
    if not math.isfinite(span) or span <= 0:
        return [low]
    raw = span / max(count, 1)
    magnitude = 10 ** math.floor(math.log10(raw))
    step = next(m * magnitude for m in (1, 2, 5, 10) if m * magnitude >= raw)
    first = math.ceil(low / step - 1e-9) * step
    ticks = []
    value = first
    while value <= high + step * 1e-9:
        ticks.append(round(value, 10))
        value += step
    return ticks


def format_time(seconds: float, step: float) -> str:
    """时间刻度：分:秒；刻度小于 1 秒时带一位小数。"""
    negative = seconds < 0
    seconds = abs(seconds)
    hours, rest = divmod(seconds, 3600)
    minutes, secs = divmod(rest, 60)
    text = f"{int(minutes)}:{secs:04.1f}" if step < 1 else f"{int(minutes)}:{int(round(secs)) % 60:02d}"
    if step >= 1 and round(secs) == 60:      # 59.6 秒四舍五入成下一分钟
        text = f"{int(minutes) + 1}:00"
    if hours >= 1:
        text = f"{int(hours)}:{text.zfill(5)}"
    return ("-" if negative else "") + text


def format_value(value: float, step: float) -> str:
    if step >= 1:
        return f"{value:.0f}"
    digits = max(0, -int(math.floor(math.log10(step))))
    return f"{value:.{digits}f}"


class TimelineCanvas:
    LEFT, RIGHT, TOP = 62, 12, 8
    PANEL_GAP = 5
    TIMELINE_H = 36
    AXIS_H = 22
    OVERVIEW_H = 44
    OVERVIEW_GAP = 6

    PLAY_FRAME_MS = 1                # 屏幕刷新完就走下一帧：能多快就多快，按真实时间推进
    PLAY_RESCALE_S = 1.0             # 播放中纵轴每隔这么久按当前窗口重新定一次

    def __init__(
        self,
        master: tk.Misc,
        on_change: Callable[[float, float], None] | None = None,
        on_play: Callable[[bool], None] | None = None,
    ) -> None:
        # 两块画布：主图（标注条、子图、时间刻度）和下面的总览条。总览单独一块，
        # 每一帧橙色框动的时候 Tk 只重画这一小块，不用把整段缩略波形和主图一起重画。
        self.frame = tk.Frame(master, bg="white")
        self.canvas = tk.Canvas(self.frame, bg="white", highlightthickness=0)
        self.ocanvas = tk.Canvas(self.frame, bg="white", highlightthickness=0, height=self.OVERVIEW_H)
        self.canvas.pack(fill="both", expand=True)
        self.ocanvas.pack(fill="x", pady=(self.OVERVIEW_GAP, 0))
        self.on_change = on_change
        self.on_play = on_play
        self.speed = 1.0
        self._play_job: str | None = None
        self._last_tick = 0.0
        self._last_rescale = 0.0
        self.data: SessionData | None = None
        self.panels: list[Panel] = []
        self.show_labels = True
        self.autoscale = True
        self.show_samples = True
        self.low, self.length = 0.0, DEFAULT_WINDOW_S
        self.ylims: list[tuple[float, float]] = []
        self.rows: list[tuple[float, float, float, float]] = []   # 每个子图的 (x0, y0, x1, y1)
        self.timeline_rect: tuple[float, float, float, float] | None = None
        self.overview_rect = (0.0, 0.0, 1.0, 1.0)
        self.x0, self.x1 = float(self.LEFT), 200.0
        self.axis_y = 0.0
        self._dragging = False
        self._drag: tuple | None = None
        self._wheel_job: str | None = None
        self._layout_job: str | None = None
        self._built = False
        canvas = self.canvas
        for sequence in ("<MouseWheel>", "<Shift-MouseWheel>"):
            canvas.bind(sequence, self._on_wheel)
        canvas.bind("<ButtonPress-1>", self._on_press)
        canvas.bind("<B1-Motion>", self._on_drag)
        canvas.bind("<ButtonRelease-1>", self._on_release)
        canvas.bind("<Motion>", self._on_hover)
        canvas.bind("<Leave>", lambda _event: self._hide_cursor())
        canvas.bind("<Configure>", self._on_configure)
        overview = self.ocanvas
        for sequence in ("<MouseWheel>", "<Shift-MouseWheel>"):
            overview.bind(sequence, self._on_wheel)
        overview.bind("<ButtonPress-1>", self._on_overview_press)
        overview.bind("<B1-Motion>", self._on_overview_drag)
        overview.bind("<ButtonRelease-1>", self._on_release)

    @property
    def widget(self) -> tk.Frame:
        return self.frame

    @property
    def duration(self) -> float:
        return self.data.duration if self.data is not None else 1.0

    @property
    def window(self) -> tuple[float, float]:
        return self.low, self.length

    # ---- 内容 ----

    def set_content(
        self,
        data: SessionData | None,
        panels: list[Panel],
        show_labels: bool,
        autoscale: bool,
        window: tuple[float, float] | None = None,
        show_samples: bool = True,
    ) -> None:
        self.pause()
        self.data, self.panels = data, panels
        self.show_labels, self.autoscale = show_labels, autoscale
        self.show_samples = show_samples
        if window is not None:
            self.low, self.length = window
        else:
            self.low, self.length = 0.0, min(DEFAULT_WINDOW_S, self.duration)
        self._clamp()
        self._build()

    def _clamp(self) -> None:
        duration = self.duration
        self.length = float(np.clip(self.length, min(MIN_WINDOW_S, duration), duration))
        self.low = float(np.clip(self.low, 0.0, duration - self.length))

    # ---- 窗口 ----

    def set_window(self, start: float, length: float) -> None:
        self.low, self.length = float(start), float(length)
        self._clamp()
        if self._built:
            # 拖动中纵轴不动，松手再按新窗口定，免得一边拖一边跳。
            self._render(rescale=self.autoscale and not self._dragging)

    def zoom(self, factor: float, center: float | None = None) -> None:
        center = self.low + self.length / 2 if center is None else center
        new_length = float(np.clip(self.length * factor, min(MIN_WINDOW_S, self.duration), self.duration))
        self.set_window(center - (center - self.low) * new_length / self.length, new_length)

    def pan(self, fraction: float) -> None:
        self.set_window(self.low + fraction * self.length, self.length)

    def begin_drag(self) -> None:
        """你一上手（拖进度条、拖图、滚轮）就先暂停播放，交给你控制。"""
        self.pause()
        self._dragging = True

    def end_drag(self) -> None:
        self._dragging = False
        if self._built:
            self._render(rescale=self.autoscale)

    # ---- 播放 ----

    @property
    def playing(self) -> bool:
        return self._play_job is not None

    def play(self, speed: float | None = None) -> None:
        if speed is not None:
            self.speed = speed
        if self.playing or not self._built:
            return
        if self.low + self.length >= self.duration - 1e-6:
            self.set_window(0.0, self.length)            # 已经到头：从头放
        self._last_tick = self._last_rescale = time.monotonic()
        self._schedule_tick()
        if self.on_play is not None:
            self.on_play(True)

    def _schedule_tick(self) -> None:
        # 先让 Tk 把这一帧真正画到屏幕上（空闲时才画），再排下一帧。直接 after(16)
        # 的话，一帧画得比 16 ms 久时下一帧总是已经到点，Tk 永远轮不到刷新屏幕。
        self._play_job = self.canvas.after_idle(self._queue_tick)

    def _queue_tick(self) -> None:
        if self._play_job is not None:
            self._play_job = self.canvas.after(self.PLAY_FRAME_MS, self._play_tick)

    def pause(self) -> None:
        if self._play_job is None:
            return
        job, self._play_job = self._play_job, None
        try:
            self.canvas.after_cancel(job)
            if self._built:
                self._render(rescale=self.autoscale)
        except tk.TclError:                       # 窗口已经关了
            return
        if self.on_play is not None:
            self.on_play(False)

    def _play_tick(self) -> None:
        try:
            self._advance()
        except tk.TclError:                       # 窗口已经关了
            self._play_job = None

    def _advance(self) -> None:
        now = time.monotonic()
        step = self.speed * (now - self._last_tick)       # 按真实流逝的时间走，不受帧率影响
        self._last_tick = now
        end = self.duration - self.length
        self.low = min(self.low + step, end)
        rescale = self.autoscale and now - self._last_rescale >= self.PLAY_RESCALE_S
        if rescale:
            self._last_rescale = now
        self._render(rescale=rescale)
        if self.low >= end - 1e-9:
            self._play_job = None
            if self.on_play is not None:
                self.on_play(False)                       # 放到头自动停
            return
        self._schedule_tick()

    # ---- 布局和静态部分 ----

    def _layout(self) -> None:
        width = max(self.canvas.winfo_width(), 300)
        height = max(self.canvas.winfo_height(), 240)
        self.x0, self.x1 = float(self.LEFT), float(width - self.RIGHT)
        top = float(self.TOP)
        self.timeline_rect = None
        if self.show_labels and self.data is not None and self.data.has_labels:
            self.timeline_rect = (self.x0, top, self.x1, top + self.TIMELINE_H)
            top += self.TIMELINE_H + self.PANEL_GAP
        self.axis_y = float(height - self.AXIS_H)
        self.rows = []
        count = len(self.panels)
        if count:
            each = (self.axis_y - top - self.PANEL_GAP * (count - 1)) / count
            for i in range(count):
                y0 = top + i * (each + self.PANEL_GAP)
                self.rows.append((self.x0, y0, self.x1, y0 + each))
        self.overview_rect = (self.x0, 2.0, self.x1, float(self.OVERVIEW_H - 2))
        self.top = top if not self.timeline_rect else self.timeline_rect[1]

    def _build(self) -> None:
        canvas = self.canvas
        canvas.delete("all")
        self.ocanvas.delete("all")
        self._built = False
        if self.data is None:
            canvas.create_text(canvas.winfo_width() / 2, canvas.winfo_height() / 2,
                               text="在上面选一次采集", fill=MUTED, font=FONT)
            return
        self._layout()
        data = self.data
        # 从下往上叠：阴影 → 时间刻度竖线 → 波形 → 框 → 子图名。用 tag 管层次。
        self.shade_pools: list[list[int]] = [[] for _ in self.panels]
        self.line_items: list[list[int]] = []
        self.dot_pools: list[list[list[int]]] = [[[] for _ in panel.series] for panel in self.panels]
        self.ytick_pools: list[list[int]] = [[] for _ in self.panels]
        for rect, panel in zip(self.rows, self.panels):
            canvas.create_rectangle(*rect, outline=FRAME, tags=("frame",))
            self.line_items.append([
                canvas.create_line(0, 0, 0, 0, fill=color, width=1, tags=("line",))
                for _column, _name, color in panel.series
            ])
            title = canvas.create_text(rect[0] + 6, rect[1] + 4, anchor="nw", text=self._title(panel),
                                       font=TITLE, fill=SINGLE_COLOR, tags=("title",))
            x0, y0, x1, y1 = canvas.bbox(title)
            canvas.create_rectangle(x0 - 2, y0 - 1, x1 + 2, y1 + 1, fill="white", outline="",
                                    tags=("titlebg",))
        if self.timeline_rect is not None:
            x0, y0, x1, y1 = self.timeline_rect
            canvas.create_rectangle(x0, y0, x1, y1, outline=FRAME, tags=("frame",))
            middle = (y0 + y1) / 2
            canvas.create_text(x0 - 6, (y0 + middle) / 2, text="环境", anchor="e", font=SMALL, fill=TEXT)
            canvas.create_text(x0 - 6, (middle + y1) / 2, text="操作", anchor="e", font=SMALL, fill=TEXT)
        self.bar_pools: dict[str, list[int]] = {ENVIRONMENT: [], MANEUVER: []}
        self.bar_text_pools: dict[str, list[int]] = {ENVIRONMENT: [], MANEUVER: []}
        self.grid_pool: list[int] = []
        self.tick_text_pool: list[int] = []
        canvas.create_line(self.x0, self.axis_y, self.x1, self.axis_y, fill=FRAME)
        # 总览：整段的缩略波形（只在这里画一次），橙色框是现在看的那一段。
        overview = self.ocanvas
        ox0, oy0, ox1, oy1 = self.overview_rect
        overview.create_rectangle(ox0, oy0, ox1, oy1, outline=FRAME, fill="#FAFBFC")
        if self.panels:
            values = data.series(self.panels[0].series[0][0])
            xs, ys = decimate(data.seconds, values, int((ox1 - ox0) / 2))
            finite = values[np.isfinite(values)]
            if finite.size > 1 and xs.size > 1:
                low, high = np.percentile(finite, [0.5, 99.5])
                span = (high - low) or 1.0
                px = ox0 + xs / self.duration * (ox1 - ox0)
                py = oy1 - 3 - (np.clip(ys, low, high) - low) / span * (oy1 - oy0 - 6)
                overview.create_line(*np.column_stack([px, py]).ravel().tolist(), fill="#A7B1BE")
        hint = overview.create_text(ox0 + 4, oy0 + 2, anchor="nw", text="总览：点一下跳过去，按住拖",
                                    font=SMALL, fill=MUTED)
        hx0, hy0, hx1, hy1 = overview.bbox(hint)
        overview.tag_lower(overview.create_rectangle(hx0 - 2, hy0, hx1 + 2, hy1, fill="white", outline=""), hint)
        self.window_item = overview.create_rectangle(0, 0, 0, 0, outline=WINDOW_COLOR, width=2)
        self.cursor_item = canvas.create_line(0, 0, 0, 0, fill="#8A97A8", dash=(3, 3), state="hidden")
        # 光标那一刻的时间：写在时间刻度那一行，白底盖住下面的刻度字。
        self.cursor_bg = canvas.create_rectangle(0, 0, 0, 0, fill="white", outline="", state="hidden")
        self.cursor_text = canvas.create_text(0, 0, text="", font=("Helvetica Neue", 9, "bold"),
                                              fill=WINDOW_COLOR, anchor="n", state="hidden")
        self._built = True
        self._render(rescale=True)

    @staticmethod
    def _title(panel: Panel) -> str:
        if len(panel.series) > 1:
            return f"{panel.title}  （" + " ".join(name or "" for _c, name, _col in panel.series) + "）"
        return panel.title

    def _pool(self, pool: list[int], count: int, factory: Callable[[], int]) -> list[int]:
        while len(pool) < count:
            pool.append(factory())
        for item in pool[count:]:
            self.canvas.itemconfigure(item, state="hidden")
        return pool

    def _restack(self) -> None:
        for tag in ("shade", "grid", "line", "frame", "titlebg", "title"):
            self.canvas.tag_raise(tag)
        for item in (self.cursor_item, self.cursor_bg, self.cursor_text):
            self.canvas.tag_raise(item)

    # ---- 每一帧 ----

    def _x(self, t: np.ndarray | float):
        return self.x0 + (np.asarray(t) - self.low) / self.length * (self.x1 - self.x0)

    def _render(self, rescale: bool) -> None:
        canvas, data = self.canvas, self.data
        low, high = self.low, self.low + self.length
        seconds = data.seconds
        first = max(0, int(np.searchsorted(seconds, low)) - 1)
        last = min(seconds.size, int(np.searchsorted(seconds, high)) + 1)
        if rescale or len(self.ylims) != len(self.panels):
            self._fit_y(first, last)
        created = False

        # 时间刻度：竖线贯穿所有子图，下面写时间。
        ticks = nice_ticks(low, high, max(2, int((self.x1 - self.x0) / 110)))
        step = ticks[1] - ticks[0] if len(ticks) > 1 else self.length
        grid = self._pool(self.grid_pool, len(ticks),
                          lambda: canvas.create_line(0, 0, 0, 0, fill=GRID, tags=("grid",)))
        texts = self._pool(self.tick_text_pool, len(ticks),
                           lambda: canvas.create_text(0, 0, anchor="n", font=SMALL, fill=TEXT))
        created |= len(self.grid_pool) > 0
        grid_top = self.rows[0][1] if self.rows else self.top     # 只画在子图里，不切开标注条
        for tick, line, text in zip(ticks, grid, texts):
            x = float(self._x(tick))
            canvas.coords(line, x, grid_top, x, self.axis_y)
            canvas.coords(text, x, self.axis_y + 3)
            canvas.itemconfigure(line, state="normal")
            canvas.itemconfigure(text, text=format_time(tick, step), state="normal")

        # 子图：波形和操作阴影。
        width = int(self.x1 - self.x0)
        maneuvers = [
            (start, end) for start, end, _ in data.labels.get(MANEUVER, [])
            if self.show_labels and end > low and start < high
        ]
        for i, (rect, panel) in enumerate(zip(self.rows, self.panels)):
            x0, y0, x1, y1 = rect
            ylo, yhi = self.ylims[i]
            span = (yhi - ylo) or 1.0
            for j, (item, (column, _name, color)) in enumerate(zip(self.line_items[i], panel.series)):
                values = data.series(column)
                # 每一列像素一对最大、最小值：采样点比像素少时一个不落，比像素多时
                # 同一列里的点屏幕上本来就分不开，留下最大最小值，峰一个都不丢。
                xs, ys = decimate(seconds[first:last], values[first:last], 2 * width)
                if xs.size < 2:
                    canvas.coords(item, 0, 0, 0, 0)
                    continue
                px = np.clip(self._x(xs), x0, x1)
                py = np.clip(y1 - (ys - ylo) / span * (y1 - y0), y0 + 1, y1 - 1)
                canvas.coords(item, *np.column_stack([px, py]).ravel().tolist())
                # 放大到相邻采样点隔开 4 像素以上：每个采样点画一个小圆点，看得清点在哪。
                spaced = self.show_samples and xs.size > 1 and (x1 - x0) / xs.size >= DOT_MIN_SPACING_PX
                inside = [(x, y) for x, y in zip(px, py) if x0 < x < x1] if spaced else []
                dots = self._pool(self.dot_pools[i][j], len(inside),
                                  lambda c=color: canvas.create_oval(0, 0, 0, 0, fill=c, outline="",
                                                                     tags=("line",)))
                for (x, y), dot in zip(inside, dots):
                    canvas.coords(dot, x - DOT_RADIUS, y - DOT_RADIUS, x + DOT_RADIUS, y + DOT_RADIUS)
                    canvas.itemconfigure(dot, state="normal")
            shades = self._pool(self.shade_pools[i], len(maneuvers),
                                lambda: canvas.create_rectangle(0, 0, 0, 0, fill=SHADE, outline="",
                                                                tags=("shade",)))
            for (start, end), item in zip(maneuvers, shades):
                canvas.coords(item, max(x0 + 1, float(self._x(start))), y0 + 1,
                              min(x1 - 1, float(self._x(end))), y1 - 1)
                canvas.itemconfigure(item, state="normal")
            created = True

        # 标注条：环境一行、操作一行，块够宽才写字。
        if self.timeline_rect is not None:
            tx0, ty0, tx1, ty1 = self.timeline_rect
            middle = (ty0 + ty1) / 2
            for group, color, (row0, row1) in (
                (ENVIRONMENT, ENVIRONMENT_COLOR, (ty0 + 3, middle - 1)),
                (MANEUVER, MANEUVER_COLOR, (middle + 1, ty1 - 3)),
            ):
                spans = [s for s in data.labels.get(group, []) if s[1] > low and s[0] < high]
                bars = self._pool(self.bar_pools[group], len(spans),
                                  lambda c=color: canvas.create_rectangle(0, 0, 0, 0, fill=c, outline=""))
                labels = self._pool(self.bar_text_pools[group], len(spans),
                                    lambda: canvas.create_text(0, 0, font=SMALL, fill="white"))
                for (start, end, label), bar, text in zip(spans, bars, labels):
                    left, right = max(tx0 + 1, float(self._x(start))), min(tx1 - 1, float(self._x(end)))
                    canvas.coords(bar, left, row0, right, row1)
                    canvas.itemconfigure(bar, state="normal")
                    canvas.coords(text, (left + right) / 2, (row0 + row1) / 2)
                    canvas.itemconfigure(text, text=label, state="normal" if right - left >= 34 else "hidden")

        # 总览上的框。
        ox0, oy0, ox1, oy1 = self.overview_rect
        left = ox0 + low / self.duration * (ox1 - ox0)
        right = ox0 + high / self.duration * (ox1 - ox0)
        if right - left < 4:
            middle = (left + right) / 2
            left, right = middle - 2, middle + 2
        self.ocanvas.coords(self.window_item, left, oy0 + 1, right, oy1 - 1)
        if created:
            self._restack()
        if self.on_change is not None:
            self.on_change(low, high)

    def _fit_y(self, first: int, last: int) -> None:
        """每个子图的纵轴：跟着窗口缩放时按窗口里的数据定，否则按整段定。"""
        canvas = self.canvas
        self.ylims = []
        for i, (rect, panel) in enumerate(zip(self.rows, self.panels)):
            parts = []
            for column, _name, _color in panel.series:
                values = self.data.series(column)
                parts.append(values[first:last] if self.autoscale else values)
            finite = np.concatenate([p[np.isfinite(p)] for p in parts]) if parts else np.array([])
            if finite.size < 2:
                self.ylims.append((0.0, 1.0))
            else:
                low, high = np.percentile(finite, [0.5, 99.5] if self.autoscale else [0.1, 99.9])
                pad = (high - low) * 0.08 or max(abs(high) * 0.01, 1.0)
                self.ylims.append((float(low - pad), float(high + pad)))
            ylo, yhi = self.ylims[-1]
            x0, y0, x1, y1 = rect
            ticks = [t for t in nice_ticks(ylo, yhi, 3) if ylo <= t <= yhi]
            step = ticks[1] - ticks[0] if len(ticks) > 1 else (yhi - ylo)
            pool = self._pool(self.ytick_pools[i], len(ticks),
                              lambda: canvas.create_text(0, 0, anchor="e", font=SMALL, fill=TEXT))
            for tick, item in zip(ticks, pool):
                y = y1 - (tick - ylo) / ((yhi - ylo) or 1.0) * (y1 - y0)
                canvas.coords(item, x0 - 5, y)
                canvas.itemconfigure(item, text=format_value(tick, step), state="normal")

    # ---- 鼠标 ----

    def _region(self, x: float, y: float) -> str | None:
        if self.x0 <= x <= self.x1 and self.top <= y <= self.axis_y:
            return "panels"
        return None

    def _time_at(self, x: float) -> float:
        return self.low + (x - self.x0) / (self.x1 - self.x0) * self.length

    def _overview_time(self, x: float) -> float:
        ox0, _oy0, ox1, _oy1 = self.overview_rect
        return float(np.clip((x - ox0) / (ox1 - ox0), 0.0, 1.0)) * self.duration

    def _on_wheel(self, event) -> None:
        on_overview = event.widget is self.ocanvas
        if not self._built or (not on_overview and self._region(event.x, event.y) is None):
            return
        delta = event.delta
        if not delta:
            return
        direction = 1.0 if delta > 0 else -1.0
        # macOS 上 Tk 报的是很小的数（不是 120 的倍数），触控板一次滑动会连发很多个。
        amount = float(np.clip(abs(delta) if sys.platform == "darwin" else abs(delta) / 120, 1.0, 3.0))
        self.begin_drag()
        if event.state & 0x0001:                     # Shift + 滚轮 / 触控板左右滑：平移
            self.pan(-direction * 0.06 * amount)
        else:
            center = None if on_overview else self._time_at(event.x)
            self.zoom(0.88 ** (direction * amount), center)
        if self._wheel_job is not None:
            self.canvas.after_cancel(self._wheel_job)
        self._wheel_job = self.canvas.after(300, self._wheel_done)

    def _wheel_done(self) -> None:
        self._wheel_job = None
        self.end_drag()

    def _on_press(self, event) -> None:
        if self._built and self._region(event.x, event.y) == "panels":
            self.begin_drag()
            self._drag = ("pan", event.x, self.low, self.length)

    def _on_drag(self, event) -> None:
        if self._drag is None:
            return
        _, x_start, low, length = self._drag
        self.set_window(low - (event.x - x_start) / (self.x1 - self.x0) * length, length)
        self._on_hover(event)

    def _on_overview_press(self, event) -> None:
        if self._built:
            self.begin_drag()
            self._drag = ("overview",)
            self.set_window(self._overview_time(event.x) - self.length / 2, self.length)

    def _on_overview_drag(self, event) -> None:
        if self._drag is not None:
            self.set_window(self._overview_time(event.x) - self.length / 2, self.length)

    def _on_release(self, _event) -> None:
        if self._drag is not None:
            self._drag = None
            self.end_drag()

    def _on_hover(self, event) -> None:
        """竖着的光标线贯穿所有子图，下面写这一刻的时间：对齐一目了然。"""
        if not self._built or self._region(event.x, event.y) != "panels":
            self._hide_cursor()
            return
        x = float(np.clip(event.x, self.x0, self.x1))
        canvas = self.canvas
        canvas.coords(self.cursor_item, x, self.top, x, self.axis_y)
        canvas.coords(self.cursor_text, x, self.axis_y + 3)
        step = 0.1 if self.length < 60 else 1.0
        canvas.itemconfigure(self.cursor_text, text=format_time(self._time_at(x), step), state="normal")
        x0, y0, x1, y1 = canvas.bbox(self.cursor_text)
        canvas.coords(self.cursor_bg, x0 - 3, y0, x1 + 3, y1)
        for item in (self.cursor_item, self.cursor_bg, self.cursor_text):
            canvas.itemconfigure(item, state="normal")
            canvas.tag_raise(item)

    def _hide_cursor(self) -> None:
        if self._built:
            for item in (self.cursor_item, self.cursor_bg, self.cursor_text):
                self.canvas.itemconfigure(item, state="hidden")

    def _on_configure(self, _event) -> None:
        # 改窗口大小时会连着来很多次，停下来再重排。
        if self._layout_job is not None:
            self.canvas.after_cancel(self._layout_job)
        self._layout_job = self.canvas.after(60, self._relayout)

    def _relayout(self) -> None:
        self._layout_job = None
        if self.data is not None:
            self._build()


class SpeedKnob:
    """播放速度旋钮：按住往上拖（或滚轮）转快，往下转慢，双击回到 1×。"""

    SPEEDS = (0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0)
    DRAG_PX = 14                     # 拖这么多像素换一档

    def __init__(self, master: tk.Misc, on_change: Callable[[float], None], bg: str, size: int = 46) -> None:
        self.canvas = tk.Canvas(master, width=size, height=size, bg=bg, highlightthickness=0, cursor="hand2")
        self.on_change = on_change
        self.size = size
        self.index = self.SPEEDS.index(1.0)
        self._drag: tuple[int, int] | None = None
        c, r = size / 2, size / 2 - 3
        self.canvas.create_oval(c - r, c - r, c + r, c + r, fill="#F3F5F8", outline=FRAME, width=1.5)
        for i in range(len(self.SPEEDS)):                 # 每一档一个小点
            x, y = self._point(i, r + 0.5)
            self.canvas.create_oval(x - 1.2, y - 1.2, x + 1.2, y + 1.2, fill=FRAME, outline="")
        self.pointer = self.canvas.create_line(c, c, c, c, fill=WINDOW_COLOR, width=3, capstyle=tk.ROUND)
        self.canvas.create_oval(c - 3, c - 3, c + 3, c + 3, fill=TEXT, outline="")
        self.canvas.bind("<ButtonPress-1>", self._on_press)
        self.canvas.bind("<B1-Motion>", self._on_drag)
        self.canvas.bind("<ButtonRelease-1>", lambda _event: setattr(self, "_drag", None))
        self.canvas.bind("<MouseWheel>", self._on_wheel)
        self.canvas.bind("<Double-Button-1>", lambda _event: self.set_index(self.SPEEDS.index(1.0)))
        self._draw()

    @property
    def widget(self) -> tk.Canvas:
        return self.canvas

    @property
    def value(self) -> float:
        return self.SPEEDS[self.index]

    def _point(self, index: int, radius: float) -> tuple[float, float]:
        """第 index 档的方向：从左下（-135°）顺时针转到右下（+135°）。"""
        angle = math.radians(-135 + 270 * index / (len(self.SPEEDS) - 1))
        c = self.size / 2
        return c + radius * math.sin(angle), c - radius * math.cos(angle)

    def _draw(self) -> None:
        c = self.size / 2
        x, y = self._point(self.index, self.size / 2 - 9)
        self.canvas.coords(self.pointer, c, c, x, y)

    def set_index(self, index: int) -> None:
        index = int(np.clip(index, 0, len(self.SPEEDS) - 1))
        if index == self.index:
            return
        self.index = index
        self._draw()
        self.on_change(self.value)

    def _on_press(self, event) -> None:
        self._drag = (event.y, self.index)

    def _on_drag(self, event) -> None:
        if self._drag is not None:
            y0, index0 = self._drag
            self.set_index(index0 + round((y0 - event.y) / self.DRAG_PX))   # 往上拖转快

    def _on_wheel(self, event) -> None:
        if event.delta:
            self.set_index(self.index + (1 if event.delta > 0 else -1))
