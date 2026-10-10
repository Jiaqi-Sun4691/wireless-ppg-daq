"""数据查看页的画布：直接用 Tk Canvas 画，不用 matplotlib。

为什么：拖进度条要跟手。在这台 Mac（Retina）上实测每拖一下：
  matplotlib 整张重画                ≈ 210 ms（5 帧/秒）
  matplotlib 只重画会动的部分再贴图  ≈ 60 ms（16 帧/秒）——慢在把整张图贴进 Tk 窗口
  Tk 自己画线                        ≈ 12 ms（80 帧/秒），而且是屏幕原生分辨率
所以交互用 Tk 画；存图时再用 matplotlib（viewer.SubplotView）按当前窗口画一张。

所有子图共用同一个时间窗口 (low, length)，左右边界在屏幕上是同一列像素，竖着的
时间刻度线一直贯穿所有子图——严格时间对齐。

播放：窗口按真实时间往前走（1× 就是 1 秒走 1 秒），速度 0.5×～10×。播放和暂停
都不动纵轴——一边播一边缩放波形忽高忽低，一按暂停就缩放也像波形变了。

纵轴跟着窗口缩放时，你拖、缩放、拉滑条的过程中纵轴就跟着走，而且是用 0.2 秒左右
滑过去，不是一下子跳；松手以后什么都不再变。数据还在纵轴范围里、占了一半以上高度
时纵轴干脆不动，稍微挪一点不会一直跟着抖。

画的时候窗口起点对齐到整像素：1 分钟窗口 1× 播放每帧只该挪零点几个像素，不对齐
的话每一帧线都落在不同的半个像素上，抗锯齿把线边描得每帧不一样，看着又虚又闪。
对齐以后线是整像素整像素地平移，形状一帧都不变；没挪满一个像素的帧干脆不重画。
播放时每一帧挪的像素数也固定（按速度算好每隔多久挪一次）：每帧忽而挪 1 个、忽而
挪 3 个像素，速度没变也看着一抖一抖的。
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
SPEED_MIN, SPEED_MAX = 0.5, 10.0
YLIM_KEEP_FILL = 0.5         # 数据没出界、还占纵轴一半以上高度：纵轴不动
YLIM_GLIDE_TAU_S = 0.07      # 纵轴滑向新范围的快慢：0.2 秒走完 95%


def speed_from_position(position: float) -> float:
    """速度滑块 0～1 → 0.5×～10×，对数刻度（1× 附近调得细），保留一位小数。"""
    return round(SPEED_MIN * (SPEED_MAX / SPEED_MIN) ** float(np.clip(position, 0.0, 1.0)), 1)


def position_from_speed(speed: float) -> float:
    return float(np.log(np.clip(speed, SPEED_MIN, SPEED_MAX) / SPEED_MIN) / np.log(SPEED_MAX / SPEED_MIN))


def minmax_aligned(
    x: np.ndarray, y: np.ndarray, first: int, last: int, bucket: int
) -> tuple[np.ndarray, np.ndarray]:
    """[first, last) 这段按每 bucket 个采样点留一对最小、最大值。

    分组按采样点的绝对序号对齐（第 0～b-1 个一组、第 b～2b-1 个一组……），不按
    窗口的起点分：窗口往后滑一点，同一段数据留下来的点还是那几个，播放时波形不会
    一闪一闪地变。bucket ≤ 1 时就是原始的每一个点。
    """
    if bucket <= 1:
        return x[first:last], y[first:last]
    start = (first // bucket) * bucket
    end = min(x.size, -(-last // bucket) * bucket)
    usable = start + ((end - start) // bucket) * bucket
    xs, ys = x[start:usable].reshape(-1, bucket), y[start:usable].reshape(-1, bucket)
    rows = np.arange(xs.shape[0])
    low, high = ys.argmin(axis=1), ys.argmax(axis=1)
    one, two = np.minimum(low, high), np.maximum(low, high)
    out_x = np.column_stack([xs[rows, one], xs[rows, two]]).ravel()
    out_y = np.column_stack([ys[rows, one], ys[rows, two]]).ravel()
    return np.concatenate([out_x, x[usable:end]]), np.concatenate([out_y, y[usable:end]])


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

    PLAY_MIN_FRAME_S = 1 / 30        # 播放每帧至少隔这么久（画一帧要十几到几十毫秒）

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
        self._next_frame = 0.0
        self._draw_low = 0.0                          # 实际画的窗口起点（对齐到整像素）
        self._drawn: tuple | None = None              # 上一帧画的是什么，没变就不重画
        self.data: SessionData | None = None
        self.panels: list[Panel] = []
        self.show_labels = True
        self.autoscale = True
        self.show_samples = True
        self.low, self.length = 0.0, DEFAULT_WINDOW_S
        self.ylims: list[tuple[float, float]] = []             # 现在画的纵轴范围
        self._ygoal: list[tuple[float, float]] = []            # 纵轴正滑向的范围
        self._glide_job: str | None = None
        self._glide_last = 0.0
        self.rows: list[tuple[float, float, float, float]] = []   # 每个子图的 (x0, y0, x1, y1)
        self.timeline_rect: tuple[float, float, float, float] | None = None
        self.overview_rect = (0.0, 0.0, 1.0, 1.0)
        self.x0, self.x1 = float(self.LEFT), 200.0
        self.axis_y = 0.0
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
        if data is not None and data.seconds.size > 2:
            self.interval_s = float(np.median(np.diff(data.seconds[:2000])))
        else:
            self.interval_s = 0.048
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
            if self.autoscale:
                self._retarget()                  # 纵轴跟着新窗口，滑过去
            if self._glide_job is None:
                self._render(rescale=False)
            # 纵轴还在滑：交给滑的那一帧连同新窗口一起画，一帧只画一遍。

    def zoom(self, factor: float, center: float | None = None) -> None:
        center = self.low + self.length / 2 if center is None else center
        new_length = float(np.clip(self.length * factor, min(MIN_WINDOW_S, self.duration), self.duration))
        self.set_window(center - (center - self.low) * new_length / self.length, new_length)

    def pan(self, fraction: float) -> None:
        self.set_window(self.low + fraction * self.length, self.length)

    def begin_drag(self) -> None:
        """你一上手（拖进度条、拖图、滚轮）就先暂停播放，交给你控制。"""
        self.pause()

    def end_drag(self) -> None:
        """松手：纵轴拖的时候已经跟上了，这里什么都不再变。"""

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
        self._finish_glide()                             # 播放中纵轴不动：还没滑完的直接到位
        # 起点先落到整像素上，之后每帧都挪整数个像素，一直在格子上。
        per_pixel = self.length / (self.x1 - self.x0)
        self.low = round(self.low / per_pixel) * per_pixel
        self._next_frame = time.monotonic()
        self._schedule_tick()
        if self.on_play is not None:
            self.on_play(True)

    def _schedule_tick(self) -> None:
        # 先让 Tk 把这一帧真正画到屏幕上（空闲时才画），再排下一帧。直接 after(16)
        # 的话，一帧画得比 16 ms 久时下一帧总是已经到点，Tk 永远轮不到刷新屏幕。
        self._play_job = self.canvas.after_idle(self._queue_tick)

    def _queue_tick(self) -> None:
        if self._play_job is not None:
            delay = max(1, round((self._next_frame - time.monotonic()) * 1000))
            self._play_job = self.canvas.after(delay, self._play_tick)

    def pause(self) -> None:
        if self._play_job is None:
            return
        job, self._play_job = self._play_job, None
        try:
            self.canvas.after_cancel(job)         # 停在这一帧，画面什么都不改
        except tk.TclError:                       # 窗口已经关了
            return
        if self.on_play is not None:
            self.on_play(False)

    def _play_tick(self) -> None:
        try:
            self._advance()
        except tk.TclError:                       # 窗口已经关了
            self._play_job = None

    def play_step(self) -> tuple[float, float]:
        """每一帧挪多少（数据里的秒）、隔多久（真实的秒）：挪整数个像素，间隔不短于
        PLAY_MIN_FRAME_S。比如 1 分钟窗口 1×：每 60 ms 挪 1 个像素；4×：每 30 ms 挪 2 个。"""
        per_pixel = self.length / (self.x1 - self.x0)          # 一个像素是几秒数据
        pixels_per_second = self.speed / per_pixel
        pixels = max(1, math.ceil(pixels_per_second * self.PLAY_MIN_FRAME_S))
        return pixels * per_pixel, pixels / pixels_per_second

    def _advance(self) -> None:
        data_step, wall_step = self.play_step()
        end = self.duration - self.length
        self.low = min(self.low + data_step, end)
        self._render(rescale=False)                       # 播放中纵轴不动
        now = time.monotonic()
        self._next_frame += wall_step
        if self._next_frame < now - wall_step:
            self._next_frame = now                        # 跟不上就别补：宁可慢一点，也不跳一大步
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
        self._drawn = None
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
        return self.x0 + (np.asarray(t) - self._draw_low) / self.length * (self.x1 - self.x0)

    def _index_range(self, low: float, high: float) -> tuple[int, int]:
        seconds = self.data.seconds
        first = max(0, int(np.searchsorted(seconds, low)) - 1)
        return first, min(seconds.size, int(np.searchsorted(seconds, high)) + 1)

    def _render(self, rescale: bool, force: bool = False) -> None:
        """rescale：纵轴直接按这个窗口重新定（换内容时）；force：纵轴变了，主图要重画。"""
        canvas, data = self.canvas, self.data
        # 起点对齐到整像素（见文件开头）。self.low 保持精确，播放才不会越走越慢。
        per_second = (self.x1 - self.x0) / self.length
        self._draw_low = min(round(self.low * per_second) / per_second, self.duration - self.length)
        low, high = self._draw_low, self._draw_low + self.length
        frame = (low, self.length, self.x0, self.x1)
        if not rescale and not force and frame == self._drawn:
            self._move_overview()                         # 没挪满一个像素：主图不用重画
            return
        self._drawn = frame
        seconds = data.seconds
        first, last = self._index_range(low, high)
        if rescale or len(self.ylims) != len(self.panels):
            self._stop_glide()
            self._ygoal = self._goal_ylims(first, last, keep=False)
            self._set_ylims(self._ygoal)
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
        # 每一列像素一对最大、最小值：采样点比像素少时一个不落（bucket = 1）。
        # bucket 只看窗口长度和画面宽度，播放、拖动时不变，分组也就不会跟着滑。
        bucket = max(1, math.ceil(self.length / self.interval_s / max(width, 1)))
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
                xs, ys = minmax_aligned(seconds, values, first, last, bucket)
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

        if created:
            self._restack()
        self._move_overview()

    def _move_overview(self) -> None:
        """总览上的框跟着走（也对齐到整像素），进度条、时间跟着更新。"""
        low, high = self.low, self.low + self.length
        ox0, oy0, ox1, oy1 = self.overview_rect
        left = round(ox0 + low / self.duration * (ox1 - ox0))
        right = round(ox0 + high / self.duration * (ox1 - ox0))
        if right - left < 4:
            middle = (left + right) // 2
            left, right = middle - 2, middle + 2
        self.ocanvas.coords(self.window_item, left, oy0 + 1, right, oy1 - 1)
        if self.on_change is not None:
            self.on_change(low, high)

    def _goal_ylims(self, first: int, last: int, keep: bool) -> list[tuple[float, float]]:
        """每个子图的纵轴该是多少：跟着窗口缩放时按窗口里的数据定，否则按整段定。

        keep：数据没出现在的范围外、也还占一半以上高度，就留着现在的目标不动。
        """
        goals = []
        for i, panel in enumerate(self.panels):
            parts = []
            for column, _name, _color in panel.series:
                values = self.data.series(column)
                parts.append(values[first:last] if self.autoscale else values)
            finite = np.concatenate([p[np.isfinite(p)] for p in parts]) if parts else np.array([])
            if finite.size < 2:
                goals.append((0.0, 1.0))
                continue
            low, high = np.percentile(finite, [0.5, 99.5] if self.autoscale else [0.1, 99.9])
            held = self._ygoal[i] if keep and i < len(self._ygoal) else None
            if held is not None and held[0] <= low and high <= held[1] \
                    and high - low >= YLIM_KEEP_FILL * (held[1] - held[0]):
                goals.append(held)
                continue
            pad = (high - low) * 0.08 or max(abs(high) * 0.01, 1.0)
            goals.append((float(low - pad), float(high + pad)))
        return goals

    def _retarget(self) -> None:
        """窗口变了：算新的纵轴目标，和现在不一样就开始滑过去。"""
        if len(self._ygoal) != len(self.panels):
            return
        goals = self._goal_ylims(*self._index_range(self.low, self.low + self.length), keep=True)
        if goals == self._ygoal:
            return
        self._ygoal = goals
        if self._glide_job is None:
            self._glide_last = time.monotonic()
            self._glide_job = self.canvas.after_idle(self._queue_glide)

    def _queue_glide(self) -> None:
        # 和播放一样：先让 Tk 把上一帧画到屏幕上（空闲时才画），再排下一帧；
        # 一帧至少隔 16 ms，画得慢的时候不额外等。
        if self._glide_job is not None:
            delay = max(1, round((self._glide_last + 0.016 - time.monotonic()) * 1000))
            self._glide_job = self.canvas.after(delay, self._glide_tick)

    def _glide_tick(self) -> None:
        try:
            now = time.monotonic()
            k = 1.0 - math.exp(-(now - self._glide_last) / YLIM_GLIDE_TAU_S)
            self._glide_last = now
            limits, done = [], True
            for (lo, hi), (goal_lo, goal_hi) in zip(self.ylims, self._ygoal):
                lo, hi = lo + (goal_lo - lo) * k, hi + (goal_hi - hi) * k
                if max(abs(goal_lo - lo), abs(goal_hi - hi)) < 0.003 * (goal_hi - goal_lo):
                    lo, hi = goal_lo, goal_hi                  # 差不到一个像素：到位
                else:
                    done = False
                limits.append((lo, hi))
            self._set_ylims(limits)
            self._render(rescale=False, force=True)        # 连同拖到的新窗口一起画
            self._glide_job = None if done else self.canvas.after_idle(self._queue_glide)
        except tk.TclError:                       # 窗口已经关了
            self._glide_job = None

    def _stop_glide(self) -> None:
        if self._glide_job is not None:
            try:
                self.canvas.after_cancel(self._glide_job)
            except tk.TclError:
                pass
            self._glide_job = None

    def _finish_glide(self) -> None:
        """还在滑的纵轴直接到位（开始播放时：播放中纵轴不动）。"""
        if self._glide_job is not None:
            self._stop_glide()
            self._set_ylims(self._ygoal)
            self._render(rescale=False, force=True)

    def _set_ylims(self, limits: list[tuple[float, float]]) -> None:
        """纵轴范围和左边的刻度。"""
        canvas = self.canvas
        self.ylims = list(limits)
        for i, rect in enumerate(self.rows):
            ylo, yhi = self.ylims[i]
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

