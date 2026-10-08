"""界面上跟着方向盘一起转的小方向盘（画在 Tk Canvas 上）。

角度左正右负，和 steering.py 一致：方向盘往左打，图上的方向盘逆时针转。
顶上那道橙色标记就是方向盘正中的那一点，转了多少一眼看得出。图只能表示一圈
以内的位置，打了一圈多（比如 +450°）要看旁边的数字或刻度条。
"""

from __future__ import annotations

import math
import tkinter as tk

SPOKES_DEG = (90, 180, 270)          # 3 点、6 点、9 点方向的三根辐条
RIM_COLOR = "#1F3A5F"
MARK_COLOR = "#E8590C"
IDLE_COLOR = "#B8C2CF"               # 没校准、没连上：灰的，不转


def rotate(cx: float, cy: float, radius: float, at_deg: float, wheel_deg: float) -> tuple[float, float]:
    """方向盘上原来在 at_deg（从正上方顺时针量）的那一点，方向盘往左打 wheel_deg 之后在哪。"""
    a = math.radians(at_deg - wheel_deg)
    return cx + radius * math.sin(a), cy - radius * math.cos(a)


class WheelGauge:
    def __init__(self, canvas: tk.Canvas, size: int) -> None:
        self.canvas = canvas
        self.center = size / 2
        self.rim_width = max(2.0, size * 0.09)
        self.radius = size / 2 - self.rim_width / 2 - 1
        self.hub_radius = self.radius * 0.24
        c, r = self.center, self.radius
        self.rim = canvas.create_oval(c - r, c - r, c + r, c + r, width=self.rim_width)
        self.spokes = [
            canvas.create_line(0, 0, 0, 0, width=max(2.0, size * 0.07), capstyle=tk.ROUND)
            for _ in SPOKES_DEG
        ]
        h = self.hub_radius
        self.hub = canvas.create_oval(c - h, c - h, c + h, c + h, width=0)
        self.mark = canvas.create_line(0, 0, 0, 0, width=max(3.0, size * 0.1), capstyle=tk.BUTT)
        self.angle: float | None = 0.0          # 让第一次 set_angle(None) 一定会画
        self.set_angle(None)

    def set_angle(self, angle: float | None) -> None:
        """方向盘转到 angle 度（左正右负）；None 表示不知道（没校准或没连上）。"""
        if angle is not None and self.angle is not None and abs(angle - self.angle) < 0.5:
            return                              # 变化不到半度，不重画
        if angle is None and self.angle is None:
            return
        self.angle = angle
        deg = angle or 0.0
        color = RIM_COLOR if angle is not None else IDLE_COLOR
        c, r = self.center, self.radius
        self.canvas.itemconfigure(self.rim, outline=color)
        self.canvas.itemconfigure(self.hub, fill=color)
        for item, at in zip(self.spokes, SPOKES_DEG):
            x0, y0 = rotate(c, c, self.hub_radius, at, deg)
            x1, y1 = rotate(c, c, r, at, deg)
            self.canvas.coords(item, x0, y0, x1, y1)
            self.canvas.itemconfigure(item, fill=color)
        x0, y0 = rotate(c, c, r - self.rim_width * 1.2, 0, deg)
        x1, y1 = rotate(c, c, r + self.rim_width / 2, 0, deg)
        self.canvas.coords(self.mark, x0, y0, x1, y1)
        self.canvas.itemconfigure(self.mark, fill=MARK_COLOR if angle is not None else IDLE_COLOR)

    def mark_position(self) -> tuple[float, float]:
        """顶上标记现在的位置（自检用）。"""
        x0, y0, x1, y1 = self.canvas.coords(self.mark)
        return (x0 + x1) / 2, (y0 + y1) / 2
