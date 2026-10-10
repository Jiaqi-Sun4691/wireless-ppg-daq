"""方向盘 IMU → 车的前后、上下加速度（单位 g）。逐点算，不平滑，不改 CSV。

方向盘 IMU 跟着方向盘转，传感器的 x / y / z 跟车的方向对不上。方向盘校准（左 → 中 →
右 → 中）定下了转向柱方向 u，它不随方向盘转。每一行加速度 a 拆成两个不管方向盘转到
哪都不变的量：

    p = a·u              沿转向柱
    q = |a − p·u|        垂直转向柱那部分的大小

转向柱朝车头往下斜 θ 度。在「前-上」这个平面里转回 θ，就是车的坐标：

    前后 = ( p·cosθ + q·sinθ ) / G          正 = 加速，负 = 减速、刹车
    上下 = ( −p·sinθ + q·cosθ ) / G − 1      减 1 去掉重力，剩下的是路面颠簸

G 是整趟 |a| 的中位数（1 g 对应多少计数）；θ 由 sinθ = −median(p) / G 定（整趟平均下来
不加速、路是平的）。车停着不动时两条都是 0。

这是换坐标：(前后, 上下, 方向盘平面里的方向) 和原始三轴一一对应，可以换回去，不丢信息。
两个限制：
  - 左右（过弯）加速度和方向盘转角在传感器里分不开，这里不给。过弯时 q 会偏大一点，
    0.3 g 的弯前后约多 0.02 g。
  - 上下坡时重力会混进前后：加速度计本身分不出"在上坡"和"在加速"。
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class VehicleAcceleration:
    forward: np.ndarray          # 前后，g
    vertical: np.ndarray         # 上下（已减掉重力），g
    tilt_deg: float              # 转向柱倾角
    g_counts: float              # 1 g 对应多少计数


def vehicle_acceleration(acc: np.ndarray, column_axis) -> VehicleAcceleration | None:
    """acc：方向盘 IMU 三轴加速度（原始计数，每行一个点）；column_axis：校准得到的转向柱方向。"""
    acc = np.asarray(acc, dtype=float)
    if acc.ndim != 2 or acc.shape[0] == 0:
        return None
    g = float(np.median(np.linalg.norm(acc, axis=1)))
    u = np.asarray(column_axis, dtype=float)
    if g <= 0 or np.linalg.norm(u) == 0:
        return None
    u = u / np.linalg.norm(u)
    p = acc @ u
    if np.median(p) > 0:                 # u 取顺着转向柱朝车头、往下的那一头
        u, p = -u, -p
    q = np.linalg.norm(acc - np.outer(p, u), axis=1)
    sin_t = float(np.clip(-np.median(p) / g, 0.0, 1.0))
    cos_t = math.sqrt(1.0 - sin_t * sin_t)
    forward = (p * cos_t + q * sin_t) / g
    vertical = (-p * sin_t + q * cos_t) / g - 1.0
    return VehicleAcceleration(forward, vertical, math.degrees(math.asin(sin_t)), g)
