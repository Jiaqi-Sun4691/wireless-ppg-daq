"""采样间隔：Master 多久输出一行。

间隔在烧录前选好，烧进 Master（见 firmware.py），要改就重烧。界面不另外记它，
直接看数据：每一行都带着 Master 的毫秒时间戳，相邻两行一减就是间隔。

凡是"多少秒"的窗口（标注前后补半秒、方向盘停住 1 秒、去直流 1.5 秒……），都
用 rows_for 按实际间隔换成行数。原来这些地方写死了 48 ms 一行，换了采样率就
全错了。
"""

from __future__ import annotations

from typing import Iterable

import numpy as np

DEFAULT_INTERVAL_MS = 48            # 原来一直用的 20.8 Hz
INTERVAL_CHOICES_MS = (20, 24, 32, 40, 48, 64, 80, 100)
MIN_INTERVAL_MS = 20                # MAX30102 每秒出 50 个样本，再快就是重复值
MAX_INTERVAL_MS = 200


def rows_for(seconds: float, interval_ms: float = DEFAULT_INTERVAL_MS) -> int:
    """这么多秒是多少行（至少 1 行）。"""
    return max(1, round(seconds * 1000 / interval_ms))


def interval_from_timestamps(timestamps: Iterable[int]) -> float:
    """从 Master 时间戳看出采样间隔：相邻两行之差的中位数。数据太少就当默认值。"""
    stamps = np.asarray(list(timestamps), dtype=float)
    if stamps.size < 3:
        return float(DEFAULT_INTERVAL_MS)
    steps = np.diff(stamps)
    steps = steps[steps > 0]
    if steps.size < 2:
        return float(DEFAULT_INTERVAL_MS)
    return float(np.median(steps))


def describe_interval(interval_ms: float) -> str:
    return f"{interval_ms:g} ms（{1000 / interval_ms:.1f} Hz）"
