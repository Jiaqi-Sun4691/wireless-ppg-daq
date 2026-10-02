"""环境光：方向盘上那只 PPG（指端）没被手指盖住的时候，看环境光对它影响多大。

先说清楚能测什么、测不了什么。Pulse Sensor Amped 的光电管后面是隔直电容，再
放大三百多倍，**稳定的光照被电容挡掉了**——停在太阳底下、没盖住的传感器，读数
照样会慢慢回到中间。所以测不出"现在多亮"（勒克斯），能测的是光的变化：

  抬手跳变   手指离开那一下，进光量突然变了，读数猛跳一下再慢慢回来。没盖住时
             的光和盖住时（LED 被手指反射回来的光）差得越多，跳得越狠、贴在量程
             边上越久。往上还是往下跳，取决于没盖住时更亮还是更暗。
  裸露       跳过去以后、手还没放回来那几秒：读数贴边的比例和摆幅。光线一直在
             变（树影、隧道、路灯一盏盏掠过）就大，光线稳定就小。
  握着       同样光线下正常握着时的饱和比例和摆幅，作对照。

饱和：贴着 0，或者到了顶部平台。顶部不是 4095——运放输出到不了 ADC 满量程，
20 趟历史数据里顶部平台都在 3313～3394，所以 ≥3250 就算到顶。

两个来源：开车前的「环境光校准」，和开车时标的「手离开方向盘」。
"""

from __future__ import annotations

from collections import deque
import csv
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np

from .labels import MANEUVER, TIMED_OUT_NOTE, Segment

ROWS_PER_SECOND = 1000 / 48          # 采集节奏 48 ms 一行


def _rows(seconds: float) -> int:
    return round(seconds * ROWS_PER_SECOND)


LOW_RAIL = 5
HIGH_RAIL = 3250
HANDS_OFF_LABEL = "手离开方向盘"

# 「手离开方向盘」这一段（已经前后各补过半秒）里怎么切：
#   手真正离开大约在点按钮前 0.5～1.5 秒，也就是时间段起点前后 1 秒之内。
#   跳变看起点前 1 秒到起点后 2 秒；之前 2 秒握着的读数当基准。
#   裸露从起点后 2 秒算起，到终点前 1.5 秒为止——放回去那一下也会跳。
LIFT_LEAD_ROWS = _rows(1.0)
JUMP_ROWS = _rows(3.0)
BASELINE_ROWS = _rows(2.0)
EXIT_ROWS = _rows(1.5)
MIN_EXPOSED_ROWS = _rows(1.0)
COVERED_ROWS = _rows(10.0)           # 握着的对照：跳变窗之前的 10 秒
MIN_COVERED_ROWS = _rows(3.0)

# 握着都有这么多读数在饱和，基本就是漏光或者按压不对，不是正常的光线波动。
LEAK_WARN_PCT = 20.0

CALIBRATION_SOURCE = "开车前校准"
AMBIENT_SUFFIX = "_环境光.csv"
AMBIENT_FILE_COLUMNS = (
    "source", "start_time", "end_time", "seconds", "start_row", "end_row",
    "lift_jump", "lift_rail_seconds",
    "exposed_saturated_pct", "exposed_swing",
    "covered_saturated_pct", "covered_swing",
    "note",
)
TOO_SHORT_NOTE = "太短，没算裸露"
NO_BASELINE_NOTE = "前面握着的数据不够，没算跳变"


def saturated(values: Sequence[float] | np.ndarray) -> np.ndarray:
    x = np.asarray(values)
    return (x <= LOW_RAIL) | (x >= HIGH_RAIL)


@dataclass(frozen=True, slots=True)
class LightMetrics:
    """一段读数：多少比例贴在量程边上，摆幅多大（p95 - p5，ADC 计数）。"""

    rows: int
    saturated_pct: float
    swing: int

    def describe(self) -> str:
        return f"饱和 {self.saturated_pct:.0f}%、摆幅 {self.swing}"

    def to_dict(self) -> dict:
        return {"rows": self.rows, "saturated_pct": self.saturated_pct, "swing": self.swing}

    @classmethod
    def from_dict(cls, data: dict | None) -> LightMetrics | None:
        if not data:
            return None
        return cls(int(data["rows"]), float(data["saturated_pct"]), int(data["swing"]))


def light_metrics(values: Sequence[float] | np.ndarray, min_rows: int = 1) -> LightMetrics | None:
    x = np.asarray(values, dtype=float)
    if len(x) < max(1, min_rows):
        return None
    swing = np.percentile(x, 95) - np.percentile(x, 5)
    return LightMetrics(len(x), round(100 * float(saturated(x).mean()), 1), int(round(swing)))


@dataclass(frozen=True, slots=True)
class Jump:
    """抬手那一下：相对之前握着的读数跳得最远的一下（带正负），以及贴边多久。"""

    delta: int
    rail_seconds: float

    def describe(self) -> str:
        if self.delta == 0:
            text = "没跳"
        else:
            text = f"{'往上' if self.delta > 0 else '往下'}跳 {abs(self.delta)}"
        if self.rail_seconds >= 0.05:
            text += f"（贴边 {self.rail_seconds:.1f} 秒）"
        return text

    def to_dict(self) -> dict:
        return {"delta": self.delta, "rail_seconds": self.rail_seconds}

    @classmethod
    def from_dict(cls, data: dict | None) -> Jump | None:
        if not data:
            return None
        return cls(int(data["delta"]), float(data["rail_seconds"]))


def lift_jump(before: Sequence[float] | np.ndarray, window: Sequence[float] | np.ndarray) -> Jump | None:
    before = np.asarray(before, dtype=float)
    window = np.asarray(window, dtype=float)
    if len(before) < BASELINE_ROWS // 2 or len(window) == 0:
        return None
    base = float(np.median(before))
    deviation = window - base
    peak = deviation[int(np.argmax(np.abs(deviation)))]
    rail = float(saturated(window).sum()) / ROWS_PER_SECOND
    return Jump(int(round(peak)), round(rail, 2))


@dataclass(slots=True)
class AmbientMeasurement:
    """一次环境光测量：开车前校准一次，或者一段「手离开方向盘」。"""

    source: str
    start_time: str
    end_time: str
    seconds: float
    start_row: int | None
    end_row: int | None
    jump: Jump | None
    exposed: LightMetrics | None
    covered: LightMetrics | None
    note: str = ""

    def describe(self) -> str:
        parts = []
        if self.jump is not None:
            parts.append(f"抬手{self.jump.describe()}")
        if self.exposed is not None:
            parts.append(f"没盖住时{self.exposed.describe()}")
        if self.covered is not None:
            parts.append(f"握着时{self.covered.describe()}")
        if self.note:
            parts.append(self.note)
        return "，".join(parts) if parts else "数据不够，没算出来"

    def to_dict(self) -> dict:
        return {
            "source": self.source,
            "start_time": self.start_time,
            "end_time": self.end_time,
            "seconds": self.seconds,
            "start_row": self.start_row,
            "end_row": self.end_row,
            "jump": self.jump.to_dict() if self.jump else None,
            "exposed": self.exposed.to_dict() if self.exposed else None,
            "covered": self.covered.to_dict() if self.covered else None,
            "note": self.note,
        }

    @classmethod
    def from_dict(cls, data: dict | None) -> AmbientMeasurement | None:
        if not data:
            return None
        try:
            return cls(
                data["source"], data["start_time"], data["end_time"], float(data["seconds"]),
                data.get("start_row"), data.get("end_row"),
                Jump.from_dict(data.get("jump")),
                LightMetrics.from_dict(data.get("exposed")),
                LightMetrics.from_dict(data.get("covered")),
                data.get("note", ""),
            )
        except (KeyError, TypeError, ValueError):
            return None

    def csv_row(self) -> list:
        def blank(value):
            return "" if value is None else value
        return [
            self.source, self.start_time, self.end_time, f"{self.seconds:.2f}",
            blank(self.start_row), blank(self.end_row),
            blank(self.jump and self.jump.delta), blank(self.jump and self.jump.rail_seconds),
            blank(self.exposed and self.exposed.saturated_pct), blank(self.exposed and self.exposed.swing),
            blank(self.covered and self.covered.saturated_pct), blank(self.covered and self.covered.swing),
            self.note,
        ]


def hands_off_segments(segments: Sequence[Segment]) -> list[Segment]:
    return [s for s in segments if s.group == MANEUVER and s.label == HANDS_OFF_LABEL]


def measure_span(
    finger: np.ndarray,
    first_row: int,
    last_row: int,
    others: Sequence[Segment] = (),
) -> tuple[Jump | None, LightMetrics | None, LightMetrics | None]:
    """按行号量一段「手离开方向盘」。finger[i] 是第 i+1 行；others 里的段不算握着。"""
    n = len(finger)
    blocked = np.zeros(n + 1, dtype=bool)          # 下标就是行号，0 不用
    for s in others:
        blocked[max(1, s.first_row):min(n, s.last_row) + 1] = True

    def take(first: int, last: int, skip_blocked: bool = False) -> np.ndarray:
        first, last = max(1, first), min(n, last)
        if last < first:
            return finger[:0]
        values = finger[first - 1:last]
        return values[~blocked[first:last + 1]] if skip_blocked else values

    jump_start = first_row - LIFT_LEAD_ROWS
    exposed_start = jump_start + JUMP_ROWS
    jump = lift_jump(
        take(jump_start - BASELINE_ROWS, jump_start - 1, skip_blocked=True),
        take(jump_start, min(exposed_start - 1, last_row)),
    )
    exposed = light_metrics(take(exposed_start, last_row - EXIT_ROWS), MIN_EXPOSED_ROWS)
    covered = light_metrics(
        take(jump_start - COVERED_ROWS, jump_start - 1, skip_blocked=True), MIN_COVERED_ROWS
    )
    return jump, exposed, covered


def measure_segment(
    finger: np.ndarray, segment: Segment, others: Sequence[Segment] = ()
) -> AmbientMeasurement:
    jump, exposed, covered = measure_span(finger, segment.first_row, segment.last_row, others)
    notes = []
    if exposed is None:
        notes.append(TOO_SHORT_NOTE)
    if jump is None:
        notes.append(NO_BASELINE_NOTE)
    if segment.timed_out:
        notes.append(TIMED_OUT_NOTE)
    return AmbientMeasurement(
        HANDS_OFF_LABEL, segment.first_time, segment.last_time, segment.seconds,
        segment.first_row, segment.last_row, jump, exposed, covered, "；".join(notes),
    )


def measure_hands_off(finger: Sequence[int] | np.ndarray, segments: Sequence[Segment]) -> list[AmbientMeasurement]:
    """把这次采集里每一段「手离开方向盘」量一遍。"""
    x = np.asarray(finger, dtype=float)
    off = hands_off_segments(segments)
    return [measure_segment(x, s, [o for o in off if o is not s]) for s in off]


def ambient_path_for(csv_path: Path) -> Path:
    return csv_path.with_name(csv_path.stem + AMBIENT_SUFFIX)


def write_ambient_file(path: Path, measurements: Sequence[AmbientMeasurement]) -> None:
    temporary = path.with_name(path.name + ".tmp")
    with temporary.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(AMBIENT_FILE_COLUMNS)
        for m in measurements:
            writer.writerow(m.csv_row())
    temporary.replace(path)


def saturation_summary(channels: dict[str, Sequence[int] | np.ndarray]) -> dict[str, float]:
    """整次采集每一路 PPG 有多少读数在饱和（%）。"""
    return {
        name: round(100 * float(saturated(values).mean()), 2)
        for name, values in channels.items()
        if len(values)
    }


class LightCheck:
    """开车前的环境光校准：握着 → 手指离开 5 秒 → 放回去 5 秒。

    一行一行喂指端读数，按行数计时（不看钟），方便测试。每一步前 3 秒是给人
    反应、等跳变过去的，不算进裸露 / 握着。
    """

    STEPS = ("ready", "off", "on", "done")
    PROMPTS = {
        "ready": "手指先放在传感器上，正常握着",
        "off": "手指离开传感器",
        "on": "手指放回去，正常握着",
        "done": "测完了",
    }
    SETTLE_ROWS = _rows(3.0)
    MEASURE_ROWS = _rows(5.0)

    def __init__(self) -> None:
        self.step = "ready"
        self.before: deque[int] = deque(maxlen=BASELINE_ROWS)
        self.current: list[int] = []
        self.recent: deque[int] = deque(maxlen=BASELINE_ROWS)
        self.jump: Jump | None = None
        self.exposed: LightMetrics | None = None
        self.covered: LightMetrics | None = None
        self.warnings: list[str] = []

    @property
    def ready_to_start(self) -> bool:
        return self.step in ("ready", "done") and len(self.before) >= BASELINE_ROWS // 2

    @property
    def no_signal(self) -> bool:
        """指端那块板没接或者没数据：读数一直是 0。"""
        return len(self.recent) == self.recent.maxlen and not any(self.recent)

    @property
    def measuring(self) -> bool:
        return self.step in ("off", "on") and len(self.current) >= self.SETTLE_ROWS

    @property
    def progress(self) -> float:
        if self.step == "done":
            return 1.0
        if self.step == "ready":
            return 0.0
        return min(1.0, len(self.current) / (self.SETTLE_ROWS + self.MEASURE_ROWS))

    def start(self) -> None:
        self.step = "off"
        self.current = []
        self.jump = self.exposed = self.covered = None
        self.warnings = []

    def feed(self, finger: int) -> bool:
        """喂一行。进入下一步就返回 True。"""
        self.recent.append(finger)
        if self.step in ("ready", "done"):
            self.before.append(finger)
            return False
        self.current.append(finger)
        if len(self.current) < self.SETTLE_ROWS + self.MEASURE_ROWS:
            return False
        settle, measure = self.current[:self.SETTLE_ROWS], self.current[self.SETTLE_ROWS:]
        self.current = []
        if self.step == "off":
            self.jump = lift_jump(list(self.before), settle)
            self.exposed = light_metrics(measure)
            self.step = "on"
        else:
            self.covered = light_metrics(measure)
            self.step = "done"
            self.before.clear()
            self._check()
        return True

    def _check(self) -> None:
        if self.covered is not None and self.covered.saturated_pct >= LEAK_WARN_PCT:
            self.warnings.append(
                f"握着的时候也有 {self.covered.saturated_pct:.0f}% 的读数在饱和。多半是光从"
                "手指边上漏进去了，或者压得太紧、太松。可以用黑胶布在传感器周围围一圈"
                "挡光，再测一次。"
            )

    def result(self, start_time: str, end_time: str) -> AmbientMeasurement | None:
        if self.step != "done":
            return None
        seconds = 2 * (self.SETTLE_ROWS + self.MEASURE_ROWS) / ROWS_PER_SECOND
        return AmbientMeasurement(
            CALIBRATION_SOURCE, start_time, end_time, round(seconds, 2), None, None,
            self.jump, self.exposed, self.covered,
            "握着时饱和偏多，可能漏光" if self.warnings else "",
        )
