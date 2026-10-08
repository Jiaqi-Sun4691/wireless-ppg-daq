"""方向盘转角：从方向盘上那块 IMU 的加速度计还原，再用它校准转弯标注。

原理：方向盘绕转向柱转动时，重力在传感器里的方向绕转向柱画一个圆锥——沿
转向柱的分量不变，垂直于转向柱的分量转过的角度就是方向盘转角。所以只要知道
三样东西：转向柱在传感器坐标里的方向、哪里是零点、哪边是左，就能从任何一行
数据算出转角。

这三样每次装板子都会变：5 月到 9 月的 18 趟数据里至少有 4 种装法，彼此差
10°～70°。所以每次装好要校准一次：回正、左打满、右打满、再回正。

不用陀螺仪：这块 IMU 的陀螺仪有死区，30%～60% 的读数正好是 0，积分会漂。

误差：路面横坡、转弯时的离心力会让表观重力偏一点，量级几度到十几度。对转弯
（几百度）没有影响，对变道（几十度）有影响——所以这里只校准左转、右转、掉头。
"""

from __future__ import annotations

from collections import deque
import csv
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path

import numpy as np

from .timing import DEFAULT_INTERVAL_MS, interval_from_timestamps, rows_for

# 下面的窗口都按行数算（回放快慢不影响判断），行数由秒数和采样间隔换算，
# 见 timing.rows_for。这几个秒数是在 48 ms 一行时调好的行数换算来的，所以
# 48 ms 时行数和原来一模一样。
SMOOTH_S = 0.24                    # 5 行：压掉颠簸又不拖慢起止点
STILL_S = 0.96                     # 20 行，约 1 秒
# 校准时手扶着方向盘，停在中间也会慢慢晃一两度。门槛放在 6°（重力方向 1 秒内
# 的最大偏离），能容忍方向盘 ±3° 的晃动——合成测试里 3° 的门槛在 ±2° 的晃动下
# 就认不出回正，向导还会把下一个停住的位置当成回正，后面全错位。满舵那两步顶
# 着机械限位，本来就稳；真在转方向盘时 1 秒内的偏离远大于 6°。
STILL_MAX_DEG = 6.0
# 1 秒的窗口本身已经保证这 1 秒没怎么动，再确认半秒就够了：每步停约 1.5 秒。
HOLD_CONFIRM_S = 0.48              # 10 行
# 每一步都是一次大幅转动（中间到满舵四五百度），至少转这么多才算这一步"打过了"，
# 免得打开向导时手一碰、晃几下就被当成一步。不能定太高：定到 180° 时，只打了
# 150° 的人会卡在某一步不动，连"没打满"的提示都看不到。
MIN_TURN_PATH_DEG = 100
# 回正不要求很准：停在 ±30° 以内就算回正了。两次回正一起定零点，取平均。
CENTER_TOLERANCE_DEG = 30
# 两次回正的位置差得太多，说明有一次没摆正，提醒重来。
CENTER_SPREAD_WARN_DEG = 20

# 自动回正：重力只能告诉你方向盘指向哪个角度（-180°～180°），分不出 30° 和
# 390°。多转了几圈得靠前后连着数，而数圈是会数错的——18 趟真实数据里有 3 趟
# 出现了整 360° 的跳变，而且之后一直错下去。直行时方向盘一定是回正的，所以
# 每段直行都拿来把圈数重新对一次：读数稳定在 0° 附近超过 5 秒，就是回正。
# 不会把"打了一整圈"当成回正：方向盘打着 360°，车在绕圈，不可能稳定开 5 秒。
CENTERED_DEG = 30
CENTERED_S = 5.0

# 转向事件：转角超过 TURN_ON_DEG 算一次转弯，往两边延伸到回落到 TURN_OFF_DEG 以内。
TURN_ON_DEG = 90
TURN_OFF_DEG = 15
MATCH_WINDOW_S = 5.0               # 在你点击前后这么多秒里找对应的方向盘动作
MISSED_TURN_DEG = 180              # 没人标、但转了这么多的，报出来"可能漏标"

# 左转、掉头方向盘往左打；右转往右。只校准这三种——变道、急刹、急加速
# 用重力测不准，原样保留。
TURN_DIRECTION = {"左转": +1, "掉头": +1, "右转": -1}

CALIBRATED_COLUMNS = ("steering_deg", "maneuver_calibrated")
REPORT_SUFFIX = "_标注校准.csv"


def _smooth(acc: np.ndarray, rows: int = rows_for(SMOOTH_S)) -> np.ndarray:
    if rows <= 1 or len(acc) < rows:
        return acc.astype(float)
    kernel = np.ones(rows) / rows
    return np.column_stack([np.convolve(acc[:, i], kernel, mode="same") for i in range(3)])


def _unit(acc: np.ndarray) -> np.ndarray:
    norm = np.linalg.norm(acc, axis=-1, keepdims=True)
    return acc / np.maximum(norm, 1e-9)


def _angle_between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.degrees(np.arccos(np.clip(np.sum(a * b, axis=-1), -1.0, 1.0)))


@dataclass(slots=True)
class SteeringCalibration:
    axis: tuple[float, float, float]       # 转向柱方向（传感器坐标，单位向量）
    zero: tuple[float, float, float]       # 回正时重力在方向盘平面里的方向
    left_sign: int                         # 原始转角乘它之后，左打为正
    left_lock_deg: float                   # 左打满多少度
    right_lock_deg: float                  # 右打满多少度（正数）
    planarity: float                       # 第三主成分方差占比：越小越说明重力确实在一个平面里转
    calibrated_at: str = field(default_factory=lambda: datetime.now().isoformat(timespec="seconds"))

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict | None) -> SteeringCalibration | None:
        if not data:
            return None
        try:
            return cls(
                axis=tuple(float(x) for x in data["axis"]),
                zero=tuple(float(x) for x in data["zero"]),
                left_sign=int(data["left_sign"]),
                left_lock_deg=float(data["left_lock_deg"]),
                right_lock_deg=float(data["right_lock_deg"]),
                planarity=float(data["planarity"]),
                calibrated_at=str(data.get("calibrated_at", "")),
            )
        except (KeyError, TypeError, ValueError):
            return None

    @property
    def calibrated_date(self) -> str:
        return self.calibrated_at[:10]

    def wrapped_angles(self, unit_g: np.ndarray) -> np.ndarray:
        """每个重力方向对应的转角，落在 -180°～180°（还没展开）。"""
        axis, zero = np.asarray(self.axis), np.asarray(self.zero)
        other = np.cross(axis, zero)
        return self.left_sign * np.degrees(np.arctan2(unit_g @ other, unit_g @ zero))

    def angles(self, acc: np.ndarray, interval_ms: float = DEFAULT_INTERVAL_MS) -> np.ndarray:
        """一整段加速度 → 方向盘转角（度，左正右负），已展开成连续的。

        每一行的角度都是直接从这一行的重力方向算出来的，不累加，所以开多久都
        不会漂。唯一会累积的是"转了几圈"，由每段直行自动回正来纠正。
        """
        smoothed = _smooth(np.asarray(acc, dtype=float), rows_for(SMOOTH_S, interval_ms))
        wrapped = self.wrapped_angles(_unit(smoothed))
        return recenter(np.degrees(np.unwrap(np.radians(wrapped))), wrapped, interval_ms)


def centered_runs(
    wrapped: np.ndarray, interval_ms: float = DEFAULT_INTERVAL_MS
) -> list[tuple[int, int]]:
    """读数稳定在 0° 附近够久的每一段（直行、方向盘回正）。"""
    needed = rows_for(CENTERED_S, interval_ms)
    near = np.abs(wrapped) < CENTERED_DEG
    runs, i, n = [], 0, len(wrapped)
    while i < n:
        if not near[i]:
            i += 1
            continue
        j = i
        while j < n and near[j]:
            j += 1
        if j - i >= needed:
            runs.append((i, j))
        i = j
    return runs


def recenter(
    angle: np.ndarray, wrapped: np.ndarray, interval_ms: float = DEFAULT_INTERVAL_MS
) -> np.ndarray:
    """用每段直行把圈数对齐：这一段的整圈偏差，一直用到下一段直行开始。"""
    angle = angle.copy()
    runs = centered_runs(wrapped, interval_ms)
    if not runs:
        # 一段直行都没有（很短的采集），退而求其次：把整体挪到最接近 0 的那一圈。
        return angle - 360 * np.round(np.median(angle) / 360)
    for index, (start, end) in enumerate(runs):
        offset = 360 * np.round(np.median(angle[start:end]) / 360)
        begin = 0 if index == 0 else start
        stop = runs[index + 1][0] if index + 1 < len(runs) else len(angle)
        angle[begin:stop] -= offset
    return angle


def fit_calibration(
    acc: np.ndarray, left: slice, centers: list[slice], right: slice,
    smooth_rows: int = rows_for(SMOOTH_S),
) -> tuple[SteeringCalibration, list[str], float]:
    """用 左打满 → 回正 → 右打满 → 回正 这一整段数据定出安装参数。

    零点取几次回正的平均方向——手不一定每次都摆得很正，平均一下误差会小一半。
    返回校准结果、需要提醒的问题（空列表就是校准良好）、两次回正相差多少度。
    """
    g = _unit(_smooth(np.asarray(acc, dtype=float), smooth_rows))
    marks = [left, right, *centers]
    begin, stop = min(m.start for m in marks), max(m.stop for m in marks)
    sweep = g[begin:stop]
    _, singular, vectors = np.linalg.svd(sweep - sweep.mean(0), full_matrices=False)
    axis = vectors[2]
    planarity = float(singular[2] ** 2 / np.sum(singular ** 2))

    warnings: list[str] = []
    in_plane = []
    for mark in centers:
        g0 = g[mark].mean(0)
        in_plane.append(g0 - (g0 @ axis) * axis)
    average = np.mean([v / max(np.linalg.norm(v), 1e-9) for v in in_plane], axis=0)
    if min(np.linalg.norm(v) for v in in_plane) < 0.2:
        warnings.append("方向盘几乎是水平的，重力在方向盘平面里的分量太小，测不准转角。")
    zero = average / max(np.linalg.norm(average), 1e-9)

    calibration = SteeringCalibration(
        axis=tuple(float(x) for x in axis),
        zero=tuple(float(x) for x in zero),
        left_sign=1,
        left_lock_deg=0.0,
        right_lock_deg=0.0,
        planarity=planarity,
    )
    # 沿着整段扫动展开，再以几次回正的平均为 0°。
    path = np.degrees(np.unwrap(np.radians(calibration.wrapped_angles(sweep))))
    at = lambda mark: float(np.median(path[mark.start - begin:mark.stop - begin]))
    center_levels = [at(mark) for mark in centers]
    reference = float(np.mean(center_levels))
    left_angle, right_angle = at(left) - reference, at(right) - reference
    spread = float(max(center_levels) - min(center_levels)) if len(centers) > 1 else 0.0
    if left_angle < 0:
        calibration.left_sign = -1
        left_angle, right_angle = -left_angle, -right_angle
    calibration.left_lock_deg = round(left_angle, 1)
    calibration.right_lock_deg = round(-right_angle, 1)

    if right_angle > 0:
        warnings.append("左右两次往同一个方向打了。请按提示先向左、再向右。")
    else:
        if min(left_angle, -right_angle) < 180:
            warnings.append(
                f"左 {left_angle:.0f}°、右 {-right_angle:.0f}°，看起来没打满。"
                "一般车左右各能打四五百度。"
            )
        elif abs(left_angle + right_angle) > 0.3 * max(left_angle, -right_angle):
            warnings.append(f"左 {left_angle:.0f}°、右 {-right_angle:.0f}°，两边差得比较多。")
    if spread > CENTER_SPREAD_WARN_DEG:
        warnings.append(f"两次回正的位置差了 {spread:.0f}°，有一次没摆正。")
    if planarity > 0.05:
        warnings.append("转动时重力方向不在一个平面里，传感器可能没固定牢，或者转的时候车在动。")
    return calibration, warnings, round(spread, 1)


class CalibrationWizard:
    """校准向导的状态机。一行一行喂加速度，它自己判断每一步做完没有。

    顺序：左打满 → 回正 → 右打满 → 回正。不需要一开始先停稳等进度条——每一步
    都是"转过一大段、然后停住"，所以打开向导时手怎么放都没关系。判断只靠两件
    事：这一步转了多少（重力方向走过的路程），以及停住了没有。

    不需要界面也能跑，方便测试。
    """

    STEPS = ("left", "center", "right", "return", "done")
    PROMPTS = {
        "left": "向左打满，停住",
        "center": "回正，停住",
        "right": "向右打满，停住",
        "return": "再回正，停住",
        "done": "校准完成",
    }

    def __init__(self, interval_ms: float = DEFAULT_INTERVAL_MS) -> None:
        self.still_window = rows_for(STILL_S, interval_ms)
        self.hold_rows = rows_for(HOLD_CONFIRM_S, interval_ms)
        self.smooth_rows = rows_for(SMOOTH_S, interval_ms)
        self.samples: list[tuple[float, float, float]] = []
        self.step = "left"
        self.marks: dict[str, slice] = {}
        self.path_deg = 0.0             # 这一步重力方向走过的路程
        self.still_rows = 0
        self.result: SteeringCalibration | None = None
        self.warnings: list[str] = []
        self.center_spread: float | None = None
        self.off_center: float | None = None   # 第二次回正停住时离中间多远
        self._provisional: SteeringCalibration | None = None
        self._recent: deque[np.ndarray] = deque(maxlen=self.still_window)
        self._smooth: deque[np.ndarray] = deque(maxlen=self.smooth_rows)

    @property
    def step_number(self) -> int:
        return min(self.STEPS.index(self.step) + 1, 4)

    @property
    def hold_progress(self) -> float:
        if self.step == "done" or self.path_deg < MIN_TURN_PATH_DEG:
            return 0.0
        return min(1.0, self.still_rows / self.hold_rows)

    @property
    def turned_enough(self) -> bool:
        return self.path_deg >= MIN_TURN_PATH_DEG

    @property
    def no_signal(self) -> bool:
        """方向盘 IMU 没接或者没数据：读数全是 0。"""
        return len(self.samples) >= self.still_window and all(
            abs(x) + abs(y) + abs(z) < 1 for x, y, z in self.samples[-self.still_window:]
        )

    def feed(self, ax: float, ay: float, az: float) -> bool:
        """喂一行。这一行让向导进入了下一步就返回 True。"""
        if self.step == "done":
            return False
        self.samples.append((ax, ay, az))
        self._smooth.append(np.array((ax, ay, az), dtype=float))
        g = _unit(np.mean(self._smooth, axis=0))
        if self._recent:
            self.path_deg += float(_angle_between(g, self._recent[-1]))
        self._recent.append(g)

        full = len(self._recent) == self.still_window
        spread = float(np.max(_angle_between(np.array(self._recent), g))) if full else 99.0
        self.still_rows = self.still_rows + 1 if spread < STILL_MAX_DEG else 0

        if self.still_rows < self.hold_rows or not self.turned_enough:
            return False
        if self.step == "return" and not self._back_to_center():
            return False            # 停住了，但还没回到中间附近
        end = len(self.samples)
        self.marks[self.step] = slice(end - self.still_window, end)
        return self._advance()

    def _back_to_center(self) -> bool:
        """第二次回正：按第一次回正定出的零点，现在是不是在 ±30° 以内。"""
        if self._provisional is None:
            return True
        acc = np.array(self.samples[self.marks["center"].start:])
        path = np.degrees(np.unwrap(np.radians(
            self._provisional.wrapped_angles(_unit(_smooth(acc, self.smooth_rows)))
        )))
        window = self.still_window
        self.off_center = float(np.median(path[-window:]) - np.median(path[:window]))
        return abs(self.off_center) <= CENTER_TOLERANCE_DEG

    def _advance(self) -> bool:
        acc = np.array(self.samples)
        if self.step == "right":
            self._provisional, _, _ = fit_calibration(
                acc, self.marks["left"], [self.marks["center"]], self.marks["right"],
                self.smooth_rows,
            )
        if self.step == "return":
            self.result, self.warnings, self.center_spread = fit_calibration(
                acc, self.marks["left"], [self.marks["center"], self.marks["return"]],
                self.marks["right"], self.smooth_rows,
            )
        self.step = self.STEPS[self.STEPS.index(self.step) + 1]
        self.path_deg = 0.0
        self.still_rows = 0
        return True


class SteeringTracker:
    """界面上的实时方向盘读数：每来一行更新一次，不存整段历史。"""

    def __init__(
        self, calibration: SteeringCalibration, interval_ms: float = DEFAULT_INTERVAL_MS
    ) -> None:
        self.calibration = calibration
        # 界面连上之后才知道真实间隔，到时直接改这个属性。
        self.interval_ms = interval_ms
        self._smooth: deque[np.ndarray] = deque(maxlen=rows_for(SMOOTH_S, interval_ms))
        self._last_wrapped: float | None = None
        self._centered_rows = 0
        self.angle: float | None = None

    def update(self, ax: float, ay: float, az: float) -> float | None:
        if abs(ax) + abs(ay) + abs(az) < 1:
            return self.angle
        self._smooth.append(np.array((ax, ay, az), dtype=float))
        wrapped = float(self.calibration.wrapped_angles(_unit(np.mean(self._smooth, axis=0))))
        if self._last_wrapped is None:
            self.angle = wrapped
        else:
            self.angle += (wrapped - self._last_wrapped + 180) % 360 - 180
        self._last_wrapped = wrapped
        # 自动回正：读数在 0° 附近稳定够久，就把圈数归零。
        self._centered_rows = self._centered_rows + 1 if abs(wrapped) < CENTERED_DEG else 0
        if self._centered_rows >= rows_for(CENTERED_S, self.interval_ms):
            self.angle -= 360 * round(self.angle / 360)
        return self.angle


@dataclass(slots=True)
class SteeringEvent:
    first: int          # 数据行下标（从 0 开始）
    last: int
    peak_deg: float

    @property
    def direction(self) -> int:
        return 1 if self.peak_deg > 0 else -1


def detect_turns(angle: np.ndarray) -> list[SteeringEvent]:
    """找出转角超过 TURN_ON_DEG 的每一次转向，起止延伸到回落进 TURN_OFF_DEG 以内。"""
    events: list[SteeringEvent] = []
    big = np.abs(angle) > TURN_ON_DEG
    i, n = 0, len(angle)
    while i < n:
        if not big[i]:
            i += 1
            continue
        sign = np.sign(angle[i])
        j = i
        while j < n and big[j]:
            j += 1
        first, last = i, j - 1
        while first > 0 and np.sign(angle[first - 1]) == sign and abs(angle[first - 1]) > TURN_OFF_DEG:
            first -= 1
        while last < n - 1 and np.sign(angle[last + 1]) == sign and abs(angle[last + 1]) > TURN_OFF_DEG:
            last += 1
        segment = angle[first:last + 1]
        peak = float(segment[np.argmax(np.abs(segment))])
        if events and first <= events[-1].last:
            previous = events[-1]          # 和上一次连在一起了，并成一次
            previous.last = max(previous.last, last)
            if abs(peak) > abs(previous.peak_deg):
                previous.peak_deg = peak
        else:
            events.append(SteeringEvent(first, last, peak))
        i = max(j, last + 1)
    return events


@dataclass(slots=True)
class LabelCheck:
    label: str
    status: str
    first: int
    last: int
    new_first: int
    new_last: int
    peak_deg: float | None = None


@dataclass(slots=True)
class CalibrationReport:
    checks: list[LabelCheck]
    missed: list[SteeringEvent]
    report_path: Path

    @property
    def aligned(self) -> list[LabelCheck]:
        return [c for c in self.checks if c.status == "已对齐"]

    def summary(self, timestamps: list[int] | None = None) -> str:
        turns = [c for c in self.checks if c.label in TURN_DIRECTION]
        lines = [f"转弯类标注 {len(turns)} 段：已对齐 {len(self.aligned)} 段"]
        wrong = [c for c in turns if c.status.startswith("方向不符")]
        lost = [c for c in turns if c.status.startswith("附近没找到")]
        if wrong:
            lines.append(f"方向不符 {len(wrong)} 段（标的方向和方向盘打的方向相反，请核对）")
        if lost:
            lines.append(f"附近没找到方向盘动作 {len(lost)} 段")
        if self.missed:
            lines.append(f"另外有 {len(self.missed)} 次大转向没有标注，可能漏标")
        others = len(self.checks) - len(turns)
        if others:
            lines.append(f"变道、急刹等 {others} 段原样保留（这类用重力测不准）")
        return "\n".join(lines)


def _runs(values: list[str]) -> list[tuple[str, int, int]]:
    runs: list[tuple[str, int, int]] = []
    start = None
    for i, value in enumerate(values + [""]):
        if start is not None and value != values[start]:
            runs.append((values[start], start, i - 1))
            start = None
        if value and start is None:
            start = i
    return runs


def calibrate_labels(csv_path: Path, calibration: SteeringCalibration) -> CalibrationReport:
    """按方向盘的真实动作校准一次采集里的转弯标注。

    原始的 maneuver 列一个字都不改。CSV 末尾加两列：
      steering_deg         每一行的方向盘转角（左正右负）
      maneuver_calibrated  校准后的操作标签：转弯类对齐到方向盘动作的起止，
                           其余（变道、急刹……）和原来一样
    再存一份 *_标注校准.csv，逐段写明挪了多少、对不对得上。
    """
    with csv_path.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.reader(handle))
    header, body = rows[0], [r for r in rows[1:] if len(r) == len(rows[0])]
    for needed in ("timestamp(ms)", "wheel_ax", "wheel_ay", "wheel_az", "maneuver"):
        if needed not in header:
            raise ValueError(f"这次采集的 CSV 里没有 {needed} 列，没法校准。")
    column = {name: header.index(name) for name in header}
    acc = np.array([[float(r[column[k]]) for k in ("wheel_ax", "wheel_ay", "wheel_az")] for r in body])
    if np.mean(np.abs(acc).sum(axis=1) < 1) > 0.5:
        raise ValueError("这次采集方向盘 IMU 大部分读数是 0，没接上，没法校准。")
    timestamps = [int(r[column["timestamp(ms)"]]) for r in body]
    interval_ms = interval_from_timestamps(timestamps)
    angle = calibration.angles(acc, interval_ms)
    events = detect_turns(angle)

    manual = [r[column["maneuver"]] for r in body]
    calibrated = list(manual)
    window = rows_for(MATCH_WINDOW_S, interval_ms)
    used: set[int] = set()
    checks: list[LabelCheck] = []
    for label, first, last in _runs(manual):
        expect = TURN_DIRECTION.get(label)
        if expect is None:
            checks.append(LabelCheck(label, "原样保留", first, last, first, last))
            continue
        lo, hi = first - window, last + window
        candidates = [
            (min(e.last, hi) - max(e.first, lo), k, e)
            for k, e in enumerate(events)
            if e.last >= lo and e.first <= hi
        ]
        if not candidates:
            checks.append(LabelCheck(label, "附近没找到方向盘动作", first, last, first, last))
            continue
        _, k, event = max(candidates, key=lambda c: c[0])
        used.add(k)          # 不管方向对不对，这次转向都有人标过，不算漏标
        if event.direction != expect:
            checks.append(LabelCheck(
                label, f"方向不符：方向盘往{'左' if event.direction > 0 else '右'}打",
                first, last, first, last, event.peak_deg,
            ))
            continue
        for i in range(first, last + 1):
            if calibrated[i] == label:
                calibrated[i] = ""
        for i in range(event.first, event.last + 1):
            calibrated[i] = label
        checks.append(LabelCheck(label, "已对齐", first, last, event.first, event.last, event.peak_deg))

    missed = [e for k, e in enumerate(events) if k not in used and abs(e.peak_deg) >= MISSED_TURN_DEG]
    # 没对上的转弯，如果正好落在"已对齐"挪出来的位置上，也别算漏标。
    missed = [
        e for e in missed
        if not any(c.status == "已对齐" and c.new_first <= e.last and e.first <= c.new_last for c in checks)
    ]

    _write_calibrated_columns(csv_path, header, body, angle, calibrated)
    report_path = csv_path.with_name(csv_path.stem + REPORT_SUFFIX)
    _write_report(report_path, checks, missed, timestamps, body, column)
    return CalibrationReport(checks, missed, report_path)


def _write_calibrated_columns(csv_path, header, body, angle, calibrated) -> None:
    keep = [i for i, name in enumerate(header) if name not in CALIBRATED_COLUMNS]
    new_header = [header[i] for i in keep] + list(CALIBRATED_COLUMNS)
    temporary = csv_path.with_name(csv_path.name + ".tmp")
    with temporary.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(new_header)
        for row, value, label in zip(body, angle, calibrated):
            writer.writerow([row[i] for i in keep] + [f"{value:.1f}", label])
    temporary.replace(csv_path)


def _write_report(path, checks, missed, timestamps, body, column) -> None:
    when = lambda i: body[i][column["system_time"]] if "system_time" in column else ""
    shift = lambda a, b: f"{(timestamps[b] - timestamps[a]) / 1000:+.2f}"
    temporary = path.with_name(path.name + ".tmp")
    with temporary.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow([
            "label", "status", "clicked_start", "clicked_end",
            "calibrated_start", "calibrated_end", "start_shift_s", "end_shift_s",
            "peak_steering_deg", "clicked_rows", "calibrated_rows",
        ])
        for c in checks:
            writer.writerow([
                c.label, c.status, when(c.first), when(c.last),
                when(c.new_first), when(c.new_last),
                shift(c.first, c.new_first), shift(c.last, c.new_last),
                "" if c.peak_deg is None else f"{c.peak_deg:.0f}",
                f"{c.first + 1}-{c.last + 1}", f"{c.new_first + 1}-{c.new_last + 1}",
            ])
        for e in missed:
            writer.writerow([
                "左转？" if e.direction > 0 else "右转？", "可能漏标：这里打了方向但没有标注",
                "", "", when(e.first), when(e.last), "", "",
                f"{e.peak_deg:.0f}", "", f"{e.first + 1}-{e.last + 1}",
            ])
    temporary.replace(path)
