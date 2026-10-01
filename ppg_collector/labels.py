"""实时标注：采集时副驾点按钮，把驾驶环境和驾驶操作直接写进 CSV。

两条轨道，各自同一时刻只有一个标签，彼此互不影响（多弯的路上左转是常态）：

  environment  颠簸 / 多弯 / 拥堵 / 平直路
               点一下切换，一直持续到点别的。点已选中的那个不会把它清掉——
               手一抖把环境清空，比多点一次更难察觉。
  maneuver     左转 / 右转 / 掉头 …
               点一下开始，再点同一个结束；点别的直接切换过去。持续多久由人
               决定，不预设秒数。只有超过 MANEUVER_TIMEOUT_S 还没结束才自动
               收掉——那几乎一定是忘了点结束，标成"超时"留待核对。

标签跟着数据行走：每写一行 CSV，就把这一刻两条轨道上的标签一起写进去，时间
段也按行来切。所以 *_标注.csv 里的每一段和 CSV 里的行严丝合缝。时间基准是
Master 的 timestamp(ms)，和 PPG 同一个时钟，不存在事后对视频时的漂移。

撤销：每次点击前存一份快照，撤销就恢复快照。撤销之前那几秒已经按错误标签写
进 CSV 的行，停止采集时按最终的时间段把标签列重写一遍。
"""

from __future__ import annotations

import copy
import csv
from dataclasses import dataclass, field
from pathlib import Path
import re

from .protocol import LABEL_COLUMNS

ENVIRONMENT, MANEUVER = LABEL_COLUMNS
GROUP_NAMES = {ENVIRONMENT: "环境", MANEUVER: "操作"}

# 描述的是路况而不是路的类型：路况才是会影响驾驶者生理状态的东西，也是传感器
# 有可能测出来的（颠簸看加速度的抖动，多弯看方向盘）。城区、高速这类分法，
# IMU 基本分辨不出。
# 同一时刻只能标一个，几种同时出现时的优先级见 README「实时标注」。
DEFAULT_ENVIRONMENT_LABELS = ("颠簸", "多弯", "拥堵", "平直路")
# 手离开方向盘：手腕那路 PPG 这时最容易出运动伪影，标出来才能单独看这几段。
DEFAULT_MANEUVER_LABELS = (
    "左转", "右转", "掉头", "左变道", "右变道", "急刹", "急加速", "手离开方向盘",
)

# 正常的转弯、变道、掉头都用不了这么久；超过了基本是忘了点结束。
MANEUVER_TIMEOUT_S = 30.0
UNDO_DEPTH = 50

# 会话文件夹里的时间段表。它也是 .csv，扫描历史采集时要认得它，别当成一次采集。
LABELS_SUFFIX = "_标注.csv"
LABEL_FILE_COLUMNS = (
    "group", "label", "start_time", "end_time", "seconds",
    "start_ms", "end_ms", "start_row", "end_row", "note",
)
TIMED_OUT_NOTE = "超时自动结束"


@dataclass(slots=True)
class Segment:
    """一段连续带同一个标签的数据行。行号从 1 开始，与 CSV 数据行一一对应。"""

    group: str
    label: str
    first_row: int
    last_row: int
    first_ms: int
    last_ms: int
    first_time: str
    last_time: str
    timed_out: bool = False

    @property
    def seconds(self) -> float:
        return max(0, self.last_ms - self.first_ms) / 1000


@dataclass(slots=True)
class Track:
    """一条轨道：同一时刻最多一个标签。"""

    group: str
    toggle: bool                       # True：再点一次结束（操作）；False：只能切换（环境）
    current: str | None = None
    since: float | None = None         # 点下去的 monotonic 时刻，界面计时和超时用
    segments: list[Segment] = field(default_factory=list)
    open: Segment | None = None

    def press(self, label: str, now: float) -> str | None:
        """处理一次点击，返回给撤销按钮看的描述；状态没变就返回 None。"""
        if label == self.current:
            if not self.toggle:
                return None
            self.current, self.since = None, None
            return f"结束 {label}"
        self.current, self.since = label, now
        return f"{'开始' if self.toggle else '切到'} {label}"

    def expire(self, now: float, limit: float) -> str | None:
        """操作持续太久就自动结束，返回被结束的标签。"""
        if not self.toggle or self.current is None or self.since is None:
            return None
        if now - self.since < limit:
            return None
        label = self.current
        self.current, self.since = None, None
        if self.open is not None and self.open.label == label:
            self.open.timed_out = True
        return label

    def on_row(self, row: int, ms: int, when: str) -> str:
        """写一行数据时调用，返回这一行该写的标签，并顺手切分时间段。"""
        label = self.current or ""
        if self.open is not None and self.open.label != label:
            self.segments.append(self.open)
            self.open = None
        if label and self.open is None:
            self.open = Segment(self.group, label, row, row, ms, ms, when, when)
        elif self.open is not None:
            self.open.last_row, self.open.last_ms, self.open.last_time = row, ms, when
        return label

    def close(self) -> None:
        if self.open is not None:
            self.segments.append(self.open)
            self.open = None
        self.current, self.since = None, None

    def all_segments(self) -> list[Segment]:
        return self.segments + ([self.open] if self.open is not None else [])


class SessionLabels:
    """一次采集的全部标注。"""

    def __init__(self) -> None:
        self.tracks: dict[str, Track] = {
            ENVIRONMENT: Track(ENVIRONMENT, toggle=False),
            MANEUVER: Track(MANEUVER, toggle=True),
        }
        self._undo: list[tuple[dict[str, Track], str]] = []
        # 撤销过的话，CSV 里有些行是按撤销前的标签写的，停止时要重写。
        self.needs_rewrite = False

    def press(self, group: str, label: str, now: float) -> str | None:
        before = copy.deepcopy(self.tracks)
        description = self.tracks[group].press(label, now)
        if description is None:
            return None
        self._undo.append((before, description))
        del self._undo[:-UNDO_DEPTH]
        return description

    @property
    def undo_hint(self) -> str | None:
        return self._undo[-1][1] if self._undo else None

    def undo(self) -> str | None:
        if not self._undo:
            return None
        self.tracks, description = self._undo.pop()
        self.needs_rewrite = True
        return description

    def expire(self, now: float, limit: float = MANEUVER_TIMEOUT_S) -> list[str]:
        expired = []
        for track in self.tracks.values():
            label = track.expire(now, limit)
            if label is not None:
                expired.append(label)
        return expired

    def on_row(self, row: int, ms: int, when: str) -> tuple[str, ...]:
        return tuple(self.tracks[group].on_row(row, ms, when) for group in LABEL_COLUMNS)

    def finish(self) -> None:
        for track in self.tracks.values():
            track.close()

    def segments(self) -> list[Segment]:
        found = [s for group in LABEL_COLUMNS for s in self.tracks[group].all_segments()]
        found.sort(key=lambda s: (s.first_row, LABEL_COLUMNS.index(s.group)))
        return found


def parse_label_list(text: str) -> list[str]:
    """设置页里一行写多个标签：顿号、逗号、空格都能当分隔符，重复的去掉。"""
    labels: list[str] = []
    for part in re.split(r"[、,，;；\s]+", text):
        part = part.strip()
        if part and part not in labels:
            labels.append(part)
    return labels


def rewrite_label_columns(csv_path: Path, segments: list[Segment]) -> int:
    """按最终的时间段重写 CSV 里的标签列，返回改动的行数。"""
    with csv_path.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.reader(handle))
    if not rows:
        return 0
    header, body = rows[0], rows[1:]
    index = {group: header.index(group) for group in LABEL_COLUMNS if group in header}
    if not index:
        return 0

    wanted = [dict.fromkeys(index, "") for _ in body]
    for segment in segments:
        if segment.group not in index:
            continue
        for row in range(max(1, segment.first_row), min(len(body), segment.last_row) + 1):
            wanted[row - 1][segment.group] = segment.label

    changed = 0
    for row, want in zip(body, wanted):
        if len(row) != len(header):
            continue
        before = [row[i] for i in index.values()]
        for group, position in index.items():
            row[position] = want[group]
        if before != [row[i] for i in index.values()]:
            changed += 1

    if changed:
        # 先写临时文件再替换：CSV 是原始数据，写到一半断电也不能把它弄坏。
        temporary = csv_path.with_name(csv_path.name + ".tmp")
        with temporary.open("w", newline="", encoding="utf-8") as handle:
            csv.writer(handle).writerows([header] + body)
        temporary.replace(csv_path)
    return changed


def labels_path_for(csv_path: Path) -> Path:
    return csv_path.with_name(csv_path.stem + LABELS_SUFFIX)


def write_labels_file(path: Path, segments: list[Segment]) -> None:
    """每一行是一个时间段：从哪到哪、是什么。给人核对用。"""
    temporary = path.with_name(path.name + ".tmp")
    with temporary.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(LABEL_FILE_COLUMNS)
        for s in segments:
            writer.writerow([
                s.group, s.label, s.first_time, s.last_time, f"{s.seconds:.2f}",
                s.first_ms, s.last_ms, s.first_row, s.last_row,
                TIMED_OUT_NOTE if s.timed_out else "",
            ])
    temporary.replace(path)


def summarize(segments: list[Segment]) -> dict:
    """写进 session.json 的概要：每个标签几段、共多少秒。"""
    summary: dict = {group: {} for group in LABEL_COLUMNS}
    for s in segments:
        entry = summary[s.group].setdefault(s.label, {"segments": 0, "seconds": 0.0})
        entry["segments"] += 1
        entry["seconds"] = round(entry["seconds"] + s.seconds, 1)
    summary["timed_out"] = sum(1 for s in segments if s.timed_out)
    return summary
