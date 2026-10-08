"""PPG 传感器：两种可选，在「固件烧录」页里选，选哪种就烧哪一套从机固件。

  pulse     Pulse Sensor Amped：模拟输出，接 GPIO35，ESP32 的 12 位 ADC 读，0–4095。
            隔直之后放大三百多倍、没有环境光抵消，白天、手指一松就容易饱和；
            饱和时贴着 0，或者顶在 3300 多（运放输出到不了 ADC 满量程）。
  max30102  MAX30102：I²C 数字传感器，接 GPIO21/22。片上环境光抵消、18 位 ADC。
            从机发的是红外（IR）那一路的原始值，0–262143，直流在几万上下，
            脉搏只是上面百分之一左右的起伏。

两种用同一种数据包、同一列：CSV 的 finger / wrist / other 列，Pulse Sensor 时
是 ADC 值，MAX30102 时是红外原始值。区分靠从机在 flags 里置的
FLAG_SENSOR_MAX30102——Master 原样转进 @STATUS，界面就知道每一路是哪种，三路
混着用也认得出来。旧的 16 列兼容模式没有 @STATUS，就看读数：超过 4095 的只可能
是 MAX30102。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Sequence

import numpy as np

from .protocol import FLAG_SENSOR_MAX30102
from .timing import DEFAULT_INTERVAL_MS, rows_for

PULSE = "pulse"
MAX30102 = "max30102"
PPG_CHANNELS = ("finger", "wrist", "other")


@dataclass(frozen=True, slots=True)
class PPGSensor:
    key: str
    name: str            # 界面上的名字
    wiring: str          # 一句话接法
    low_rail: int        # ≤ 它算贴底
    high_rail: int       # ≥ 它算到顶


SENSORS = {
    PULSE: PPGSensor(PULSE, "Pulse Sensor Amped（模拟）", "信号 → GPIO35", 5, 3250),
    # 18 位满量程 262143；贴底在这种传感器上不是饱和而是读不到（没接、芯片没起来），
    # 那种情况固件会清掉 PPG_OK，由状态位报，不在这里算。
    MAX30102: PPGSensor(MAX30102, "MAX30102（I²C 数字）", "SDA → GPIO21，SCL → GPIO22", -1, 260000),
}
ANALOG_FULL_SCALE = 4095


def sensor_from_flags(flags: int | None) -> str | None:
    """@STATUS 里这一路的 flags → 传感器。没收到过（None）就不知道。"""
    if flags is None:
        return None
    return MAX30102 if flags & FLAG_SENSOR_MAX30102 else PULSE


def sensor_from_values(values: Iterable[int]) -> str | None:
    """看读数猜：12 位 ADC 不可能超过 4095，超过的一定是 MAX30102；没超过就说不准。"""
    return MAX30102 if any(v > ANALOG_FULL_SCALE for v in values) else None


def all_pinned(sensor: str, values: Sequence[int]) -> bool:
    """一段读数是不是全都贴在量程边上（用来报"PPG 达到量程边界"）。"""
    spec = SENSORS[sensor]
    return bool(values) and (
        all(v <= spec.low_rail for v in values) or all(v >= spec.high_rail for v in values)
    )


# MAX30102 的读数直流在几万、脉搏只有几百，原样画在 0–4095 的图上根本看不见。
# 所以显示时减掉 1.5 秒的滑动平均（去直流、也去掉按压造成的慢漂移），再挪到图
# 中间。只改显示和相关系数，CSV 里存的永远是原始值。
DISPLAY_CENTER = 2048
DETREND_S = 1.5              # 比一拍长，滤不掉脉搏（48 ms 一行时是 31 个点）


def detrend(
    values: Sequence[float] | np.ndarray, interval_ms: float = DEFAULT_INTERVAL_MS
) -> np.ndarray:
    x = np.asarray(values, dtype=float)
    if x.size == 0:
        return x
    k = min(rows_for(DETREND_S, interval_ms), x.size)
    if x.size < 2:
        return x - x
    # 两头按"奇对称"延长：线性漂移会顺着延长出去，窗口边上也减得干净。按端点
    # 值平铺的话，一边漂一边补平，漂移在两头又冒出来。
    padded = np.pad(x, (k // 2, k - 1 - k // 2), mode="reflect", reflect_type="odd")
    baseline = np.convolve(padded, np.ones(k) / k, mode="valid")
    return x - baseline


def display_values(
    sensor: str, values: Sequence[float] | np.ndarray, interval_ms: float = DEFAULT_INTERVAL_MS
) -> np.ndarray:
    """画到波形图上的值。Pulse Sensor 原样；MAX30102 去直流后挪到图中间。"""
    x = np.asarray(values, dtype=float)
    if sensor != MAX30102:
        return x
    return DISPLAY_CENTER + detrend(x, interval_ms)


def comparable(
    sensor: str, values: Sequence[float] | np.ndarray, interval_ms: float = DEFAULT_INTERVAL_MS
) -> np.ndarray:
    """算相关系数用的值：MAX30102 先去直流，否则几秒里的直流漂移会盖过脉搏。"""
    x = np.asarray(values, dtype=float)
    return detrend(x, interval_ms) if sensor == MAX30102 else x
