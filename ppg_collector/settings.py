from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
from pathlib import Path

from .labels import DEFAULT_ENVIRONMENT_LABELS, DEFAULT_MANEUVER_LABELS


@dataclass(slots=True)
class AppSettings:
    output_directory: str = str(Path.home() / "Documents" / "PPG Data")
    filename_prefix: str = "ppg_imu_data"
    driver_name: str = ""
    other_name: str = ""
    baud_rate: int = 115200
    record_video: bool = True
    offline_ms: int = 2000
    delayed_ms: int = 800
    flat_seconds: float = 2.0
    alert_sound: bool = True
    alert_confirm_seconds: float = 1.5
    preferred_port: str = ""
    selected_devices: list[str] = field(
        default_factory=lambda: ["finger", "wrist", "other", "wheel"]
    )
    master_mac: str = ""
    firmware_fqbn: str = "自动识别（稳定优先）"
    environment_labels: list[str] = field(
        default_factory=lambda: list(DEFAULT_ENVIRONMENT_LABELS)
    )
    maneuver_labels: list[str] = field(
        default_factory=lambda: list(DEFAULT_MANEUVER_LABELS)
    )
    # 方向盘校准：装一次板子校一次，同一天的几趟采集共用。
    steering_calibration: dict | None = None
    # 烧录页里选的 PPG 传感器（"pulse" / "max30102"），决定 Finger / Wrist / Other
    # 烧哪一套固件。界面显示按从机实际报上来的为准，见 sensors.py。
    ppg_sensor: str = "pulse"
    # 烧录时写进固件：Master 多久输出一行（ms），从机用多快的无线速率（Mbps）。
    # 要改就重烧。
    sample_interval_ms: int = 48
    espnow_rate_mbps: int = 1


def settings_path() -> Path:
    return Path.home() / ".ppg_collector_gui" / "settings.json"


def load_settings(path: Path | None = None) -> AppSettings:
    target = path or settings_path()
    try:
        raw = json.loads(target.read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError):
        return AppSettings()

    defaults = asdict(AppSettings())
    values = {key: raw.get(key, default) for key, default in defaults.items()}
    try:
        return AppSettings(**values)
    except TypeError:
        return AppSettings()


def save_settings(settings: AppSettings, path: Path | None = None) -> None:
    target = path or settings_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(".tmp")
    temporary.write_text(
        json.dumps(asdict(settings), ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    temporary.replace(target)
