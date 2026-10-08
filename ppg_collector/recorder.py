from __future__ import annotations

import csv
import json
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import re
import shutil
from typing import TextIO

import matplotlib
from matplotlib.animation import FFMpegWriter
from matplotlib.figure import Figure

from .protocol import DEVICE_IDS, CSV_COLUMNS, DataSample, csv_columns_for_devices

# Homebrew and MacPorts put ffmpeg outside the PATH that LaunchServices hands a
# double-clicked app (/usr/bin:/bin:/usr/sbin:/sbin). matplotlib then silently
# fails to start the writer and you find out you have no video only afterwards.
FFMPEG_SEARCH_PATHS = (
    "/opt/homebrew/bin/ffmpeg",      # Apple silicon Homebrew
    "/usr/local/bin/ffmpeg",         # Intel Homebrew
    "/opt/local/bin/ffmpeg",         # MacPorts
    "/usr/bin/ffmpeg",
)


def find_ffmpeg() -> str | None:
    """Locate ffmpeg without relying on the inherited PATH."""
    found = shutil.which("ffmpeg")
    if found:
        return found
    for candidate in FFMPEG_SEARCH_PATHS:
        if Path(candidate).is_file():
            return candidate
    return None


def configure_ffmpeg() -> str | None:
    """Point matplotlib at ffmpeg. Call once at startup; returns the path."""
    path = find_ffmpeg()
    if path:
        matplotlib.rcParams["animation.ffmpeg_path"] = path
    return path


@dataclass(frozen=True, slots=True)
class RecordingResult:
    csv_path: Path | None
    video_path: Path | None
    row_count: int
    csv_columns: tuple[str, ...]


def safe_prefix(prefix: str) -> str:
    cleaned = re.sub(r"[^\w\-\u4e00-\u9fff]+", "_", prefix.strip(), flags=re.UNICODE)
    return cleaned.strip("_") or "ppg_imu_data"


class SessionRecorder:
    def __init__(self) -> None:
        self.csv_path: Path | None = None
        self.session_directory: Path | None = None
        self.metadata: dict = {}
        self.driver_name: str = ""
        self.other_name: str = ""
        self.video_path: Path | None = None
        self._file: TextIO | None = None
        self._writer: csv.writer | None = None
        self._video_writer: FFMpegWriter | None = None
        self.row_count = 0
        self.video_error: str | None = None
        self.selected_devices: tuple[str, ...] = DEVICE_IDS
        self.csv_columns: tuple[str, ...] = CSV_COLUMNS

    @property
    def active(self) -> bool:
        return self._file is not None

    @property
    def video_active(self) -> bool:
        return self._video_writer is not None

    def start(
        self,
        output_directory: Path,
        prefix: str,
        record_video: bool,
        figure: Figure | None = None,
        selected_devices: tuple[str, ...] | list[str] | None = None,
        metadata: dict | None = None,
    ) -> None:
        if self.active:
            raise RuntimeError("已有采集任务正在进行")

        output_directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        base_name = f"{safe_prefix(prefix)}_{stamp}"
        # One folder per session, so the CSV, the plot video and anything you
        # add later (dashcam footage, notes) stay together instead of piling up
        # in a single flat directory.
        session_directory = output_directory / base_name
        session_directory.mkdir(parents=True, exist_ok=True)
        self.session_directory = session_directory
        self.csv_path = session_directory / f"{base_name}.csv"
        # Same stem as the CSV so a session's files sort next to each other.
        self.video_path = (
            session_directory / f"{base_name}.mp4"
            if record_video
            else None
        )
        self.row_count = 0
        self.first_timestamp_ms: int | None = None
        self.last_timestamp_ms: int | None = None
        self.video_error = None
        self.selected_devices = tuple(
            DEVICE_IDS if selected_devices is None else selected_devices
        )
        self.csv_columns = csv_columns_for_devices(self.selected_devices)

        # Who took part and any note. Kept both in session.json and as CSV
        # columns on every row, so a CSV shared on its own still says whose
        # drive it was.
        meta = metadata or {}
        self.driver_name = str(meta.get("driver", "") or "")
        self.other_name = str(meta.get("other", "") or "")
        self.metadata = {
            "session": base_name,
            "started_at": datetime.now().isoformat(timespec="seconds"),
            "devices": list(self.selected_devices),
            "csv_columns": list(self.csv_columns),
            **(metadata or {}),
        }
        self._write_metadata()

        self._file = self.csv_path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.csv_columns)
        self._file.flush()

        if record_video and figure is not None and self.video_path is not None:
            try:
                writer = FFMpegWriter(
                    fps=20,
                    metadata={"title": "PPG IMU Plot Recording"},
                )
                writer.setup(figure, str(self.video_path), dpi=120)
                self._video_writer = writer
            except Exception as exc:  # FFmpeg availability varies by machine.
                self._video_writer = None
                self.video_error = str(exc)


    def _write_metadata(self) -> None:
        if self.session_directory is None:
            return
        try:
            (self.session_directory / "session.json").write_text(
                json.dumps(self.metadata, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
        except OSError:
            pass

    def update_metadata(self, **fields) -> None:
        """停止之后再往 session.json 里补东西（比如标注概要）。"""
        if self.session_directory is None or not self.session_directory.is_dir():
            return
        self.metadata.update(fields)
        self._write_metadata()

    def write_sample(self, sample: DataSample, labels: tuple[str, ...] = ("", "")) -> None:
        if self._writer is None or self._file is None:
            return
        self._writer.writerow(
            sample.csv_row_for_devices(
                self.selected_devices, self.driver_name, self.other_name, labels
            )
        )
        self.row_count += 1
        if self.first_timestamp_ms is None:
            self.first_timestamp_ms = sample.timestamp_ms
        self.last_timestamp_ms = sample.timestamp_ms
        # The original collector flushes every row. At about 20 Hz this is
        # inexpensive and minimizes data loss after a cable disconnect.
        self._file.flush()

    def grab_video_frame(self) -> None:
        if self._video_writer is not None:
            self._video_writer.grab_frame()

    def stop(self) -> RecordingResult:
        video_writer = self._video_writer
        self._video_writer = None
        if video_writer is not None:
            try:
                video_writer.finish()
            except Exception as exc:
                self.video_error = str(exc)

        if self._file is not None:
            self._file.flush()
            self._file.close()
        if self.row_count == 0 and self.csv_path is not None:
            try:
                self.csv_path.unlink()
            except OSError:
                pass
            # Drop the session folder too, but only if nothing else landed in it.
            directory = getattr(self, "session_directory", None)
            if directory is not None:
                # The metadata was written at start, so remove it as well or the
                # folder would never be empty.
                try:
                    (directory / "session.json").unlink()
                except OSError:
                    pass
                try:
                    next(directory.iterdir())
                except StopIteration:
                    directory.rmdir()
                except OSError:
                    pass
        self._file = None
        self._writer = None
        if self.row_count and self.session_directory is not None:
            self.metadata["ended_at"] = datetime.now().isoformat(timespec="seconds")
            self.metadata["rows"] = self.row_count
            # 时长和采样间隔都按 Master 的时间戳算：采样间隔是烧录时定的，不一定是 48 ms。
            span_ms = (self.last_timestamp_ms or 0) - (self.first_timestamp_ms or 0)
            self.metadata["duration_seconds"] = round(span_ms / 1000, 1)
            if self.row_count > 1 and span_ms > 0:
                self.metadata["sample_interval_ms"] = round(span_ms / (self.row_count - 1), 2)
            self._write_metadata()

        result = RecordingResult(
            self.csv_path,
            self.video_path,
            self.row_count,
            self.csv_columns,
        )
        return result
