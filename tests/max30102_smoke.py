"""MAX30102 的端到端自检：不接硬件，把一段 18 位红外读数当作 Master 输出回放进界面。

查这几件事：
  1. 烧录页选 MAX30102：Finger / Wrist / Other 换成 MAX30102 版固件，Master、Wheel 不变；
     改采样间隔、无线速率，烧录时写进固件
  2. 回放的读数超过 4095，界面自己认出这三路是 MAX30102（回放没有 @STATUS）
  3. 波形图把十几万的读数去直流画在 0–4095 中间；同一个脉搏的两路相关系数要高
  4. 在线检测不把十几万的正常读数当成饱和
  5. 录一小段：CSV 存原始值，session.json 记下传感器；重建录屏也能画
回放的数据按 96 ms 一行（像是烧成了 96 ms），顺带检查按秒算的窗口跟着实际间隔走。

需要有显示器。跑法：

    PYTHONPATH=. python3 tests/max30102_smoke.py

注意：烧录页切传感器会写设置文件，这里拦掉了，不会碰你真实的设置。
"""

from __future__ import annotations

import csv
import json
import math
import os
from pathlib import Path
import shutil
import tempfile
import tkinter as tk

import numpy as np

PROJECT_DIRECTORY = Path(__file__).resolve().parents[1]
os.environ.setdefault("MPLCONFIGDIR", str(PROJECT_DIRECTORY / ".matplotlib_cache"))

from ppg_collector import app as app_module  # noqa: E402
from ppg_collector.app import PPGCollectorApp  # noqa: E402
from ppg_collector.protocol import DATA_COLUMNS  # noqa: E402
from ppg_collector.rebuild import rebuild_session  # noqa: E402
from ppg_collector.settings import AppSettings  # noqa: E402
from ppg_collector.labels import MANEUVER  # noqa: E402
from ppg_collector.sensors import MAX30102, PULSE, SENSORS  # noqa: E402
from ppg_collector.timing import describe_interval  # noqa: E402

INTERVAL_MS = 96
RATE = 1000 / INTERVAL_MS


def write_source(path: Path) -> None:
    """三路 MAX30102 红外读数：直流各不相同、各自慢慢漂，脉搏是同一个人的。"""
    rng = np.random.default_rng(3)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(DATA_COLUMNS)
        for i in range(1200):
            t = i / RATE
            beat = math.sin(2 * math.pi * 1.2 * t)
            finger = 90000 + 1500 * math.sin(t / 7) + 400 * beat + rng.normal(0, 15)
            wrist = 40000 - 600 * math.sin(t / 5) + 90 * beat + rng.normal(0, 8)
            other = 60000 + 200 * math.sin(2 * math.pi * 1.45 * t) + rng.normal(0, 10)
            imu = [int(1000 * math.sin(t + axis)) for axis in range(6)]
            writer.writerow([i * INTERVAL_MS, int(finger), int(wrist), int(other), *imu, *imu])


def check_firmware_selection(app: PPGCollectorApp) -> None:
    assert app.firmware_manager.ppg_sensor == PULSE
    app.firmware_sensor_var.set(SENSORS[MAX30102].name)
    app._on_firmware_sensor_selected()
    folders = {t: app.firmware_manager.sketch_path(t).parent.name
               for t in ("master", "finger", "wrist", "other", "wheel")}
    assert folders == {
        "master": "01-master-monitor", "finger": "02-finger-max30102",
        "wrist": "03-wrist-max30102", "other": "04-other-max30102", "wheel": "05-wheel-monitor",
    }, folders
    assert "MAX30102" in app.firmware_tree.set("finger", "device")
    assert "MAX30102" not in app.firmware_tree.set("master", "device")
    assert "GPIO21" in app.firmware_sensor_hint_var.get()
    assert app.settings.ppg_sensor == MAX30102
    # 采样间隔、无线速率：烧录时写进固件，确认框里写明。
    app.firmware_interval_var.set(describe_interval(32))
    app.firmware_rate_var.set(app._rate_text(6))
    app._on_firmware_timing_selected()
    manager = app.firmware_manager
    assert (manager.sample_interval_ms, manager.espnow_rate_mbps) == (32, 6)
    assert "#define ESPNOW_RATE_MBPS 6" in manager.prepared_source("finger", "12:34:56:78:9A:BC")
    assert "SAMPLE_INTERVAL_MS = 32;" in manager.prepared_source("master")
    assert "30 ms" in app._timing_line("finger") and "6 Mbps" in app._timing_line("finger")
    # 切回去：恢复原样。
    app.firmware_interval_var.set(describe_interval(48))
    app.firmware_rate_var.set(app._rate_text(1))
    app._on_firmware_timing_selected()
    app.firmware_sensor_var.set(SENSORS[PULSE].name)
    app._on_firmware_sensor_selected()
    assert app.firmware_manager.sketch_path("finger").parent.name == "02-finger-monitor"
    assert (manager.sample_interval_ms, manager.espnow_rate_mbps) == (48, 1)


def check_display(app: PPGCollectorApp, summary: dict) -> None:
    assert app.ppg_sensors == {"finger": MAX30102, "wrist": MAX30102, "other": MAX30102}, app.ppg_sensors
    assert "MAX30102" in app.ppg_axis.get_ylabel(), app.ppg_axis.get_ylabel()
    for key, line in app.plot_lines.items():
        shown = np.asarray(line.get_ydata(), dtype=float)
        shown = shown[np.isfinite(shown)]
        assert shown.size > 50, key
        assert np.all((shown > 0) & (shown < 4095)), f"{key} 画出图外了：{shown.min():.0f}～{shown.max():.0f}"
        assert abs(np.median(shown) - 2048) < 100, f"{key} 没有挪到图中间：{np.median(shown):.0f}"
    fw = float(app.corr_fw_var.get())
    assert fw > 0.8, f"同一个脉搏的指端↔手腕相关只有 {fw}"
    for key in ("finger", "wrist", "other"):
        text = app.monitor.nodes[key].sensor_text
        assert "量程" not in text, f"{key} 的正常读数被当成饱和：{text}"
    summary["corr"] = fw


def record(app: PPGCollectorApp, workspace: Path) -> None:
    app.output_var.set(str(workspace / "out"))
    app.video_var.set(False)
    app.driver_var.set("张三")
    for variable in app.device_selection_vars.values():
        variable.set(True)
    app._update_device_selection_summary()
    app._start_recording()
    assert app.recorder.active
    # 96 ms 一行：操作前后补半秒是 5 行，不是 48 ms 时的 10 行。
    assert app._row_interval_ms() == INTERVAL_MS, app._row_interval_ms()
    assert app.session_labels.tracks[MANEUVER].pad_rows == 5


def finish(app: PPGCollectorApp, summary: dict) -> None:
    app._stop_recording()
    csv_path = app.recorder.csv_path
    with csv_path.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) > 20, len(rows)
    assert all(int(r["finger"]) > 4095 for r in rows), "CSV 里存的不是原始值"
    meta = json.loads((csv_path.parent / "session.json").read_text(encoding="utf-8"))
    assert meta["ppg_sensors"] == {"finger": MAX30102, "wrist": MAX30102, "other": MAX30102}, meta
    assert meta["sample_interval_ms"] == INTERVAL_MS, meta.get("sample_interval_ms")
    if shutil.which("ffmpeg") or Path("/opt/homebrew/bin/ffmpeg").is_file():
        result = rebuild_session(csv_path, workers=1)
        assert result.video_path.is_file() and result.video_path.stat().st_size > 1000
        summary["rebuild"] = f"{result.video_path.stat().st_size / 1024:.0f} KB"
    else:
        summary["rebuild"] = "跳过（本机没有 ffmpeg）"
    summary["rows"] = len(rows)


def main() -> None:
    # 从默认设置起步，不受你自己在烧录页里选过什么影响；也不往真实设置里写。
    app_module.load_settings = lambda *args, **kwargs: AppSettings()
    app_module.save_settings = lambda *args, **kwargs: None
    root = tk.Tk()
    app = PPGCollectorApp(root)
    app_module.messagebox.askyesno = lambda *args, **kwargs: True
    workspace = Path(tempfile.mkdtemp(prefix="ppg_max30102_"))
    source = workspace / "replay.csv"
    write_source(source)
    failures: list[BaseException] = []
    summary: dict = {}

    steps = [
        (200, lambda: check_firmware_selection(app)),
        (0, lambda: app._start_replay(str(source), speed=6.0)),
        (3500, lambda: check_display(app, summary)),
        (0, lambda: record(app, workspace)),
        (1500, lambda: finish(app, summary)),
    ]

    def shutdown() -> None:
        if app.worker is not None:
            app.worker.stop()
            app.worker = None
        root.quit()

    def advance(index: int) -> None:
        if index >= len(steps):
            shutdown()
            return
        delay, action = steps[index]

        def fire() -> None:
            try:
                action()
            except BaseException as exc:
                failures.append(exc)
                shutdown()
                return
            advance(index + 1)

        root.after(delay, fire)

    advance(0)
    root.after(120_000, lambda: (failures.append(TimeoutError("自检超时")), shutdown()))
    root.mainloop()
    root.destroy()
    shutil.rmtree(workspace, ignore_errors=True)
    if failures:
        raise failures[0]
    print(
        f"MAX30102 自检通过：三路都认成 MAX30102，指端↔手腕相关 {summary['corr']:.2f}，"
        f"写入 {summary['rows']} 行原始值，重建录屏 {summary['rebuild']}"
    )


if __name__ == "__main__":
    main()
