"""环境光的端到端自检：不接硬件，在真实界面上走一遍。

回放一段合成数据，指端那一路按剧本走：握着 → 抬手（冲到顶再慢慢回中间）→
放回去 → …… 自检像人一样跟着做：
  1. 打开「环境光校准」，读数还握着时点「开始」，半秒后数据里手指离开，
     8 秒后放回去：向导应该自己走完，量出抬手跳变、没盖住、握着三样
  2. 保存，开始采集；开车中手离开方向盘，晚 1 秒点「手离开方向盘」，
     手放回去后晚 1 秒再点一次
停止后应该有 *_环境光.csv（开车前校准 + 这一段），session.json 里有校准和
各路 PPG 的饱和占比。

需要有显示器。跑法：

    PYTHONPATH=. python3 tests/ambient_smoke.py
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
from ppg_collector.ambient import AMBIENT_SUFFIX, CALIBRATION_SOURCE, HANDS_OFF_LABEL  # noqa: E402
from ppg_collector.app import PPGCollectorApp  # noqa: E402
from ppg_collector.protocol import DATA_COLUMNS  # noqa: E402

RATE = 1000 / 48
# 回放里的行号（第几个样本）。
CALIBRATION_LIFT = 260
CALIBRATION_BACK = CALIBRATION_LIFT + 170
RECORD_AT = 620
DRIVE_LIFT = 900
DRIVE_BACK = 1100
STOP_AT = 1300
TOTAL = 1400


def finger_at(i: int, rng: np.random.Generator) -> int:
    pulse = 1900 + 350 * math.sin(2 * math.pi * 1.2 * i / RATE)
    for lift, back in ((CALIBRATION_LIFT, CALIBRATION_BACK), (DRIVE_LIFT, DRIVE_BACK)):
        if lift <= i < back:
            # 没盖住：进光量突变，冲到顶部平台贴一会儿，再慢慢回到中间。
            return int(min(3390, 1900 + 6000 * math.exp(-(i - lift) / RATE / 0.5)) + rng.normal(0, 15))
        if back <= i < back + int(1.5 * RATE):
            # 放回去：往反方向跳一下。
            return int(max(0, pulse - 5000 * math.exp(-(i - back) / RATE / 0.4)))
    return int(pulse + rng.normal(0, 15))


def write_source(path: Path) -> None:
    rng = np.random.default_rng(5)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(DATA_COLUMNS)
        for i in range(TOTAL):
            wave = 2000 + int(300 * math.sin(i / 9))
            writer.writerow([i * 48, finger_at(i, rng), wave, wave + 40, *([0] * 12)])


def main() -> None:
    root = tk.Tk()
    app = PPGCollectorApp(root)
    app_module.save_settings = lambda *args, **kwargs: None      # 别动真实设置
    asked: list[str] = []
    app_module.messagebox.askyesno = lambda title, message, **kw: asked.append(message) or True
    dings: list[int] = []
    app._play_label_sound = lambda: dings.append(1)
    logged: list[str] = []
    original_log = app._log
    app._log = lambda message, *args, **kwargs: (logged.append(message), original_log(message, *args, **kwargs))

    workspace = Path(tempfile.mkdtemp(prefix="ppg_ambient_"))
    source = workspace / "replay.csv"
    write_source(source)
    failures: list[BaseException] = []
    state = {"phase": "wait", "live": ""}

    def stop() -> None:
        if app.worker is not None:
            app.worker.stop()
            app.worker = None
        root.quit()

    def watch() -> None:
        try:
            step()
        except BaseException as exc:
            failures.append(exc)
            stop()
            return
        if state["phase"] != "finished":
            root.after(25, watch)

    def step() -> None:
        n = app.total_samples
        phase = state["phase"]
        if phase == "wait" and app.connected and n > 60:
            app._open_light_check()
            assert app.light_window is not None, "环境光校准窗口没打开"
            assert str(app.light_button.cget("state")) == "disabled", "窗口开着时按钮应该是灰的"
            state["phase"] = "ready"
        elif phase == "ready" and n >= CALIBRATION_LIFT - 10:
            assert str(app.light_start_button.cget("state")) == "normal", "握着读了几秒，「开始」还是灰的"
            app.light_start_button.invoke()
            state["phase"] = "checking"
        elif phase == "checking" and app.light_check.step == "done":
            check = app.light_check
            assert check.jump is not None and check.jump.delta > 1000, check.jump
            assert check.exposed.saturated_pct == 0 and check.exposed.swing < 150, check.exposed
            assert check.covered.swing > 500, check.covered
            assert not check.warnings, check.warnings
            assert len(dings) == 2, f"换步骤应该叮两声，实际 {len(dings)}"
            assert "抬手那一下" in app.light_result_var.get()
            app.light_save_button.invoke()
            assert app.light_window is None and app.ambient_calibration is not None
            assert str(app.light_button.cget("text")) == "重测环境光"
            state["phase"] = "saved"
        elif phase == "saved" and n >= RECORD_AT:
            app.output_var.set(str(workspace / "out"))
            app.video_var.set(False)
            app.driver_var.set("张三")
            app._start_recording()
            assert app.recorder.active, "没开始采集"
            assert asked and "环境光" in asked[-1] and "校准过" in asked[-1], asked[-1:]
            meta = json.loads((app.recorder.session_directory / "session.json").read_text("utf-8"))
            assert meta["ambient_calibration"]["source"] == CALIBRATION_SOURCE
            app.label_buttons["environment"]["平直路"].invoke()
            state["phase"] = "driving"
        elif phase == "driving" and n >= DRIVE_LIFT + 20:
            app.label_buttons["maneuver"][HANDS_OFF_LABEL].invoke()   # 晚 1 秒
            state["phase"] = "hands_off"
        elif phase == "hands_off" and n >= DRIVE_BACK - 20 and not state["live"]:
            state["live"] = app.label_status_var.get()
            assert "环境光" in state["live"] and "抬手往上跳" in state["live"], state["live"]
            assert "没盖住时饱和 0%" in state["live"], state["live"]
        elif phase == "hands_off" and n >= DRIVE_BACK + 20:
            app.label_buttons["maneuver"][HANDS_OFF_LABEL].invoke()
            state["phase"] = "back"
        elif phase == "back" and n >= STOP_AT:
            assert any(m.startswith("环境光（手离开方向盘") for m in logged), "这一段结束时没记进日志"
            app._stop_recording()
            check_files()
            state["phase"] = "finished"
            stop()

    def check_files() -> None:
        csv_path = app.recorder.csv_path
        table = csv_path.with_name(csv_path.stem + AMBIENT_SUFFIX)
        assert table.is_file(), "没有写出环境光表"
        with table.open(encoding="utf-8", newline="") as handle:
            rows = list(csv.DictReader(handle))
        assert [r["source"] for r in rows] == [CALIBRATION_SOURCE, HANDS_OFF_LABEL], rows
        drive = rows[1]
        assert int(drive["lift_jump"]) > 1000, drive
        assert float(drive["exposed_saturated_pct"]) == 0, drive
        assert int(drive["covered_swing"]) > 500, drive
        meta = json.loads((csv_path.parent / "session.json").read_text("utf-8"))
        ambient = meta["ambient_light"]
        assert set(ambient["ppg_saturated_pct"]) == {"finger", "wrist", "other"}, ambient
        assert ambient["hands_off_measured"] == 1, ambient
        state["summary"] = (
            f"开车前校准 抬手 {rows[0]['lift_jump']}；开车中 抬手 {drive['lift_jump']}、"
            f"贴边 {drive['lift_rail_seconds']} 秒、没盖住饱和 {drive['exposed_saturated_pct']}%；"
            f"指端整体饱和 {ambient['ppg_saturated_pct']['finger']}%"
        )

    def begin() -> None:
        for device_id, variable in app.device_selection_vars.items():
            variable.set(True)
        app._update_device_selection_summary()
        app._start_replay(str(source), speed=2.0)
        root.after(50, watch)

    root.after(300, begin)
    root.after(90_000, lambda: (failures.append(TimeoutError(f"自检超时，停在 {state['phase']}")), stop()))
    root.mainloop()
    root.destroy()
    shutil.rmtree(workspace, ignore_errors=True)
    if failures:
        raise failures[0]
    print(f"环境光自检通过：{state['summary']}")


if __name__ == "__main__":
    main()
