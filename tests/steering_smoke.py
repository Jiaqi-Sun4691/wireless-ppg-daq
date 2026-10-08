"""方向盘校准的端到端自检：不接硬件，在真实界面上走一遍完整流程。

回放一段合成数据（方向盘那块板的重力读数按已知装法生成）：
  1. 左打满 → 回正 → 右打满 → 回正（回正时偏一点、晃一点）：校准向导应该自己一步步走完
  2. 开车：直行 → 左转 → 直行 → 右转 → 直行；界面上的小方向盘要跟着往左、往右转
采集时像人一样晚按：看到方向盘打过去 1 秒后才点「左转」，回正 1 秒后才点结束。
停止后点「校准标注」，左转应该被对齐回真实的起止。

需要有显示器。跑法：

    PYTHONPATH=. python3 tests/steering_smoke.py

注意：保存校准会写设置文件，这里拦掉了，不会碰你真实的设置。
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

RATE = 1000 / 48
AXIS = np.array([-0.44, 0.32, 0.84]) / np.linalg.norm([-0.44, 0.32, 0.84])
CENTER = np.array([0.1, -0.95, 0.25]) / np.linalg.norm([0.1, -0.95, 0.25])


def rotate(v, k, degrees):
    t = math.radians(degrees)
    return v * math.cos(t) + np.cross(k, v) * math.sin(t) + k * (k @ v) * (1 - math.cos(t))


def ramp(a, b, seconds):
    return list(np.linspace(a, b, int(seconds * RATE)))


def hold(a, seconds):
    return [a] * int(seconds * RATE)


def turn(peak):
    return ramp(0, peak, 3) + hold(peak, 2) + ramp(peak, 0, 3)


def write_source(path: Path) -> tuple[int, tuple[int, int]]:
    # 和真人一样：左打满 → 回正 → 右打满 → 回正，回正时偏一点、还有点晃。
    def wobble(level, seconds, amplitude=2.0):
        n = int(seconds * RATE)
        return list(level + amplitude * np.sin(2 * np.pi * np.arange(n) / RATE))
    sweep = hold(0, 2) + ramp(0, 520, 2) + hold(520, 2) + ramp(520, 6, 2) + wobble(6, 2.5) \
        + ramp(6, -510, 2.5) + hold(-510, 2) + ramp(-510, -4, 2) + wobble(-4, 3)
    drive_start = len(sweep)
    drive = hold(0, 6)
    left = (drive_start + len(drive), drive_start + len(drive) + len(turn(450)) - 1)
    drive += turn(450) + hold(0, 8) + turn(-420) + hold(0, 8)
    angles = sweep + drive
    rng = np.random.default_rng(7)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(DATA_COLUMNS)
        for i, angle in enumerate(angles):
            g = rotate(CENTER, AXIS, -angle) * 2048 + rng.normal(0, 8 if i < drive_start else 30, 3)
            ppg = 2048 + int(600 * math.sin(i / 9))
            writer.writerow([i * 48, ppg, ppg - 40, ppg + 50, 0, 0, 0, 0, 0, 0,
                             *(int(v) for v in g), 0, 0, 0])
    return drive_start, left


def main() -> None:
    root = tk.Tk()
    app = PPGCollectorApp(root)
    app_module.save_settings = lambda *args, **kwargs: None      # 别动真实设置
    app_module.messagebox.askyesno = lambda *args, **kwargs: True
    shown: list[str] = []
    app_module.messagebox.showinfo = lambda title, message, **kw: shown.append(f"{title}\n{message}")

    workspace = Path(tempfile.mkdtemp(prefix="ppg_steering_"))
    source = workspace / "replay.csv"
    drive_start, left_turn = write_source(source)
    failures: list[BaseException] = []
    state = {"phase": "calibrating", "clicked_on": None, "clicked_off": None, "wheel": set()}

    def fail(exc: BaseException) -> None:
        failures.append(exc)
        stop()

    def stop() -> None:
        if app.worker is not None:
            app.worker.stop()
            app.worker = None
        root.quit()

    def begin() -> None:
        app._start_replay(str(source), speed=3.0)
        root.after(20, open_wizard)

    def open_wizard() -> None:
        if not app.connected:
            root.after(20, open_wizard)
            return
        app._open_steering_calibration()
        assert app.calibration_window is not None, "校准窗口没打开"
        root.after(100, watch)

    def watch() -> None:
        try:
            if state["phase"] == "calibrating":
                wizard = app.calibration_wizard
                if wizard is not None and wizard.step == "done":
                    assert not wizard.warnings, wizard.warnings
                    assert abs(wizard.result.left_lock_deg - 519) < 5, wizard.result
                    assert str(app.calibration_save_button.cget("state")) == "normal"
                    app._save_steering_calibration()
                    assert app.calibration_window is None, "保存后窗口没关"
                    assert app.steering_calibration is not None
                    app.output_var.set(str(workspace / "out"))
                    app.video_var.set(False)
                    app.driver_var.set("张三")
                    app._start_recording()
                    assert app.recorder.active, "没开始采集"
                    meta = json.loads((app.recorder.session_directory / "session.json").read_text("utf-8"))
                    assert meta.get("steering_calibration"), "校准没记进 session.json"
                    state["phase"] = "driving"
            elif state["phase"] == "driving":
                angle = app.steering_tracker.angle or 0.0
                check_wheel(angle)
                label = app.session_labels.tracks["maneuver"].current
                now = root.tk.call("clock", "milliseconds")
                # 像人一样晚按：方向盘过了 100° 之后 1 秒才点开始，回正后 1 秒才点结束。
                if angle > 100 and state["clicked_on"] is None:
                    state["clicked_on"] = now
                elif state["clicked_on"] and label is None and now - state["clicked_on"] > 1000 / 3:
                    app.label_buttons["maneuver"]["左转"].invoke()
                elif label == "左转" and abs(angle) < 10 and state["clicked_off"] is None:
                    state["clicked_off"] = now
                elif state["clicked_off"] and label == "左转" and now - state["clicked_off"] > 1000 / 3:
                    app.label_buttons["maneuver"]["左转"].invoke()
                    state["phase"] = "finishing"
            elif state["phase"] == "finishing":
                check_wheel(app.steering_tracker.angle or 0.0)    # 后面还有一个右转
                if app.worker is not None and app.worker.running:
                    root.after(200, watch)
                    return
                check_result()
                stop()
                return
            root.after(30, watch)
        except BaseException as exc:
            fail(exc)

    def check_wheel(angle: float) -> None:
        """界面上的方向盘：往左打时顶上的标记在左边，往右打时在右边。"""
        if not 60 < abs(angle) < 120:
            return
        app._refresh_wheels()
        x, _ = app.mini_wheel.mark_position()
        side = "left" if angle > 0 else "right"
        assert (x < app.mini_wheel.center) == (side == "left"), f"{angle:.0f}° 时标记在 x={x:.1f}"
        if side not in state["wheel"] and side == "left":
            app._open_wheel_view()
            assert "往左打" in app.wheel_detail_var.get(), app.wheel_detail_var.get()
            app._close_wheel_view()
        state["wheel"].add(side)

    def check_result() -> None:
        app._stop_recording()
        csv_path = app.recorder.csv_path
        app.output_var.set(str(workspace / "out"))
        app._refresh_files_list()
        items = app.files_tree.get_children()
        assert items, "列表里没有这次采集"
        app.files_tree.selection_set(items[0])
        app._update_files_buttons()
        assert str(app.files_calibrate_button.cget("state")) == "normal", "校准标注按钮是灰的"
        app._calibrate_selected_session()
        assert shown and "已对齐 1 段" in shown[-1], f"校准结果不对：{shown[-1] if shown else '没弹窗'}"
        with csv_path.open(encoding="utf-8", newline="") as handle:
            rows = list(csv.reader(handle))
        header = rows[0]
        assert header[-2:] == ["steering_deg", "maneuver_calibrated"], header[-4:]
        manual = [r[header.index("maneuver")] for r in rows[1:]]
        fixed = [r[header.index("maneuver_calibrated")] for r in rows[1:]]
        clicked = [i for i, v in enumerate(manual) if v == "左转"]
        aligned = [i for i, v in enumerate(fixed) if v == "左转"]
        assert clicked and aligned, "没有左转"
        # 校准后的起点应该比点击的早（抵消晚按），终点也应该更早（回正早于点结束）。
        start_shift = (aligned[0] - clicked[0]) / RATE
        end_shift = (aligned[-1] - clicked[-1]) / RATE
        assert start_shift < -0.5, f"起点没有往前挪：{start_shift:+.2f}s"
        assert end_shift < -0.5, f"终点没有往前挪：{end_shift:+.2f}s"
        report = csv_path.with_name(csv_path.stem + "_标注校准.csv")
        assert report.is_file(), "没有写校准明细"
        meta = json.loads((csv_path.parent / "session.json").read_text("utf-8"))
        assert meta["label_calibration"]["aligned"] == 1, meta.get("label_calibration")
        assert state["wheel"] == {"left", "right"}, f"小方向盘只看到转向 {state['wheel']}"
        state["summary"] = (f"左转起点前移 {-start_shift:.1f}s、终点前移 {-end_shift:.1f}s；"
                            f"右转被报为可能漏标：{'可能漏标' in shown[-1]}")

    root.after(300, begin)
    root.after(120_000, lambda: fail(TimeoutError(f"自检超时，停在 {state['phase']}")))
    root.mainloop()
    root.destroy()
    shutil.rmtree(workspace, ignore_errors=True)
    if failures:
        raise failures[0]
    print(f"方向盘校准自检通过：{state['summary']}")


if __name__ == "__main__":
    main()
