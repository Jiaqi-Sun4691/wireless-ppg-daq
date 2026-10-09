"""端到端自检：不接硬件，把一段 16 列数据当作 Master 输出回放进 GUI。

需要有显示器（会真的建一个 Tk 窗口）。跑法：

    PYTHONPATH=. python3 tests/gui_smoke.py

覆盖 test_core.py 覆盖不到的那一半：串口事件 → 解析 → 曲线 → 录制这条
完整链路，以及开始采集前的姓名确认弹窗。

各步骤是用 after() 排进 mainloop 的，不能改成 root.update() 循环：界面每
35 ms 就重新排一次事件轮询，一轮如果跑满 35 ms，update() 里永远有到期的
定时器，就再也退不出来了。
"""

from __future__ import annotations

import csv
import json
import math
import os
import re
from pathlib import Path
import shutil
import tempfile
import tkinter as tk


PROJECT_DIRECTORY = Path(__file__).resolve().parents[1]
os.environ.setdefault("MPLCONFIGDIR", str(PROJECT_DIRECTORY / ".matplotlib_cache"))

from ppg_collector import app as app_module  # noqa: E402
from ppg_collector.app import PPGCollectorApp  # noqa: E402
from ppg_collector.firmware import AUTO_BOARD_SELECTION  # noqa: E402
from ppg_collector.labels import PAD_ROWS  # noqa: E402
from ppg_collector.protocol import DATA_COLUMNS  # noqa: E402


def system_has_ffmpeg() -> bool:
    """这台机器上到底有没有 ffmpeg —— 故意不调用被测的 find_ffmpeg()。

    守卫和被测对象是同一个函数的话，find_ffmpeg() 一旦退化，测试只会安静
    地跳过而不是报错，正好放过它该抓的那个 bug。
    """
    import shutil

    if shutil.which("ffmpeg"):
        return True
    return any(
        Path(candidate).is_file()
        for candidate in (
            "/opt/homebrew/bin/ffmpeg",
            "/usr/local/bin/ffmpeg",
            "/opt/local/bin/ffmpeg",
            "/usr/bin/ffmpeg",
        )
    )


EXPECTED_TABS = ["采集", "串口与日志", "数据文件", "数据查看", "固件烧录", "设置"]
EXPECTED_HEADER = [
    "timestamp(ms)",
    "finger",
    "wheel_ax", "wheel_ay", "wheel_az",
    "wheel_gx", "wheel_gy", "wheel_gz",
    "system_time",
    "driver_name", "other_name",
    "environment", "maneuver",
]


def write_replay_source(directory: Path) -> Path:
    """一段 16 列数据，格式与 Master 实际输出一致，只是波形是算出来的。

    它只负责把行喂进串口事件队列，本身不参与断言；被检查的是 GUI 自己
    写出来的那份 CSV。长度要够跑完整个自检——回放一放完就会发出断开事件，
    后面的录制步骤就无从谈起了。
    """
    path = directory / "replay_source.csv"
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(DATA_COLUMNS)
        for index in range(2400):
            phase = index / 12.0
            ppg = 2048 + int(600 * math.sin(phase))
            imu = [int(1000 * math.sin(phase + axis)) for axis in range(6)]
            writer.writerow([index * 48, ppg, ppg - 40, ppg + 55, *imu, *imu])
    return path


def check_layout(app: PPGCollectorApp) -> None:
    tabs = [app.notebook.tab(tab_id, "text") for tab_id in app.notebook.tabs()]
    assert tabs == EXPECTED_TABS, f"标签页变了：{tabs}"
    assert set(app.plot_lines) == {"finger", "wrist", "other"}
    assert len(app.plot_lines["finger"].get_ydata()) == app.ORIGINAL_PLOT_WINDOW
    assert tuple(round(v) for v in app.ppg_axis.get_ylim()) == (0, 4095)
    assert app.plot_status_text.get_text() == "Status: PAUSED"
    assert len(app.firmware_tree.get_children()) == 5
    assert app.firmware_fqbn_var.get() == AUTO_BOARD_SELECTION
    assert not hasattr(app, "demo_button"), "演示模式应该已经彻底移除"
    # 标注栏：默认标签都在，没采集时一个都点不了。
    assert "平直路" in app.label_buttons["environment"]
    assert "左转" in app.label_buttons["maneuver"]
    for buttons in app.label_buttons.values():
        for button in buttons.values():
            assert str(button.cget("state")) == "disabled", "没在采集时标注按钮不该能点"


def check_firmware_wizard(app: PPGCollectorApp) -> None:
    """读到 Master MAC 之后，后续每一步的提示里都要带上它。"""
    app.master_mac_var.set("AA:BB:CC:DD:EE:FF")
    app.firmware_step_index = 1
    app._update_firmware_instruction()
    assert "AA:BB:CC:DD:EE:FF" in app.firmware_instruction_var.get()
    app._firmware_reset_wizard()


def check_stream(app: PPGCollectorApp) -> None:
    assert app.connected, "回放没有连上"
    assert app.total_samples >= 15, f"只收到 {app.total_samples} 个样本"
    assert len(app.plot_timestamps) == app.total_samples
    assert app.corr_fw_var.get() != "N/A", "没有算出实时相关性"
    assert "," in app.console_text.get("1.0", "end"), "原始数据行没有进串口页"


def start_recording(app: PPGCollectorApp, workspace: Path) -> None:
    app.output_var.set(str(workspace / "out"))
    app.prefix_var.set("gui_smoke")
    # 装了 ffmpeg 就真录一段。这条路专门防的是 PATH 问题：双击启动的 App
    # 只有 /usr/bin:/bin:/usr/sbin:/sbin，Homebrew 的 ffmpeg 不在里面，
    # 录屏会静默失败，等采完一趟车才发现没录上。
    app.video_var.set(system_has_ffmpeg())
    app.driver_var.set("张三")
    app.other_person_var.set("李四")
    for device_id, variable in app.device_selection_vars.items():
        variable.set(device_id in ("finger", "wheel"))
    app._update_device_selection_summary()

    asked: list[str] = []
    original = app_module.messagebox.askyesno
    app_module.messagebox.askyesno = lambda title, message, **kw: (
        asked.append(f"{title}\n{message}") or True
    )
    try:
        app._start_recording()
    finally:
        app_module.messagebox.askyesno = original

    assert asked, "开始采集前没有弹确认框"
    assert "张三" in asked[0] and "李四" in asked[0], f"确认框没显示姓名：{asked[0]}"
    assert app.plot_status_text.get_text() == "Status: RECORDING"
    assert str(app.device_cards["finger"].selection_check.cget("state")) == "disabled"
    # 开始时刻要是墙上时钟，不是时长——用来对行车视频和现场笔记。
    assert re.fullmatch(r"\d{2}:\d{2}:\d{2}", app.start_time_var.get()), \
        f"开始时刻没填上：{app.start_time_var.get()!r}"


def label_start(app: PPGCollectorApp) -> None:
    """采集中：点环境，再开始一个操作。"""
    for button in app.label_buttons["environment"].values():
        assert str(button.cget("state")) == "normal", "采集中标注按钮应该能点"
    app.label_buttons["environment"]["平直路"].invoke()
    app.label_buttons["maneuver"]["左转"].invoke()
    assert str(app.label_buttons["environment"]["平直路"].cget("style")) == "LabelEnvOn.TButton"
    assert str(app.label_buttons["maneuver"]["左转"].cget("style")) == "LabelManOn.TButton"


def label_mistake(app: PPGCollectorApp) -> None:
    """再点一次左转结束它；然后误点了颠簸。"""
    app.label_buttons["maneuver"]["左转"].invoke()
    assert app.session_labels.tracks["maneuver"].current is None, "再点一次没有结束操作"
    app.label_buttons["environment"]["颠簸"].invoke()
    assert "颠簸" in app.label_undo_var.get(), app.label_undo_var.get()


def label_undo(app: PPGCollectorApp) -> None:
    """撤销误点：环境回到平直路。之前按颠簸写进 CSV 的行，停止时要被改回来。"""
    app.label_undo_button.invoke()
    assert app.session_labels.tracks["environment"].current == "平直路"


def finish_recording(app: PPGCollectorApp, summary: dict) -> None:
    app._stop_recording()
    assert app.plot_status_text.get_text() == "Status: PAUSED"
    assert str(app.device_cards["finger"].selection_check.cget("state")) == "normal"

    csv_path = app.recorder.csv_path
    assert csv_path is not None and csv_path.exists(), "CSV 没有保存"
    # 一次采集 = 一个同名文件夹，行车视频和笔记都能丢进去。
    session_directory = csv_path.parent
    assert session_directory.name == csv_path.stem, "CSV 没有放进同名的会话文件夹"
    assert (session_directory / "session.json").is_file(), "session.json 没有写出来"

    if system_has_ffmpeg():
        assert not app.recorder.video_error, f"录屏报错：{app.recorder.video_error}"
        video = app.recorder.video_path
        assert video is not None and video.exists(), "装了 ffmpeg 却没生成 MP4"
        assert video.stat().st_size > 1000, f"MP4 是空的（{video.stat().st_size} 字节）"
        assert video.parent == session_directory, "MP4 没和 CSV 放在同一个会话文件夹"
        summary["video"] = f"{video.stat().st_size / 1024:.0f} KB"
    else:
        summary["video"] = "跳过（本机没有 ffmpeg）"

    with csv_path.open("r", encoding="utf-8-sig", newline="") as handle:
        rows = list(csv.reader(handle))
    assert len(rows) >= 10, f"只写了 {len(rows) - 1} 行"
    assert rows[0] == EXPECTED_HEADER, f"表头没有跟随设备勾选：{rows[0]}"
    # 姓名要每行都有——单个 CSV 分享出去必须自带身份信息。
    driver_at, other_at = rows[0].index("driver_name"), rows[0].index("other_name")
    for row in rows[1:]:
        assert (row[driver_at], row[other_at]) == ("张三", "李四"), f"某行缺姓名：{row}"

    # 标注：环境点下去之后一直是平直路，误点的颠簸被撤销后一行都不剩；
    # 左转是中间连续的一段。
    env_at, man_at = rows[0].index("environment"), rows[0].index("maneuver")
    environment = [row[env_at] for row in rows[1:]]
    maneuver = [row[man_at] for row in rows[1:]]
    assert "颠簸" not in environment, "撤销掉的颠簸还留在 CSV 里"
    first = environment.index("平直路")
    assert set(environment[first:]) == {"平直路"}, "环境中途断了"
    turned = [i for i, value in enumerate(maneuver) if value == "左转"]
    assert turned, "CSV 里没有左转"
    assert turned == list(range(turned[0], turned[-1] + 1)), "左转不是连续的一段"
    assert set(maneuver) <= {"", "左转"}

    labels_file = csv_path.with_name(csv_path.stem + "_标注.csv")
    assert labels_file.is_file(), "标注时间段表没有写出来"
    with labels_file.open(encoding="utf-8", newline="") as handle:
        segments = list(csv.DictReader(handle))
    by_group = {s["group"]: s for s in segments}
    assert len(segments) == 2 and by_group["environment"]["label"] == "平直路" \
        and by_group["maneuver"]["label"] == "左转", segments
    maneuver = by_group["maneuver"]
    assert int(maneuver["start_row"]) == turned[0] + 1
    assert int(maneuver["end_row"]) == turned[-1] + 1
    # 环境和左转是同一下点的：左转往前多标半秒，环境不补。
    assert int(by_group["environment"]["start_row"]) - int(maneuver["start_row"]) == PAD_ROWS, \
        "操作没有往前多标半秒"
    meta = json.loads((session_directory / "session.json").read_text(encoding="utf-8"))
    assert meta["labels"]["maneuver"]["左转"]["segments"] == 1, meta.get("labels")
    for buttons in app.label_buttons.values():
        for button in buttons.values():
            assert str(button.cget("state")) == "disabled", "停止后标注按钮应该变灰"
    summary["labels"] = f"环境 {len(environment) - first} 行 / 左转 {len(turned)} 行"

    # 停止后不清空：事后回填笔记时还要看。
    assert re.fullmatch(r"\d{2}:\d{2}:\d{2}", app.start_time_var.get()), \
        "停止采集后开始时刻被清空了"

    summary["samples"] = app.total_samples
    summary["rows"] = len(rows) - 1


def check_viewer(app: PPGCollectorApp, summary: dict) -> None:
    """数据查看页：从数据文件页点「查看波形」跳过去，按勾选画子图。"""
    app.output_var.set(str(app.recorder.csv_path.parents[1]))
    app._refresh_files_list()
    app.files_tree.selection_set(app.files_tree.get_children()[0])
    app._update_files_buttons()
    assert str(app.files_view_button.cget("state")) == "normal"
    app._view_selected_session()
    assert app.notebook.select() == str(app.viewer_tab), "没有跳到数据查看页"
    assert app.viewer_data is not None and app.viewer_data.csv_path == app.recorder.csv_path
    timeline = app.viewer_timeline
    # 这次只勾了 finger 和 wheel：手腕 PPG 灰掉；默认画指端一个子图。
    assert "disabled" in str(app.viewer_checks["wrist"][0].state())
    assert len(timeline.rows) == 1, len(timeline.rows)
    for name in ("x", "y", "z"):
        app.viewer_axis_vars[("wheel_acc", name)].set(True)
    app.viewer_split_var.set(False)
    app._draw_viewer()
    assert len(timeline.rows) == 2 and len(timeline.line_items[1]) == 3, "画在一起：x/y/z 三条线"
    app.viewer_split_var.set(True)
    app._draw_viewer()
    assert len(timeline.rows) == 4, "分开画：x/y/z 各一个子图"
    assert {(r[0], r[2]) for r in timeline.rows} == {(timeline.x0, timeline.x1)}, "子图没有对齐"
    # 进度条、窗口滑条：所有子图一起走。
    app._set_viewer_window(5)
    app._on_viewer_scale("3.0")
    assert timeline.window == (3.0, 5.0), timeline.window
    assert app.viewer_time_var.get().startswith("0:03 – 0:08"), app.viewer_time_var.get()
    assert app.viewer_length_var.get() == "5.0 秒", app.viewer_length_var.get()
    # 播放 / 暂停按钮、速度滑块。
    app._set_viewer_speed(2.0)
    assert app.viewer_speed_var.get() == "2.0×" and timeline.speed == 2.0, app.viewer_speed_var.get()
    app._toggle_viewer_play()
    assert timeline.playing and "暂停" in str(app.viewer_play_button.cget("text"))
    app._toggle_viewer_play()
    assert not timeline.playing and "播放" in str(app.viewer_play_button.cget("text"))
    summary["viewer"] = f"{len(timeline.rows)} 个子图"


def check_files_list(app: PPGCollectorApp, workspace: Path) -> None:
    """数据文件页：多选、右键菜单、批量删除的确认文案。"""
    app.output_var.set(str(workspace / "out"))
    app._refresh_files_list()
    items = app.files_tree.get_children()
    assert items, "刚采完的这一次没有出现在列表里"
    assert str(app.files_tree.cget("selectmode")) == "extended", "列表不能多选"

    label_of = lambda index: str(app.files_menu.entrycget(index, "label"))
    assert label_of(app.FILES_MENU_REVEAL) == "在访达中显示"
    assert label_of(app.FILES_MENU_CSV) == "打开 CSV"
    # 实时录的和重建的是两个文件，所以是两个菜单项。
    assert label_of(app.FILES_MENU_VIDEO) == "播放实时录屏"
    assert label_of(app.FILES_MENU_REBUILT_PLAY) == "播放重建录屏"
    assert "生成" in label_of(app.FILES_MENU_REBUILD)
    assert "删除" in label_of(app.FILES_MENU_DELETE)

    app.files_tree.selection_set(items[0])
    app._update_files_buttons()
    app._update_files_menu()
    assert str(app.files_reveal_button.cget("state")) == "normal"
    # 播放项跟着对应的文件走：文件不在，点了也没反应，必须是灰的。
    live = "normal" if system_has_ffmpeg() else "disabled"
    assert str(app.files_menu.entrycget(app.FILES_MENU_VIDEO, "state")) == live
    # 这一次只实时录过，没重建过。
    assert str(app.files_menu.entrycget(app.FILES_MENU_REBUILT_PLAY, "state")) == "disabled"
    assert str(app.files_open_rebuilt_button.cget("state")) == "disabled"
    # 这一段只勾了 finger 和 wheel，没有 wrist / other PPG，画不出原来那张
    # 三路波形图，所以"生成波形录屏"必须是灰的——点了也只会报缺列。
    # （已经有实时录屏并不构成阻拦，那是另一回事，由单元测试覆盖。）
    assert "wrist" not in app.recorder.csv_columns
    assert str(app.files_rebuild_button.cget("state")) == "disabled"

    # 删除要真的弹确认，而且不能在没确认时就动手。
    asked: list[str] = []
    original = app_module.messagebox.askyesno
    app_module.messagebox.askyesno = lambda title, message, **kw: (
        asked.append(f"{title}\n{message}") or False
    )
    try:
        app._delete_selected_session()
    finally:
        app_module.messagebox.askyesno = original
    assert asked, "删除没有弹确认框"
    assert "废纸篓" in asked[0], asked[0]
    assert app.recorder.csv_path is not None and app.recorder.csv_path.exists(), \
        "用户没点确认，文件却已经被删了"


def main() -> None:
    root = tk.Tk()
    app = PPGCollectorApp(root)
    workspace = Path(tempfile.mkdtemp(prefix="ppg_smoke_"))
    failures: list[BaseException] = []
    summary: dict = {}

    # (开始前等待毫秒, 这一步做什么)
    steps = [
        (200, lambda: check_layout(app)),
        (0, lambda: check_firmware_wizard(app)),
        (0, lambda: app._start_replay(str(write_replay_source(workspace)), speed=10.0)),
        (2000, lambda: check_stream(app)),
        (0, lambda: start_recording(app, workspace)),
        (300, lambda: label_start(app)),
        (400, lambda: label_mistake(app)),
        (300, lambda: label_undo(app)),
        (500, lambda: finish_recording(app, summary)),
        (0, lambda: check_viewer(app, summary)),
        (0, lambda: check_files_list(app, workspace)),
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
            except BaseException as exc:      # 断言失败也要先把窗口收掉
                failures.append(exc)
                shutdown()
                return
            advance(index + 1)

        root.after(delay, fire)

    advance(0)
    # 卡住的话要自己失败，不能挂在那儿等人来关窗口。
    root.after(60_000, lambda: (failures.append(TimeoutError("自检超时")), shutdown()))
    root.mainloop()
    root.destroy()
    shutil.rmtree(workspace, ignore_errors=True)

    if failures:
        raise failures[0]
    print(
        f"GUI 自检通过：收到 {summary['samples']} 个样本，"
        f"写入 {summary['rows']} 行 CSV，录屏 {summary['video']}，标注 {summary['labels']}，"
        f"数据查看 {summary['viewer']}"
    )


if __name__ == "__main__":
    main()
