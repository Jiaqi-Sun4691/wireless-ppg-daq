from __future__ import annotations

import csv
from dataclasses import replace
from datetime import datetime
from pathlib import Path
import tempfile
import unittest

import json
import re

import numpy as np

from ppg_collector.timing import interval_from_timestamps, rows_for
from ppg_collector.sensors import (
    MAX30102,
    PULSE,
    all_pinned,
    comparable,
    display_values,
    sensor_from_flags,
    sensor_from_values,
)
from ppg_collector.protocol import FLAG_SENSOR_MAX30102
from ppg_collector.firmware import (
    FirmwareError,
    inject_timing,
    slave_send_interval,
    AUTO_BOARD_SELECTION,
    BOARD_PROFILES,
    FIRMWARE_TARGETS,
    FirmwareManager,
    board_profile_from_output,
    inject_master_mac,
    mac_to_cpp_initializer,
    normalize_mac,
    stable_options_for_fqbn,
)
from ppg_collector.monitor import (
    packet_loss,
    STATUS_PERIOD_MS,
    HealthLevel,
    HealthMonitor,
    battery_percentage,
)
from ppg_collector.protocol import LineKind, csv_columns_for_devices, parse_serial_line
from ppg_collector.labels import (
    DEFAULT_MANEUVER_LABELS,
    WAITING_LABEL,
    maneuver_timeout,
    ENVIRONMENT,
    MANEUVER_PAD_S,
    LABELS_SUFFIX,
    MANEUVER,
    MANEUVER_TIMEOUT_S,
    PAD_ROWS,
    SessionLabels,
    parse_label_list,
    rewrite_label_columns,
    summarize,
    write_labels_file,
)
from ppg_collector.library import scan_sessions
from ppg_collector.protocol import CSV_COLUMNS
from ppg_collector.steering import (
    CALIBRATED_COLUMNS,
    REPORT_SUFFIX,
    CalibrationWizard,
    SteeringCalibration,
    SteeringTracker,
    calibrate_labels,
    recenter,
)
from ppg_collector.plot import MAPPING_SUFFIX, REBUILT_SUFFIX
from ppg_collector.rebuild import (
    FPS as REBUILD_FPS,
    OUTPUT_CODEC_OPTIONS,
    load_session,
    session_sensors,
)
from ppg_collector.recorder import SessionRecorder, safe_prefix
from ppg_collector.settings import (
    AppSettings,
    load_settings,
    save_settings,
    settings_path,
)


SAMPLE_LINE = "385214,1843,2097,1984,-24,1606,-1825,-1024,145,296,-506,-1933,437,0,0,0"
STATUS_LINE = "@STATUS,1000,12,18,16,22,5,7,5,6,4060,3920,3750,3640,10,11,12,13"


class FirmwareTests(unittest.TestCase):
    def test_mac_normalization_and_initializer(self) -> None:
        self.assertEqual(normalize_mac("aa:0b:cc:1d:ee:2f"), "AA:0B:CC:1D:EE:2F")
        self.assertEqual(
            mac_to_cpp_initializer("AA:0B:CC:1D:EE:2F"),
            "0xAA, 0x0B, 0xCC, 0x1D, 0xEE, 0x2F",
        )
        with self.assertRaises(ValueError):
            normalize_mac("not-a-mac")

    def test_receiver_mac_is_replaced_once(self) -> None:
        source = "uint8_t receiverMac[] = {0, 0, 0, 0, 0, 0};\nvoid setup() {}"
        updated = inject_master_mac(source, "AA:BB:CC:DD:EE:FF")
        self.assertIn(
            "uint8_t receiverMac[] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};",
            updated,
        )

    def test_all_slave_sources_accept_dynamic_master_mac(self) -> None:
        manager = FirmwareManager()
        for target in FIRMWARE_TARGETS:
            source = manager.prepared_source(
                target.target_id,
                "12:34:56:78:9A:BC" if target.requires_master_mac else None,
            )
            if target.requires_master_mac:
                self.assertIn(
                    "uint8_t receiverMac[] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC};",
                    source,
                    target.display_name,
                )
            else:
                self.assertIn("@MASTER_MAC,", source)

    def test_max30102_selection_switches_only_the_ppg_boards(self) -> None:
        manager = FirmwareManager(ppg_sensor=MAX30102)
        folders = {t.target_id: manager.sketch_path(t.target_id).parent.name for t in FIRMWARE_TARGETS}
        self.assertEqual(folders, {
            "master": "01-master-monitor",
            "finger": "02-finger-max30102",
            "wrist": "03-wrist-max30102",
            "other": "04-other-max30102",
            "wheel": "05-wheel-monitor",
        })
        for target in FIRMWARE_TARGETS:
            self.assertTrue(manager.sketch_path(target.target_id).is_file(), target.target_id)
        manager.ppg_sensor = PULSE
        self.assertEqual(manager.sketch_path("finger").parent.name, "02-finger-monitor")

    def test_max30102_sketches_speak_the_masters_packet_format(self) -> None:
        # Master 没改，所以 MAX30102 版发的包必须和模拟版一模一样，只多一个 flags 位。
        manager = FirmwareManager(ppg_sensor=MAX30102)
        analog = FirmwareManager(ppg_sensor=PULSE)
        master = manager.sketch_path("master").read_text(encoding="utf-8")
        for target_id, node, packet in (
            ("finger", 0, "PPGPacketV2"), ("wrist", 1, "WristPacketV2"), ("other", 2, "PPGPacketV2"),
        ):
            source = manager.prepared_source(target_id, "12:34:56:78:9A:BC")
            old = analog.sketch_path(target_id).read_text(encoding="utf-8")
            self.assertIn("uint8_t receiverMac[] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC};", source)
            self.assertIn(f"FLAG_SENSOR_MAX30102 = 0x{FLAG_SENSOR_MAX30102:02X};", source)
            self.assertRegex(source, rf"static const uint8_t NODE_\w+ = {node};")
            size = re.search(rf"sizeof\({packet}\) == (\d+)", source).group(1)
            self.assertIn(f"sizeof({packet}) == {size}", master)
            # 发送节奏和模拟版一样，几块板错开发、不互相撞。
            rhythm = re.compile(r"#define SEND_INTERVAL_MS (\d+)")
            self.assertEqual(rhythm.findall(source), rhythm.findall(old), target_id)

    def test_timing_is_written_into_every_board(self) -> None:
        for sensor in (PULSE, MAX30102):
            manager = FirmwareManager(ppg_sensor=sensor)
            manager.sample_interval_ms, manager.espnow_rate_mbps = 32, 6
            master = manager.prepared_source("master")
            self.assertIn("const uint32_t SAMPLE_INTERVAL_MS = 32;", master)
            sends = {}
            for target_id in ("finger", "wrist", "other", "wheel"):
                source = manager.prepared_source(target_id, "12:34:56:78:9A:BC")
                sends[target_id] = int(re.search(r"#define SEND_INTERVAL_MS (\d+)", source).group(1))
                self.assertIn("#define ESPNOW_RATE_MBPS 6", source)
                self.assertIn("applyEspNowRate();", source)
            # 从机都比 Master 略勤一点，而且各不相同（错开发）。
            self.assertTrue(all(v < 32 for v in sends.values()), sends)
            self.assertEqual(len(set(sends.values())), 4, sends)
            self.assertEqual(sends["finger"], slave_send_interval("finger", 32))

    def test_source_files_default_to_the_old_timing(self) -> None:
        # 源文件原样就是 48 ms、1 Mbps：不经过界面直接用 Arduino IDE 烧也和原来一样。
        manager = FirmwareManager()
        self.assertIn("SAMPLE_INTERVAL_MS = 48;", manager.sketch_path("master").read_text(encoding="utf-8"))
        for target_id in ("finger", "wrist", "other", "wheel"):
            source = manager.sketch_path(target_id).read_text(encoding="utf-8")
            self.assertIn(f"#define SEND_INTERVAL_MS {slave_send_interval(target_id, 48)}", source)
            self.assertIn("#define ESPNOW_RATE_MBPS 1", source)

    def test_bad_timing_is_refused(self) -> None:
        source = "const uint32_t SAMPLE_INTERVAL_MS = 48;"
        with self.assertRaises(FirmwareError):
            inject_timing(source, "master", 5, 1)
        with self.assertRaises(FirmwareError):
            inject_timing("#define SEND_INTERVAL_MS 46\n#define ESPNOW_RATE_MBPS 1", "finger", 48, 5)
        with self.assertRaises(FirmwareError):
            inject_timing("void setup() {}", "finger", 48, 1)    # 那一行被改没了

    def test_wizard_target_order(self) -> None:
        self.assertEqual(
            [target.target_id for target in FIRMWARE_TARGETS],
            ["master", "finger", "wrist", "other", "wheel"],
        )

    def test_esptool_output_selects_chip_specific_profile(self) -> None:
        classic = board_profile_from_output(
            "Chip is ESP32-D0WD-V3 (revision v3.1)\nMAC: AA:BB:CC:DD:EE:FF"
        )
        s3 = board_profile_from_output("Chip type: ESP32-S3 (QFN56)\n")
        c3 = board_profile_from_output("Chip is ESP32-C3 (revision v0.4)\n")
        self.assertEqual(classic, BOARD_PROFILES["esp32"])
        self.assertEqual(s3, BOARD_PROFILES["esp32s3"])
        self.assertEqual(c3, BOARD_PROFILES["esp32c3"])

    def test_stable_profile_matches_verified_ide_settings(self) -> None:
        # Mirrors the Arduino IDE combination confirmed working on the rig:
        # slow upload, QIO flash at 40 MHz, 4 MB, PSRAM off.
        options = stable_options_for_fqbn("esp32:esp32:esp32")
        self.assertIn("UploadSpeed=115200", options)
        self.assertIn("FlashMode=qio", options)
        self.assertIn("FlashFreq=40", options)
        self.assertIn("FlashSize=4M", options)
        self.assertIn("PSRAM=disabled", options)

    def test_settings_default_to_automatic_board_detection(self) -> None:
        self.assertEqual(AppSettings().firmware_fqbn, AUTO_BOARD_SELECTION)
        self.assertEqual(AppSettings().ppg_sensor, PULSE)


class ProtocolTests(unittest.TestCase):
    def test_csv_columns_follow_device_selection(self) -> None:
        self.assertEqual(
            csv_columns_for_devices(("finger",)),
            (
                "timestamp(ms)", "finger", "system_time",
                "driver_name", "other_name", "environment", "maneuver",
            ),
        )
        wrist_and_wheel = csv_columns_for_devices(("wrist", "wheel"))
        self.assertIn("wrist", wrist_and_wheel)
        self.assertIn("wrist_ax", wrist_and_wheel)
        self.assertIn("wheel_gz", wrist_and_wheel)
        self.assertNotIn("finger", wrist_and_wheel)
        self.assertNotIn("other", wrist_and_wheel)
        self.assertEqual(len(wrist_and_wheel), 19)
        with self.assertRaises(ValueError):
            csv_columns_for_devices(())

    def test_parse_existing_16_column_sample(self) -> None:
        parsed = parse_serial_line(SAMPLE_LINE, datetime(2026, 8, 10, 12, 0, 0))
        self.assertEqual(parsed.kind, LineKind.DATA)
        self.assertEqual(parsed.payload.wrist_ax, -24)
        self.assertEqual(parsed.payload.wheel_az, 437)
        self.assertEqual(len(parsed.payload.csv_row), 21)

    def test_parse_enhanced_status(self) -> None:
        parsed = parse_serial_line(STATUS_LINE)
        self.assertEqual(parsed.kind, LineKind.STATUS)
        self.assertEqual(parsed.payload.nodes["wrist"].battery_mv, 3920)
        self.assertEqual(parsed.payload.nodes["wheel"].sequence, 13)

    def test_non_data_line_is_info(self) -> None:
        parsed = parse_serial_line("Master monitor firmware ready")
        self.assertEqual(parsed.kind, LineKind.INFO)

    def test_invalid_numeric_data_raises(self) -> None:
        values = SAMPLE_LINE.split(",")
        values[4] = "bad"
        with self.assertRaises(ValueError):
            parse_serial_line(",".join(values))

    def test_incomplete_row_is_rejected_not_zero_filled(self) -> None:
        """Several historical recordings have an empty wheel IMU block.

        Those rows must be rejected outright. Quietly turning missing data
        into zeros would look like a stationary steering wheel.
        """
        values = SAMPLE_LINE.split(",")
        values[10:16] = [""] * 6                  # wheel IMU block missing
        with self.assertRaises(ValueError):
            parse_serial_line(",".join(values))

    def test_existing_collected_csv_files_are_compatible(self) -> None:
        """Parse whatever real recordings this machine has, if any.

        The data folder deliberately lives outside the repository, so this
        check is a no-op on a fresh clone rather than a failure.
        """
        project_root = Path(__file__).resolve().parents[2]
        csv_files = sorted((project_root / "采集到成品数据").glob("*.csv"))
        if not csv_files:
            self.skipTest("本机没有历史采集数据，跳过真实文件兼容性检查")
        checked_rows = 0
        rejected_incomplete_rows = 0
        for csv_path in csv_files:
            with csv_path.open("r", encoding="utf-8-sig", newline="") as handle:
                reader = csv.reader(handle)
                next(reader)
                for index, row in enumerate(reader):
                    if index >= 200:
                        break
                    if not row:
                        continue
                    try:
                        parsed = parse_serial_line(",".join(row[:16]))
                    except ValueError:
                        rejected_incomplete_rows += 1
                        continue
                    self.assertEqual(parsed.kind, LineKind.DATA)
                    checked_rows += 1
        self.assertGreater(checked_rows, 0, f"{len(csv_files)} 个历史文件一行都没解析成功")


class MonitorTests(unittest.TestCase):
    def test_enhanced_status_distinguishes_link_and_sensor(self) -> None:
        monitor = HealthMonitor(offline_ms=1500, delayed_ms=500)
        packet = parse_serial_line(STATUS_LINE).payload
        monitor.update_status(packet, monotonic_now=10.0)
        self.assertEqual(monitor.nodes["wrist"].link_text, "在线")
        self.assertEqual(monitor.nodes["wrist"].sensor_text, "PPG、IMU 正常")
        self.assertEqual(monitor.nodes["wrist"].level, HealthLevel.GOOD)

    def test_stale_node_becomes_offline(self) -> None:
        monitor = HealthMonitor(offline_ms=1500, delayed_ms=500)
        packet = parse_serial_line(STATUS_LINE).payload
        monitor.update_status(packet, monotonic_now=10.0)
        monitor.refresh(monotonic_now=12.0)
        self.assertEqual(monitor.nodes["finger"].link_text, "离线")
        self.assertEqual(monitor.nodes["finger"].level, HealthLevel.ERROR)

    def test_enhanced_mode_still_detects_flat_ppg(self) -> None:
        monitor = HealthMonitor(flat_seconds=2.0)
        sample = parse_serial_line(SAMPLE_LINE).payload
        for index in range(40):
            monitor.update_sample(sample, monotonic_now=7.0 + index * 0.075)
        packet = parse_serial_line(STATUS_LINE).payload
        monitor.update_status(packet, monotonic_now=10.0)
        self.assertEqual(monitor.nodes["finger"].link_text, "在线")
        self.assertIn("未更新", monitor.nodes["finger"].sensor_text)
        self.assertGreaterEqual(monitor.nodes["finger"].change_age_ms, 2900)
        self.assertEqual(monitor.nodes["finger"].level, HealthLevel.ERROR)

        changed = replace(sample, finger=sample.finger + 1)
        monitor.update_sample(changed, monotonic_now=10.1)
        monitor.refresh(monotonic_now=10.1)
        self.assertEqual(monitor.nodes["finger"].sensor_text, "PPG 正常")
        self.assertEqual(monitor.nodes["finger"].change_age_ms, 0)
        # Recovery is held back until it proves stable, so a node hovering at a
        # threshold cannot flicker between states on every refresh.
        self.assertEqual(monitor.nodes["finger"].level, HealthLevel.ERROR)
        # The master keeps emitting @STATUS every 500 ms; feed one so the
        # effective age stays fresh while the recovery hold elapses.
        monitor.update_status(packet, monotonic_now=10.5)
        monitor.update_sample(changed, monotonic_now=10.8)
        monitor.refresh(monotonic_now=10.8)
        self.assertEqual(monitor.nodes["finger"].level, HealthLevel.GOOD)

    def test_legacy_slave_stuck_uses_time_since_last_change(self) -> None:
        monitor = HealthMonitor(flat_seconds=1.0)
        sample = parse_serial_line(SAMPLE_LINE).payload
        for index in range(25):
            monitor.update_sample(sample, monotonic_now=1.0 + index * 0.06)
        monitor.refresh(monotonic_now=2.5)
        finger = monitor.nodes["finger"]
        self.assertEqual(finger.link_text, "数据未更新")
        self.assertIn("1.5 秒", finger.sensor_text)
        self.assertEqual(finger.level, HealthLevel.ERROR)

        changed = replace(sample, finger=sample.finger + 3)
        monitor.update_sample(changed, monotonic_now=2.6)
        self.assertEqual(monitor.nodes["finger"].link_text, "数据更新中")
        self.assertEqual(monitor.nodes["finger"].change_age_ms, 0)

    def test_status_line_with_received_counts(self) -> None:
        old = parse_serial_line(STATUS_LINE).payload
        self.assertIsNone(old.nodes["finger"].received)
        new = parse_serial_line(STATUS_LINE + ",9,10,11,12").payload
        self.assertEqual(new.nodes["finger"].received, 9)
        self.assertEqual(new.nodes["wheel"].received, 12)
        with self.assertRaises(ValueError):
            parse_serial_line(STATUS_LINE + ",9,10")

    def test_packet_loss_over_the_last_seconds(self) -> None:
        monitor = HealthMonitor()

        def status(t, seq, received):
            line = f"@STATUS,1000,12,18,16,22,5,7,5,6,4060,3920,3750,3640,{seq},11,12,13,{received},11,12,13"
            monitor.update_status(parse_serial_line(line).payload, monotonic_now=t)

        # 0.5 秒发 22 个、收到 20 个：丢 2/22 ≈ 9.1%。
        for k in range(10):
            status(1.0 + 0.5 * k, 100 + 22 * k, 50 + 20 * k)
        self.assertAlmostEqual(monitor.nodes["finger"].loss_percent, 9.1, delta=0.1)
        self.assertIsNone(monitor.nodes["wrist"].loss_percent)      # 那一路计数没动
        # 从机重启：序号从头来，不能算出负数或者 100%。
        status(6.5, 3, 300)
        self.assertIsNone(monitor.nodes["finger"].loss_percent)
        self.assertEqual(packet_loss(100, 100), 0.0)
        self.assertIsNone(packet_loss(3, 3))

    def test_old_master_reports_no_loss(self) -> None:
        monitor = HealthMonitor()
        monitor.update_status(parse_serial_line(STATUS_LINE).payload, monotonic_now=1.0)
        self.assertIsNone(monitor.nodes["finger"].loss_percent)

    def _pinned(self, values: list[int], status: str | None = None) -> str:
        monitor = HealthMonitor(flat_seconds=1.0)
        sample = parse_serial_line(SAMPLE_LINE).payload
        if status is not None:
            monitor.update_status(parse_serial_line(status).payload, monotonic_now=0.9)
        for index in range(25):
            monitor.update_sample(replace(sample, finger=values[index % len(values)]),
                                  monotonic_now=1.0 + index * 0.06)
        monitor.refresh(monotonic_now=2.5)
        return monitor.nodes["finger"].sensor_text

    def test_pulse_sensor_pinned_at_top_plateau_counts_as_saturated(self) -> None:
        # 运放到不了 4095，顶部平台在 3313～3394。按 ≥4090 判的话贴顶永远报不出来。
        self.assertEqual(self._pinned([3340, 3341]), "PPG 达到量程边界")
        self.assertEqual(self._pinned([0, 1]), "PPG 达到量程边界")

    def test_max30102_readings_are_judged_on_their_own_scale(self) -> None:
        # 18 位读数十几万是正常的，不能按 4095 的量程判成饱和；顶到满量程才算。
        self.assertNotIn("量程", self._pinned([150000, 150420, 149800]))
        self.assertEqual(self._pinned([262143, 262142]), "PPG 达到量程边界")

    def test_sensor_type_comes_from_status_flags(self) -> None:
        monitor = HealthMonitor()
        line = "@STATUS,1000,12,18,16,22,9,7,5,6,4060,3920,3750,3640,10,11,12,13"
        monitor.update_status(parse_serial_line(line).payload, monotonic_now=1.0)
        self.assertEqual(monitor.ppg_sensor("finger"), MAX30102)
        self.assertEqual(monitor.ppg_sensor("wrist"), PULSE)

    def test_wrist_ppg_and_imu_have_independent_update_timers(self) -> None:
        monitor = HealthMonitor(flat_seconds=1.0)
        sample = parse_serial_line(SAMPLE_LINE).payload
        for index in range(25):
            changing_ppg = replace(sample, wrist=sample.wrist + index)
            monitor.update_sample(changing_ppg, monotonic_now=1.0 + index * 0.06)
        monitor.refresh(monotonic_now=2.5)
        wrist = monitor.nodes["wrist"]
        self.assertIn("IMU", wrist.sensor_text)
        self.assertIn("未更新", wrist.sensor_text)
        self.assertNotIn("PPG 已", wrist.sensor_text)
        self.assertEqual(wrist.level, HealthLevel.ERROR)

    def test_battery_curve(self) -> None:
        self.assertEqual(battery_percentage(3300), 0)
        self.assertEqual(battery_percentage(4200), 100)
        self.assertEqual(battery_percentage(3800), 60)
        self.assertIsNone(battery_percentage(None))


class RecordingTests(unittest.TestCase):
    def test_csv_recording(self) -> None:
        sample = parse_serial_line(SAMPLE_LINE).payload
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder()
            recorder.start(Path(temporary), "测试 对象/01", False)
            recorder.write_sample(sample)
            result = recorder.stop()
            self.assertEqual(result.row_count, 1)
            self.assertTrue(result.csv_path.exists())
            with result.csv_path.open("r", encoding="utf-8-sig", newline="") as handle:
                rows = list(csv.reader(handle))
            self.assertEqual(len(rows), 2)
            self.assertEqual(len(rows[0]), 21)
            self.assertEqual(rows[1][1], "1843")

    def test_safe_prefix(self) -> None:
        self.assertEqual(safe_prefix("  PPG / 受试者 01  "), "PPG_受试者_01")

    def test_selected_devices_control_csv_header_and_row(self) -> None:
        sample = parse_serial_line(SAMPLE_LINE).payload
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder()
            recorder.start(
                Path(temporary),
                "selected",
                False,
                selected_devices=("finger", "wheel"),
            )
            recorder.write_sample(sample)
            result = recorder.stop()
            with result.csv_path.open("r", encoding="utf-8-sig", newline="") as handle:
                rows = list(csv.reader(handle))
            self.assertEqual(
                rows[0],
                [
                    "timestamp(ms)",
                    "finger",
                    "wheel_ax",
                    "wheel_ay",
                    "wheel_az",
                    "wheel_gx",
                    "wheel_gy",
                    "wheel_gz",
                    "system_time",
                    "driver_name",
                    "other_name",
                    "environment",
                    "maneuver",
                ],
            )
            self.assertEqual(len(rows[1]), 13)


    def test_subject_names_are_written_into_every_row(self) -> None:
        sample = parse_serial_line(SAMPLE_LINE).payload
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder()
            recorder.start(
                Path(temporary), "subject", False,
                metadata={"driver": "张三", "other": "李四", "note": "市区"},
            )
            recorder.write_sample(sample)
            recorder.write_sample(sample)
            result = recorder.stop()
            with result.csv_path.open("r", encoding="utf-8-sig", newline="") as handle:
                rows = list(csv.reader(handle))
            header = rows[0]
            # "other" is the reference PPG channel, so the subject column must
            # not reuse that name.
            self.assertIn("other", header)
            self.assertIn("other_name", header)
            driver_at = header.index("driver_name")
            other_at = header.index("other_name")
            for row in rows[1:]:
                self.assertEqual(row[driver_at], "张三")
                self.assertEqual(row[other_at], "李四")

    def test_no_selected_device_is_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder()
            with self.assertRaises(ValueError):
                recorder.start(Path(temporary), "none", False, selected_devices=())

    def test_segment_names_and_empty_csv_cleanup(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder()
            recorder.start(Path(temporary), "ppg_imu_data", True, figure=None)
            csv_path = recorder.csv_path
            video_path = recorder.video_path
            self.assertIsNotNone(csv_path)
            self.assertIsNotNone(video_path)
            # CSV and video share one stem so a session's files sort together.
            self.assertEqual(video_path.stem, csv_path.stem)
            self.assertTrue(csv_path.name.startswith("ppg_imu_data_"))
            recorder.stop()
            self.assertFalse(csv_path.exists())


class RebuildTests(unittest.TestCase):
    """录屏重建：CSV 进去，帧序列出来。不碰 ffmpeg，只验数据到帧的映射。"""

    def _write(self, folder: Path, rows: int) -> Path:
        path = folder / "ppg_imu_data_2026-09-19_10-00-00.csv"
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow(
                ["timestamp(ms)", "finger", "wrist", "other", "system_time"]
            )
            for index in range(rows):
                writer.writerow([index * 48, 2000, 1900, 2100, "2026-09-19 10:00:00"])
        return path

    def test_loads_the_three_ppg_channels(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            path = self._write(Path(temporary), 50)
            timestamps, values, wall = load_session(path)
            self.assertEqual(timestamps.size, 50)
            self.assertEqual(set(values), {"finger", "wrist", "other"})
            self.assertEqual(timestamps[1] - timestamps[0], 48)
            self.assertEqual(wall[0], "2026-09-19 10:00:00")

    def test_video_length_matches_real_elapsed_time(self) -> None:
        """重建版是真实时长——原来的实时录屏因为掉帧会快约 1.6 倍。"""
        with tempfile.TemporaryDirectory() as temporary:
            path = self._write(Path(temporary), 1000)
            timestamps, _values, _wall = load_session(path)
            span_seconds = (timestamps[-1] - timestamps[0]) / 1000
            frames = int(span_seconds * REBUILD_FPS) + 1
            self.assertAlmostEqual(frames / REBUILD_FPS, span_seconds, delta=0.1)

    def test_missing_ppg_column_is_rejected_with_a_readable_reason(self) -> None:
        # 只勾了部分设备的采集画不出三路波形，要说清楚而不是抛 KeyError。
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "partial.csv"
            path.write_text("timestamp(ms),finger,system_time\n0,2000,x\n", encoding="utf-8")
            with self.assertRaises(ValueError) as caught:
                load_session(path)
            self.assertIn("wrist", str(caught.exception))


class EncodingCompatibilityTests(unittest.TestCase):
    """守住一个踩过的坑：重建出来的 MP4 必须是 QuickTime 能播的。

    曾经把 pix_fmt 改成 yuv444p，因为细线条画质确实好得多。但那会走
    High 4:4:4 Predictive profile，QuickTime Player 直接拒绝播放
    （AVAsset.isPlayable 为 false），界面上"播放重建录屏"就打不开了。
    当时用 AVAssetImageGenerator 取帧验证过"能解码"——那条路比播放宽松，
    结论是错的。
    """

    # QuickTime / AVFoundation 能播的像素格式。要加新的先用
    # AVAsset.isPlayable 验，别用取帧验。
    PLAYABLE = {"yuv420p"}

    def test_rebuild_encodes_to_a_quicktime_playable_pixel_format(self) -> None:
        options = list(OUTPUT_CODEC_OPTIONS)
        chosen = options[options.index("-pix_fmt") + 1]
        self.assertIn(
            chosen,
            self.PLAYABLE,
            f"{chosen} 不在已验证可播的格式里；yuv444p 画质更好但 QuickTime 打不开",
        )

    def test_encoder_command_uses_that_pixel_format(self) -> None:
        """常量要真的被用上，不然上面那条守了个寂寞。"""
        import inspect

        from ppg_collector import rebuild

        self.assertIn("OUTPUT_CODEC_OPTIONS", inspect.getsource(rebuild._encoder))


class LibraryTests(unittest.TestCase):
    """扫描历史采集：区分实时录屏和事后重建。"""

    def _session(self, root: Path, stamp: str, live: bool, rebuilt: bool) -> Path:
        folder = root / f"ppg_imu_data_{stamp}"
        folder.mkdir()
        stem = f"ppg_imu_data_{stamp}"
        (folder / f"{stem}.csv").write_text(
            "timestamp(ms),finger,system_time\n0,2000,x\n48,2001,x\n", encoding="utf-8"
        )
        if live:
            (folder / f"{stem}.mp4").write_bytes(b"x" * 64)
        if rebuilt:
            (folder / f"{stem}{REBUILT_SUFFIX}").write_bytes(b"x" * 128)
            (folder / f"{stem}{REBUILT_SUFFIX[:-4]}{MAPPING_SUFFIX}").write_text(
                "frame,video_seconds,timestamp(ms),system_time\n0,0.0,0,x\n",
                encoding="utf-8",
            )
        return folder

    def test_live_and_rebuilt_recordings_coexist(self) -> None:
        """两份是不同的文件，重建不覆盖实时录的那份。"""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            self._session(root, "2026-09-19_10-00-00", live=True, rebuilt=True)
            self._session(root, "2026-09-19_11-00-00", live=True, rebuilt=False)
            self._session(root, "2026-09-19_12-00-00", live=False, rebuilt=True)
            self._session(root, "2026-09-19_13-00-00", live=False, rebuilt=False)
            found = {s.csv_path.parent.name: s for s in scan_sessions(root)}
            self.assertEqual(len(found), 4)

            both = found["ppg_imu_data_2026-09-19_10-00-00"]
            self.assertIsNotNone(both.video_path)
            self.assertIsNotNone(both.rebuilt_path)
            self.assertNotEqual(both.video_path, both.rebuilt_path)
            self.assertTrue(both.is_rebuilt)
            self.assertEqual(both.rebuilt_text, "是")
            # 两份都要算进占用空间。
            self.assertEqual(both.video_bytes, 64 + 128)

            live_only = found["ppg_imu_data_2026-09-19_11-00-00"]
            self.assertIsNotNone(live_only.video_path)
            self.assertIsNone(live_only.rebuilt_path)
            self.assertEqual(live_only.rebuilt_text, "—")

            rebuilt_only = found["ppg_imu_data_2026-09-19_12-00-00"]
            self.assertIsNone(rebuilt_only.video_path)
            self.assertIsNotNone(rebuilt_only.rebuilt_path)
            self.assertEqual(rebuilt_only.rebuilt_text, "是")

            self.assertEqual(found["ppg_imu_data_2026-09-19_13-00-00"].rebuilt_text, "—")

    def test_rebuilt_video_is_not_mistaken_for_the_live_one(self) -> None:
        # _重建.mp4 的时间戳和实时录的一样，按戳匹配会认错。
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            self._session(root, "2026-09-19_12-00-00", live=False, rebuilt=True)
            session = scan_sessions(root)[0]
            self.assertIsNone(session.video_path, "重建的那份被当成实时录屏了")

    def test_deleting_the_rebuilt_video_counts_as_never_rebuilt(self) -> None:
        # 用户明确要求：重建过又把文件删了，就该显示成没重建过。
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            folder = self._session(root, "2026-09-19_10-00-00", live=True, rebuilt=True)
            next(folder.glob(f"*{REBUILT_SUFFIX}")).unlink()
            session = scan_sessions(root)[0]
            self.assertFalse(session.is_rebuilt)
            self.assertEqual(session.rebuilt_text, "—")
            # 实时录的那份不受影响。
            self.assertIsNotNone(session.video_path)

    def test_only_the_csv_named_after_its_folder_is_a_session(self) -> None:
        # 标注时间段表、帧时间对照表，以及人自己丢进去的表，都不该被列成采集。
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            folder = self._session(root, "2026-09-19_10-00-00", live=True, rebuilt=True)
            stem = folder.name
            (folder / f"{stem}{LABELS_SUFFIX}").write_text("group,label\n", encoding="utf-8")
            (folder / "我的笔记_2026-09-19_10-00-00.csv").write_text("a\n", encoding="utf-8")
            (folder / f"{stem}{REPORT_SUFFIX}").write_text("label\n", encoding="utf-8")
            sessions = scan_sessions(root)
            self.assertEqual([s.csv_path.name for s in sessions], [f"{stem}.csv"])

    def test_mapping_table_is_not_listed_as_its_own_session(self) -> None:
        # 对照表也是 .csv，早先它让每一次重建过的采集在列表里出现两次。
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            self._session(root, "2026-09-19_10-00-00", live=True, rebuilt=True)
            self.assertEqual(len(scan_sessions(root)), 1)


class RebuildAvailabilityTests(unittest.TestCase):
    """什么时候允许生成波形录屏。不建界面，只验判断逻辑。"""

    class _Fake:
        """够 _can_rebuild 用的最小 SessionFile 替身。"""

        def __init__(self, columns, video=False, rebuilt=False):
            self.columns = columns
            self.video_path = Path("v.mp4") if video else None
            self.rebuilt_path = Path("v_重建.mp4") if rebuilt else None

        @property
        def is_rebuilt(self):
            return self.rebuilt_path is not None

    FULL = ("timestamp(ms)", "finger", "wrist", "other", "system_time")
    PARTIAL = ("timestamp(ms)", "finger", "system_time")

    def _can(self, sessions, busy=False, ffmpeg="/usr/bin/ffmpeg"):
        from ppg_collector.app import PPGCollectorApp

        app = PPGCollectorApp.__new__(PPGCollectorApp)   # 不起界面
        app.rebuild_thread = object() if busy else None
        app.ffmpeg_path = ffmpeg
        return PPGCollectorApp._can_rebuild(app, sessions)

    def test_existing_video_does_not_block_generating(self) -> None:
        # 实时录的那些恰恰最该重建——掉帧导致播放比真实快，时间轴对不上。
        self.assertTrue(self._can([self._Fake(self.FULL, video=True)]))

    def test_already_rebuilt_can_be_rebuilt_again(self) -> None:
        # 允许，但界面会在确认框里问"已经重建过，要覆盖吗"。
        self.assertTrue(self._can([self._Fake(self.FULL, video=True, rebuilt=True)]))

    def test_partial_device_selection_cannot_draw_three_channels(self) -> None:
        self.assertFalse(self._can([self._Fake(self.PARTIAL)]))

    def test_blocked_while_another_rebuild_runs(self) -> None:
        self.assertFalse(self._can([self._Fake(self.FULL)], busy=True))

    def test_blocked_without_ffmpeg(self) -> None:
        self.assertFalse(self._can([self._Fake(self.FULL)], ffmpeg=None))

    def test_multi_selection_is_not_supported(self) -> None:
        self.assertFalse(self._can([self._Fake(self.FULL), self._Fake(self.FULL)]))
        self.assertFalse(self._can([]))


class LabelTests(unittest.TestCase):
    """实时标注：两条轨道、按行切时间段、撤销、超时。"""

    def _feed(self, labels: SessionLabels, rows: range) -> list[tuple[str, ...]]:
        return [labels.on_row(row, row * 48, f"t{row}") for row in rows]

    def test_environment_persists_and_clicking_it_again_does_not_clear_it(self) -> None:
        labels = SessionLabels()
        labels.press(ENVIRONMENT, "平直路", 0.0)
        self.assertIsNone(labels.press(ENVIRONMENT, "平直路", 1.0))   # 手抖多点一下
        written = self._feed(labels, range(1, 6))
        self.assertTrue(all(row[0] == "平直路" for row in written))

    def test_maneuver_starts_on_click_and_ends_on_second_click(self) -> None:
        labels = SessionLabels()
        self._feed(labels, range(1, 31))
        labels.press(MANEUVER, "左转", 0.0)
        middle = self._feed(labels, range(31, 51))
        labels.press(MANEUVER, "左转", 5.0)
        after = self._feed(labels, range(51, 51 + PAD_ROWS + 5))
        self.assertEqual([row[1] for row in middle], ["左转"] * 20)
        # 点了结束之后再多标半秒，然后才是空的。
        self.assertEqual([row[1] for row in after], ["左转"] * PAD_ROWS + [""] * 5)

    def test_maneuver_is_padded_half_a_second_on_both_sides(self) -> None:
        labels = SessionLabels()
        self._feed(labels, range(1, 31))
        labels.press(MANEUVER, "急刹", 0.0)
        self._feed(labels, range(31, 41))
        labels.press(MANEUVER, "急刹", 1.0)
        self._feed(labels, range(41, 61))
        labels.finish()
        segment = labels.segments()[0]
        self.assertEqual((segment.first_row, segment.last_row), (31 - PAD_ROWS, 40 + PAD_ROWS))
        self.assertEqual(segment.first_time, f"t{31 - PAD_ROWS}")
        # 往前补的那几行已经按"没标签"写进 CSV 了，停止时要重写。
        self.assertTrue(labels.needs_rewrite)

    def test_padding_never_reaches_before_the_first_row(self) -> None:
        labels = SessionLabels()
        self._feed(labels, range(1, 4))
        labels.press(MANEUVER, "左转", 0.0)
        self._feed(labels, range(4, 8))
        labels.finish()
        self.assertEqual(labels.segments()[0].first_row, 1)

    def test_close_maneuvers_split_the_gap_instead_of_overlapping(self) -> None:
        labels = SessionLabels()
        self._feed(labels, range(1, 31))
        labels.press(MANEUVER, "左变道", 0.0)
        self._feed(labels, range(31, 51))
        labels.press(MANEUVER, "左变道", 1.0)        # 第 50 行之后点结束
        self._feed(labels, range(51, 55))             # 只隔 4 行
        labels.press(MANEUVER, "右变道", 2.0)
        self._feed(labels, range(55, 75))
        labels.finish()
        first, second = [s for s in labels.segments() if s.group == MANEUVER]
        self.assertEqual(first.last_row + 1, second.first_row, "两段之间不该有空隙也不该重叠")
        self.assertEqual(first.last_row, (50 + 55) // 2)

    def test_direct_switch_is_not_padded_into_the_previous_maneuver(self) -> None:
        labels = SessionLabels()
        labels.press(MANEUVER, "左变道", 0.0)
        self._feed(labels, range(1, 21))
        labels.press(MANEUVER, "右变道", 1.0)
        self._feed(labels, range(21, 41))
        labels.finish()
        first, second = labels.segments()
        self.assertEqual((first.last_row, second.first_row), (20, 21))

    def test_timed_out_maneuver_is_not_padded_after(self) -> None:
        labels = SessionLabels()
        labels.press(MANEUVER, "掉头", 0.0)
        self._feed(labels, range(1, 6))
        labels.expire(MANEUVER_TIMEOUT_S)
        self.assertEqual(self._feed(labels, range(6, 8)), [("", ""), ("", "")])

    def test_environment_is_never_padded(self) -> None:
        labels = SessionLabels()
        self._feed(labels, range(1, 31))
        labels.press(ENVIRONMENT, "颠簸", 0.0)
        self._feed(labels, range(31, 41))
        labels.finish()
        self.assertEqual(labels.segments()[0].first_row, 31)

    def test_clicking_another_maneuver_switches_directly(self) -> None:
        labels = SessionLabels()
        labels.press(MANEUVER, "左变道", 0.0)
        self._feed(labels, range(1, 4))
        labels.press(MANEUVER, "右变道", 3.0)
        self._feed(labels, range(4, 6))
        labels.finish()
        found = [(s.label, s.first_row, s.last_row) for s in labels.segments()]
        self.assertEqual(found, [("左变道", 1, 3), ("右变道", 4, 5)])

    def test_the_two_tracks_are_independent(self) -> None:
        labels = SessionLabels()
        labels.press(ENVIRONMENT, "平直路", 0.0)
        labels.press(MANEUVER, "左转", 0.0)
        self.assertEqual(self._feed(labels, range(1, 2)), [("平直路", "左转")])
        labels.press(MANEUVER, "左转", 1.0)
        rows = self._feed(labels, range(2, 3 + PAD_ROWS))
        self.assertEqual(rows[-1], ("平直路", ""))
        self.assertTrue(all(environment == "平直路" for environment, _ in rows))

    def test_forgotten_maneuver_times_out_and_is_flagged(self) -> None:
        labels = SessionLabels()
        labels.press(MANEUVER, "掉头", 0.0)
        self._feed(labels, range(1, 4))
        self.assertEqual(labels.expire(MANEUVER_TIMEOUT_S - 1), [])
        self.assertEqual(labels.expire(MANEUVER_TIMEOUT_S), ["掉头"])
        self.assertEqual(self._feed(labels, range(4, 5)), [("", "")])
        segment = labels.segments()[0]
        self.assertTrue(segment.timed_out)
        self.assertEqual(segment.last_row, 3)

    def test_waiting_at_a_light_gets_a_longer_timeout(self) -> None:
        # 一个红灯常常一两分钟，30 秒就收掉的话几乎每次都会被当成忘了点结束。
        labels = SessionLabels()
        labels.press(MANEUVER, WAITING_LABEL, 0.0)
        self._feed(labels, range(1, 4))
        self.assertEqual(labels.expire(MANEUVER_TIMEOUT_S + 60), [])
        self.assertEqual(labels.expire(maneuver_timeout(WAITING_LABEL)), [WAITING_LABEL])
        self.assertTrue(labels.segments()[0].timed_out)
        self.assertEqual(maneuver_timeout("左转"), MANEUVER_TIMEOUT_S)
        self.assertIn(WAITING_LABEL, DEFAULT_MANEUVER_LABELS)

    def test_undo_restores_the_previous_label_and_rewrites_the_csv(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder()
            recorder.start(Path(temporary), "undo", False)
            sample = parse_serial_line(SAMPLE_LINE).payload
            labels = SessionLabels()

            def write(count: int) -> None:
                for _ in range(count):
                    row = recorder.row_count + 1
                    recorder.write_sample(
                        sample, labels.on_row(row, row * 48, sample.system_time)
                    )

            labels.press(ENVIRONMENT, "平直路", 0.0)
            write(3)
            labels.press(ENVIRONMENT, "颠簸", 1.0)       # 点错了
            write(2)
            self.assertEqual(labels.undo(), "切到 颠簸")
            write(2)
            labels.finish()
            result = recorder.stop()

            self.assertTrue(labels.needs_rewrite)
            changed = rewrite_label_columns(result.csv_path, labels.segments())
            self.assertEqual(changed, 2)
            with result.csv_path.open(encoding="utf-8", newline="") as handle:
                rows = list(csv.reader(handle))
            column = rows[0].index("environment")
            self.assertEqual([row[column] for row in rows[1:]], ["平直路"] * 7)
            self.assertEqual(
                [(s.label, s.first_row, s.last_row) for s in labels.segments()],
                [("平直路", 1, 7)],
            )

    def test_labels_file_lists_segments_with_times(self) -> None:
        labels = SessionLabels()
        labels.press(ENVIRONMENT, "颠簸", 0.0)
        labels.press(MANEUVER, "急刹", 0.0)
        self._feed(labels, range(1, 3))
        labels.finish()
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / f"x{LABELS_SUFFIX}"
            write_labels_file(path, labels.segments())
            with path.open(encoding="utf-8", newline="") as handle:
                rows = list(csv.reader(handle))
        self.assertEqual(rows[0][:4], ["group", "label", "start_time", "end_time"])
        self.assertEqual([row[1] for row in rows[1:]], ["颠簸", "急刹"])
        self.assertEqual(rows[1][2:4], ["t1", "t2"])
        summary = summarize(labels.segments())
        self.assertEqual(summary["environment"]["颠簸"]["segments"], 1)
        self.assertEqual(summary["timed_out"], 0)

    def test_label_list_accepts_common_separators(self) -> None:
        self.assertEqual(
            parse_label_list("颠簸、多弯,拥堵，平直路  颠簸"),
            ["颠簸", "多弯", "拥堵", "平直路"],
        )


def _rotate(v, k, degrees):
    import numpy as np
    t = np.radians(degrees)
    return v * np.cos(t) + np.cross(k, v) * np.sin(t) + k * (k @ v) * (1 - np.cos(t))


class SteeringTests(unittest.TestCase):
    """方向盘转角：用一个已知装法合成重力读数，看能不能还原回来。"""

    RATE = 1000 / 48

    def setUp(self) -> None:
        import numpy as np
        # 9-30 那几趟实测的转向柱方向
        self.axis = np.array([-0.44, 0.32, 0.84]) / np.linalg.norm([-0.44, 0.32, 0.84])
        self.center = np.array([0.1, -0.95, 0.25]) / np.linalg.norm([0.1, -0.95, 0.25])

    def accel(self, angles, noise=8.0, seed=0):
        import numpy as np
        rng = np.random.default_rng(seed)
        g = np.array([_rotate(self.center, self.axis, -a) for a in angles]) * 2048
        return g + rng.normal(0, noise, g.shape)

    def ramp(self, a, b, seconds):
        import numpy as np
        return list(np.linspace(a, b, int(seconds * self.RATE)))

    def hold(self, a, seconds):
        return [a] * int(seconds * self.RATE)

    def wobble(self, level, seconds, amplitude):
        """手扶着方向盘停在某个位置，慢慢晃。"""
        import numpy as np
        n = int(seconds * self.RATE)
        return list(level + amplitude * np.sin(2 * np.pi * np.arange(n) / self.RATE))

    def sweep(self, left=520, right=510, first_center=0.0, second_center=0.0, shake=0.0):
        """左打满 → 回正 → 右打满 → 回正。"""
        return (self.hold(0, 1) + self.ramp(0, left, 2) + self.hold(left, 2)
                + self.ramp(left, first_center, 2) + self.wobble(first_center, 2.5, shake)
                + self.ramp(first_center, -right, 2.5) + self.hold(-right, 2)
                + self.ramp(-right, second_center, 2) + self.wobble(second_center, 2.5, shake))

    def turn(self, peak, up=3, keep=2, down=3):
        return self.ramp(0, peak, up) + self.hold(peak, keep) + self.ramp(peak, 0, down)

    def calibrate(self, **kwargs):
        wizard = CalibrationWizard()
        for x, y, z in self.accel(self.sweep(**kwargs)):
            wizard.feed(x, y, z)
        return wizard

    def test_wizard_recovers_mounting_and_lock_angles(self) -> None:
        import numpy as np
        wizard = self.calibrate()
        self.assertEqual(wizard.step, "done")
        calibration = wizard.result
        self.assertAlmostEqual(calibration.left_lock_deg, 520, delta=3)
        self.assertAlmostEqual(calibration.right_lock_deg, 510, delta=3)
        self.assertLess(wizard.center_spread, 3)
        error = np.degrees(np.arccos(abs(np.dot(calibration.axis, self.axis))))
        self.assertLess(error, 1.0)
        self.assertEqual(wizard.warnings, [])

    def test_drawn_wheel_turns_the_same_way_as_the_real_one(self) -> None:
        from ppg_collector.wheel_gauge import rotate
        # 往左打 90°：顶上的标记转到左边，3 点钟的辐条转到正上方。
        x, y = rotate(0, 0, 1, 0, 90)
        self.assertAlmostEqual(x, -1); self.assertAlmostEqual(y, 0)
        x, y = rotate(0, 0, 1, 90, 90)
        self.assertAlmostEqual(x, 0); self.assertAlmostEqual(y, -1)
        # 往右打：标记到右边。
        self.assertAlmostEqual(rotate(0, 0, 1, 0, -90)[0], 1)

    def test_wizard_follows_the_sample_interval(self) -> None:
        # 烧成 96 ms 一行：同样的动作行数只有一半，向导要按秒判断，照样走完。
        self.RATE = 1000 / 96
        wizard = CalibrationWizard(96)
        for x, y, z in self.accel(self.sweep()):
            wizard.feed(x, y, z)
        self.assertEqual(wizard.step, "done")
        self.assertAlmostEqual(wizard.result.left_lock_deg, 520, delta=4)
        self.assertEqual((wizard.still_window, wizard.hold_rows), (10, 5))

    def test_wizard_warns_when_not_turned_to_full_lock(self) -> None:
        wizard = self.calibrate(left=120, right=110)
        self.assertTrue(any("没打满" in w for w in wizard.warnings), wizard.warnings)

    def test_wizard_notices_when_the_wheel_imu_is_silent(self) -> None:
        wizard = CalibrationWizard()
        for _ in range(40):
            wizard.feed(0, 0, 0)
        self.assertTrue(wizard.no_signal)
        self.assertEqual(wizard.step, "left")

    def test_wizard_does_not_finish_until_the_wheel_is_back_near_center(self) -> None:
        wizard = CalibrationWizard()
        sequence = (self.hold(0, 1) + self.ramp(0, 520, 2) + self.hold(520, 2)
                    + self.ramp(520, 0, 2) + self.hold(0, 2.5)
                    + self.ramp(0, -510, 2.5) + self.hold(-510, 2)
                    + self.ramp(-510, -200, 1) + self.hold(-200, 4))   # 停在 -200°，没回来
        for x, y, z in self.accel(sequence):
            wizard.feed(x, y, z)
        self.assertEqual(wizard.step, "return")
        self.assertAlmostEqual(wizard.off_center, -200, delta=10)

    def test_imperfect_and_shaky_centering_is_accepted(self) -> None:
        """人手回正不会很准，也停不稳：偏几度、晃几度都该照常完成。"""
        wizard = self.calibrate(first_center=8, second_center=-6, shake=3)
        self.assertEqual(wizard.step, "done")
        self.assertEqual(wizard.warnings, [])
        self.assertAlmostEqual(wizard.center_spread, 14, delta=2)
        # 零点取两次回正的平均（+1°），满舵是相对它量的。
        self.assertAlmostEqual(wizard.result.left_lock_deg, 519, delta=3)
        self.assertAlmostEqual(wizard.result.right_lock_deg, 511, delta=3)

    def test_two_centers_far_apart_are_flagged(self) -> None:
        wizard = self.calibrate(first_center=15, second_center=-15)
        self.assertTrue(any("没摆正" in w for w in wizard.warnings), wizard.warnings)

    def test_fidgeting_before_starting_is_not_taken_as_a_step(self) -> None:
        wizard = CalibrationWizard()
        for x, y, z in self.accel(self.wobble(0, 2, 20) + self.sweep()):
            wizard.feed(x, y, z)
        self.assertEqual(wizard.step, "done")
        self.assertAlmostEqual(wizard.result.left_lock_deg, 520, delta=3)

    def test_calibration_survives_a_round_trip_through_settings(self) -> None:
        calibration = self.calibrate().result
        restored = SteeringCalibration.from_dict(calibration.to_dict())
        self.assertEqual(restored, calibration)
        self.assertIsNone(SteeringCalibration.from_dict({"axis": [1, 0]}))

    def test_angle_is_absolute_so_a_long_drive_does_not_drift(self) -> None:
        import numpy as np
        calibration = self.calibrate().result
        drive = []
        for _ in range(20):                       # 20 次转弯夹在直行中间
            drive += self.hold(0, 20) + self.turn(450)
        drive += self.hold(0, 20)
        angle = calibration.angles(self.accel(drive, noise=40, seed=5))
        truth = np.array(drive)
        self.assertLess(np.median(np.abs(angle - truth)), 3)
        tail = truth == 0
        self.assertLess(abs(np.median(angle[-200:][tail[-200:]])), 3, "开到最后基线漂了")

    def test_a_miscounted_revolution_is_fixed_by_the_next_straight(self) -> None:
        import numpy as np
        straight = int(10 * self.RATE)
        # 第二段直行被数成了 +360°（数错一圈），中间夹着一次真实的 400° 转弯
        turn = np.array(self.turn(400))
        angle = np.concatenate([np.zeros(straight), turn, np.full(straight, 360.0)])
        wrapped = (angle + 180) % 360 - 180
        fixed = recenter(angle, wrapped)
        self.assertLess(np.max(np.abs(fixed[-straight:])), 1)
        self.assertAlmostEqual(float(np.max(fixed[straight:straight + len(turn)])), 400, delta=1)

    def test_live_tracker_follows_the_wheel(self) -> None:
        calibration = self.calibrate().result
        tracker = SteeringTracker(calibration)
        for x, y, z in self.accel(self.hold(0, 2) + self.ramp(0, -300, 2) + self.hold(-300, 1)):
            reading = tracker.update(x, y, z)
        self.assertAlmostEqual(reading, -300, delta=5)

    def _drive_csv(self, folder: Path) -> tuple[Path, dict, list[str]]:
        plan, truth = [], {}

        def add(name, sequence):
            truth[name] = (len(plan), len(plan) + len(sequence) - 1)
            plan.extend(sequence)

        add("直1", self.hold(0, 10)); add("左转", self.turn(450)); add("直2", self.hold(0, 10))
        add("右转", self.turn(-420)); add("直3", self.hold(0, 10))
        add("左变道", self.ramp(0, 40, 1.5) + self.ramp(40, 0, 1.5)); add("直4", self.hold(0, 10))
        add("漏标", self.turn(-380)); add("直5", self.hold(0, 8))
        manual = [""] * len(plan)

        def label(name, segment, start_lag, end_lag):
            first, last = truth[segment]
            for i in range(first + int(start_lag * self.RATE), last + int(end_lag * self.RATE) + 1):
                manual[i] = name

        label("左转", "左转", 1.0, 1.5)       # 晚按 1 秒、晚结束 1.5 秒
        label("左转", "右转", 0.8, 0.5)       # 实际是右转，按成了左转
        label("左变道", "左变道", 0.5, 0.5)
        path = folder / "drive.csv"
        columns = list(CSV_COLUMNS)
        at = {name: i for i, name in enumerate(columns)}
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow(columns)
            for i, (a, m) in enumerate(zip(self.accel(plan, noise=40, seed=3), manual)):
                row = [""] * len(columns)
                row[at["timestamp(ms)"]] = i * 48
                for key, value in zip(("wheel_ax", "wheel_ay", "wheel_az"), a):
                    row[at[key]] = f"{value:.0f}"
                row[at["system_time"]] = f"t{i}"
                row[at["maneuver"]] = m
                writer.writerow(row)
        return path, truth, manual

    def test_label_calibration_snaps_flags_and_reports(self) -> None:
        calibration = self.calibrate().result
        with tempfile.TemporaryDirectory() as temporary:
            path, truth, manual = self._drive_csv(Path(temporary))
            report = calibrate_labels(path, calibration)

            by_status = {(c.label, c.status.split("：")[0]) for c in report.checks}
            self.assertIn(("左转", "已对齐"), by_status)
            self.assertIn(("左转", "方向不符"), by_status)
            self.assertIn(("左变道", "原样保留"), by_status)

            aligned = report.aligned[0]
            first, last = truth["左转"]
            self.assertLess(abs(aligned.new_first - first) / self.RATE, 0.3)
            self.assertLess(abs(aligned.new_last - last) / self.RATE, 0.3)
            # 按反方向的那次有人标过，不能再算成漏标；真正没标的那次要报出来。
            self.assertEqual(len(report.missed), 1)
            self.assertLess(report.missed[0].peak_deg, -300)

            with path.open(encoding="utf-8", newline="") as handle:
                rows = list(csv.reader(handle))
            header = rows[0]
            self.assertEqual(header[-2:], list(CALIBRATED_COLUMNS))
            self.assertEqual([r[header.index("maneuver")] for r in rows[1:]], manual,
                             "原始标注被改了")
            self.assertTrue(report.report_path.is_file())

            calibrate_labels(path, calibration)          # 再跑一次：列是替换，不是越加越多
            with path.open(encoding="utf-8", newline="") as handle:
                self.assertEqual(len(next(csv.reader(handle))), len(header))


class SensorTests(unittest.TestCase):
    RATE = 1000 / 48

    def pulse(self, seconds: float, dc: float, amplitude: float, drift: float = 0.0) -> np.ndarray:
        t = np.arange(int(seconds * self.RATE)) / self.RATE
        return dc + drift * t / seconds + amplitude * np.sin(2 * np.pi * 1.2 * t)

    def test_flags_and_values_tell_the_sensor(self) -> None:
        self.assertIsNone(sensor_from_flags(None))
        self.assertEqual(sensor_from_flags(0x01), PULSE)
        self.assertEqual(sensor_from_flags(0x01 | FLAG_SENSOR_MAX30102), MAX30102)
        self.assertEqual(sensor_from_values([1800, 150000]), MAX30102)
        self.assertIsNone(sensor_from_values([0, 4095]))

    def test_rails_depend_on_the_sensor(self) -> None:
        self.assertTrue(all_pinned(PULSE, [3340, 3390]))
        self.assertFalse(all_pinned(PULSE, [1800, 3390]))
        self.assertFalse(all_pinned(MAX30102, [150000, 151000]))
        self.assertTrue(all_pinned(MAX30102, [262143] * 3))
        # MAX30102 读到 0 是没接好，由固件清 PPG_OK 来报，不算饱和。
        self.assertFalse(all_pinned(MAX30102, [0, 0]))

    def test_max30102_is_drawn_dc_removed_in_the_middle_of_the_plot(self) -> None:
        raw = self.pulse(19, dc=80000, amplitude=300, drift=3000)
        shown = display_values(MAX30102, raw)
        self.assertTrue(np.all((shown > 0) & (shown < 4095)))
        self.assertAlmostEqual(float(np.median(shown)), 2048, delta=60)
        self.assertAlmostEqual(float(np.percentile(shown, 95) - np.percentile(shown, 5)), 600, delta=90)
        # Pulse Sensor 原样画。
        analog = self.pulse(5, dc=1900, amplitude=400)
        self.assertTrue(np.array_equal(display_values(PULSE, analog), analog))

    def test_correlation_sees_the_pulse_not_the_drift(self) -> None:
        # 两路同一个脉搏，但直流不同、各自往不同方向漂：去直流后才看得出是一个人。
        finger = self.pulse(3, dc=90000, amplitude=400, drift=4000)
        wrist = self.pulse(3, dc=40000, amplitude=80, drift=-1500)
        raw = np.corrcoef(finger, wrist)[0, 1]
        cleaned = np.corrcoef(comparable(MAX30102, finger), comparable(MAX30102, wrist))[0, 1]
        self.assertLess(raw, 0)
        self.assertGreater(cleaned, 0.9)

    def test_rebuild_knows_the_sensor_of_each_channel(self) -> None:
        values = {"finger": np.array([150000.0, 151000.0]), "wrist": np.array([1800.0, 2100.0]),
                  "other": np.array([0.0, 0.0])}
        with tempfile.TemporaryDirectory() as tmp:
            csv_path = Path(tmp) / "x.csv"
            # 旧采集没有 session.json：看读数。
            self.assertEqual(session_sensors(csv_path, values),
                             {"finger": MAX30102, "wrist": PULSE, "other": PULSE})
            (Path(tmp) / "session.json").write_text(
                json.dumps({"ppg_sensors": {"other": MAX30102}}), encoding="utf-8")
            self.assertEqual(session_sensors(csv_path, values)["other"], MAX30102)


class TimingTests(unittest.TestCase):
    """采样间隔是烧录时定的；凡是按秒算的窗口都要跟着实际间隔走。"""

    def test_rows_and_interval(self) -> None:
        self.assertEqual(rows_for(0.5), 10)            # 48 ms 时和原来一样
        self.assertEqual(rows_for(0.5, 96), 5)
        self.assertEqual(rows_for(0.01, 96), 1)
        self.assertEqual(interval_from_timestamps([0, 32, 64, 96, 160, 192]), 32)
        self.assertEqual(interval_from_timestamps([5]), 48)

    def test_label_padding_is_half_a_second_at_any_rate(self) -> None:
        labels = SessionLabels(rows_for(MANEUVER_PAD_S, 96))
        times = [(i * 96, f"t{i}") for i in range(1, 30)]
        for row, (ms, when) in enumerate(times[:20], start=1):
            labels.on_row(row, ms, when)
        labels.press(MANEUVER, "左转", 0.0)
        labels.on_row(21, 21 * 96, "t21")
        [segment] = labels.segments()
        self.assertEqual(21 - segment.first_row, 5)    # 5 行 × 96 ms = 0.48 s

    def test_duration_comes_from_master_timestamps(self) -> None:
        sample = parse_serial_line(SAMPLE_LINE).payload
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder()
            recorder.start(Path(temporary), "间隔", False)
            for i in range(51):
                recorder.write_sample(replace(sample, timestamp_ms=1000 + 96 * i))
            recorder.stop()
            meta = json.loads((recorder.session_directory / "session.json").read_text(encoding="utf-8"))
        self.assertEqual(meta["duration_seconds"], 4.8)
        self.assertEqual(meta["sample_interval_ms"], 96)


class ViewerTests(unittest.TestCase):
    """数据查看页：读一次采集、按勾选画子图、放大后换回原始分辨率。"""

    def _session(self, directory: Path) -> Path:
        sample = parse_serial_line(SAMPLE_LINE).payload
        recorder = SessionRecorder()
        recorder.start(directory, "viewer", False)
        for i in range(400):
            maneuver = "左转" if 100 <= i < 150 else ""
            recorder.write_sample(
                replace(sample, timestamp_ms=1000 + 48 * i, finger=2000 + int(500 * np.sin(i / 3))),
                ("平直路", maneuver),
            )
        recorder.stop()
        return recorder.csv_path

    def test_decimate_keeps_peaks_and_limits_points(self) -> None:
        from ppg_collector.viewer import decimate
        x = np.arange(100_000, dtype=float)
        y = np.sin(x / 50)
        y[51_234] = 9.0                                  # 一个尖峰
        dx, dy = decimate(x, y, 4000)
        self.assertLessEqual(dx.size, 4100)
        self.assertEqual(dy.max(), 9.0)
        self.assertTrue(np.all(np.diff(dx) >= 0))
        small = np.arange(10.0)
        self.assertIs(decimate(small, small)[0], small)

    def test_session_is_read_with_labels(self) -> None:
        from ppg_collector.viewer import SIGNAL_BY_KEY, load_session_data
        with tempfile.TemporaryDirectory() as temporary:
            data = load_session_data(self._session(Path(temporary)))
        self.assertAlmostEqual(data.seconds[-1], 399 * 0.048, places=3)
        self.assertTrue(data.has(SIGNAL_BY_KEY["finger"]))
        self.assertTrue(data.has(SIGNAL_BY_KEY["wheel_acc"]))
        [(start, end, label)] = data.labels[MANEUVER]
        self.assertEqual(label, "左转")
        self.assertAlmostEqual(start, 100 * 0.048, places=3)
        self.assertAlmostEqual(end, 150 * 0.048, places=3)
        # 这次采集时方向盘没校准：没有转角，说得出为什么。
        self.assertFalse(data.has(SIGNAL_BY_KEY["steering"]))
        self.assertIn("没校准", data.steering_note)

    def test_imu_axes_can_be_picked_and_split(self) -> None:
        from ppg_collector.viewer import build_panels, load_session_data
        with tempfile.TemporaryDirectory() as temporary:
            data = load_session_data(self._session(Path(temporary)))
        selection = {"finger": {""}, "wrist_acc": {"x", "y", "z"}, "wheel_gyro": {"z"}, "steering": {""}}
        together = build_panels(data, selection, split_axes=False)
        # 没校准的方向盘转角画不了，自动跳过。
        self.assertEqual([p.title for p in together], ["Finger PPG", "Wrist acc", "Wheel gyro"])
        self.assertEqual(len(together[1].series), 3)
        split = build_panels(data, selection, split_axes=True)
        self.assertEqual([p.title for p in split],
                         ["Finger PPG", "Wrist acc x", "Wrist acc y", "Wrist acc z", "Wheel gyro z"])
        # 分开画颜色不变：x 蓝 y 橙 z 绿，分开了也认得出是哪个轴。
        self.assertEqual([p.series[0][2] for p in split[1:4]], ["#1f77b4", "#ff7f0e", "#2ca02c"])
        # mag：三轴合成量，勾上才画。
        with_mag = build_panels(data, {"wrist_acc": {"mag"}, "wheel_gyro": {"x", "mag"}}, split_axes=True)
        self.assertEqual([p.title for p in with_mag], ["Wrist acc mag", "Wheel gyro x", "Wheel gyro mag"])
        magnitude = data.series(with_mag[0].series[0][0])
        expected = np.sqrt(sum(data.columns[c] ** 2 for c in ("wrist_ax", "wrist_ay", "wrist_az")))
        self.assertTrue(np.allclose(magnitude, expected))
        together = build_panels(data, {"wheel_gyro": {"x", "y", "z", "mag"}}, split_axes=False)
        self.assertEqual([name for _c, name, _col in together[0].series], ["x", "y", "z", "mag"])

    def test_vehicle_acceleration_needs_calibration(self) -> None:
        from ppg_collector.viewer import SIGNAL_BY_KEY, build_panels, load_session_data
        with tempfile.TemporaryDirectory() as temporary:
            csv_path = self._session(Path(temporary))
            data = load_session_data(csv_path)
            self.assertFalse(data.has(SIGNAL_BY_KEY["vehicle_forward"]))
            self.assertIn("没校准", data.vehicle_note)
            meta_path = csv_path.parent / "session.json"
            meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
            meta["steering_calibration"] = {
                "axis": [0.0, 0.6, 0.8], "zero": [1.0, 0.0, 0.0], "left_sign": 1,
                "left_lock_deg": 450.0, "right_lock_deg": 450.0, "planarity": 0.01,
            }
            meta_path.write_text(json.dumps(meta), encoding="utf-8")
            data = load_session_data(csv_path)
        self.assertIn("倾角", data.vehicle_note)
        panels = build_panels(data, {"vehicle_forward": {""}, "vehicle_vertical": {""}}, split_axes=True)
        self.assertEqual([p.title for p in panels], ["Longitudinal acc (g)", "Vertical acc (g)"])
        self.assertTrue(all(p.zero_line for p in panels))
        # 逐点算：和原始数据一样多行；方向盘读数一直不变 = 车没动，两条都是 0。
        for panel in panels:
            values = data.series(panel.series[0][0])
            self.assertEqual(values.size, data.seconds.size)
            self.assertTrue(np.allclose(values, 0.0, atol=1e-9))

    def test_saved_picture_is_time_aligned(self) -> None:
        from matplotlib.figure import Figure
        from ppg_collector.viewer import SubplotView, build_panels, load_session_data
        with tempfile.TemporaryDirectory() as temporary:
            data = load_session_data(self._session(Path(temporary)))
        selection = {"finger": {""}, "wrist_acc": {"x", "y", "z"}, "wheel_gyro": {"z"}}
        view = SubplotView(Figure(), data, build_panels(data, selection, True), show_labels=True,
                           window=(2.0, 5.0))
        self.assertEqual(len(view.axes), 6)                  # 标注 + 5 个子图
        self.assertEqual({axis.get_xlim() for axis in view.axes}, {(2.0, 7.0)})
        view.axes[3].set_xlim(5.0, 8.0)                      # 改任何一个，其余跟着
        self.assertEqual({axis.get_xlim() for axis in view.axes}, {(5.0, 8.0)})
        x, _ = view.lines[0][0].get_data()
        self.assertLess(x.size, 80)                          # 短窗口画的是原始点
        self.assertEqual(len(SubplotView(Figure(), data, [], show_labels=False).axes), 0)

    def test_time_ticks_and_labels(self) -> None:
        from ppg_collector.tk_viewer import format_time, format_value, nice_ticks
        self.assertEqual(nice_ticks(0, 60, 6), [0, 10, 20, 30, 40, 50, 60])
        self.assertEqual(nice_ticks(12.3, 13.1, 4), [12.4, 12.6, 12.8, 13.0])
        self.assertEqual(format_time(125, 10), "2:05")
        self.assertEqual(format_time(65.25, 0.5), "1:05.2")
        self.assertEqual(format_time(3725, 60), "1:02:05")
        self.assertEqual(format_value(1500, 500), "1500")
        self.assertEqual(format_value(0.25, 0.05), "0.25")


class VehicleTests(unittest.TestCase):
    """方向盘 IMU → 车的前后、上下加速度：不管方向盘转到哪，算出来都一样。"""

    TILT = np.radians(27.0)
    G = 2065.0

    def _readings(self, forward, vertical, lateral, steering_deg, seed=0):
        """造一个车：转向柱朝车头往下斜 27°，IMU 随便怎么贴，方向盘按 steering_deg 转。"""
        rng = np.random.default_rng(seed)
        mount, _ = np.linalg.qr(rng.normal(size=(3, 3)))          # IMU 贴在方向盘上的朝向
        t = self.TILT
        # 车的坐标里的比力（g）：前 f、左 l、上 z；静止时是 (0, 0, 1)。
        along = forward * np.cos(t) - (1 + vertical) * np.sin(t)     # 沿转向柱 u
        face = forward * np.sin(t) + (1 + vertical) * np.cos(t)      # 方向盘平面里朝上那根
        phi = np.radians(steering_deg)
        column = np.column_stack([along, np.cos(phi) * face + np.sin(phi) * lateral,
                                  -np.sin(phi) * face + np.cos(phi) * lateral])
        return column @ mount.T * self.G, mount[:, 0]

    def test_forward_and_vertical_do_not_depend_on_steering(self) -> None:
        from ppg_collector.vehicle import vehicle_acceleration
        n = 4000
        forward, vertical = np.zeros(n), np.zeros(n)
        forward[1000:1100] = -0.35                                   # 急刹
        forward[2000:2200] = 0.2                                     # 起步
        vertical[3000:3050] = np.sin(np.arange(50)) * 0.15           # 过减速带
        steering = 540 * np.sin(np.arange(n) / 300)                  # 方向盘一直在左右打
        acc, axis = self._readings(forward, vertical, np.zeros(n), steering)
        for sign in (1, -1):                                         # 转向柱方向正负都行
            result = vehicle_acceleration(acc, sign * axis)
            self.assertAlmostEqual(result.tilt_deg, 27.0, places=6)
            self.assertAlmostEqual(result.g_counts, self.G, places=6)
            self.assertTrue(np.allclose(result.forward, forward, atol=1e-9))
            self.assertTrue(np.allclose(result.vertical, vertical, atol=1e-9))

    def test_cornering_leaks_only_a_little(self) -> None:
        from ppg_collector.vehicle import vehicle_acceleration
        n = 3000
        lateral = np.zeros(n)
        lateral[1000:1600] = 0.3                                     # 0.3 g 的弯
        acc, axis = self._readings(np.zeros(n), np.zeros(n), lateral, np.full(n, 90.0), seed=1)
        result = vehicle_acceleration(acc, axis)
        self.assertLess(np.abs(result.forward).max(), 0.03)
        self.assertLess(np.abs(result.vertical).max(), 0.05)
        self.assertIsNone(vehicle_acceleration(np.zeros((10, 3)), axis))


class TimelineCanvasTests(unittest.TestCase):
    """数据查看页的 Tk 画布：所有子图同一列像素对齐；拖、缩放、播放。"""

    @classmethod
    def setUpClass(cls) -> None:
        import tkinter as tk
        try:
            cls.root = tk.Tk()
        except tk.TclError as exc:                           # 没有显示器
            raise unittest.SkipTest(f"没有图形界面：{exc}")
        cls.root.withdraw()

    @classmethod
    def tearDownClass(cls) -> None:
        cls.root.destroy()

    def _timeline(self):
        from ppg_collector.tk_viewer import TimelineCanvas
        from ppg_collector.viewer import build_panels, load_session_data
        with tempfile.TemporaryDirectory() as temporary:
            data = load_session_data(ViewerTests._session(self, Path(temporary)))
        changes, states = [], []
        timeline = TimelineCanvas(self.root, on_change=lambda lo, hi: changes.append((lo, hi)),
                                  on_play=states.append)
        timeline.widget.configure(width=900, height=600)
        timeline.widget.pack()
        self.root.update()
        selection = {"finger": {""}, "wrist_acc": {"x", "y", "z"}}
        timeline.set_content(data, build_panels(data, selection, True), True, True)
        self.addCleanup(timeline.widget.destroy)
        return timeline, data, changes, states

    def test_all_rows_share_one_time_axis(self) -> None:
        timeline, data, changes, _states = self._timeline()
        self.assertEqual(len(timeline.rows), 4)
        self.assertEqual({(r[0], r[2]) for r in timeline.rows}, {(timeline.x0, timeline.x1)})
        timeline.set_window(5.0, 4.0)
        self.assertEqual(changes[-1], (5.0, 9.0))
        # 同一时刻在每个子图里都画在同一个横坐标上。
        coords = [timeline.canvas.coords(items[0]) for items in timeline.line_items]
        starts = {round(c[0], 3) for c in coords}
        self.assertEqual(len(starts), 1, starts)
        self.assertEqual(len({len(c) for c in coords}), 1)

    def test_every_sample_is_drawn_and_dotted_when_zoomed_in(self) -> None:
        timeline, data, _changes, _states = self._timeline()
        width = timeline.x1 - timeline.x0
        # 采样点比像素少：一个不落。
        timeline.set_window(0.0, data.duration)
        drawn = len(timeline.canvas.coords(timeline.line_items[0][0])) // 2
        self.assertGreaterEqual(drawn, data.seconds.size)
        # 放大到点与点隔开 4 像素以上：每个采样点一个圆点。
        timeline.set_window(5.0, 2.0)
        inside = int(((data.seconds > 5.0) & (data.seconds < 7.0)).sum())
        self.assertGreater(width / inside, 4)
        visible = [d for d in timeline.dot_pools[0][0]
                   if timeline.canvas.itemcget(d, "state") != "hidden"]
        self.assertAlmostEqual(len(visible), inside, delta=1)
        # 缩回去，圆点收起来。
        timeline.set_window(0.0, data.duration)
        self.assertTrue(all(timeline.canvas.itemcget(d, "state") == "hidden"
                            for d in timeline.dot_pools[0][0]))

    def test_window_drag_zoom_and_clamp(self) -> None:
        from types import SimpleNamespace
        timeline, data, changes, _states = self._timeline()
        self.assertAlmostEqual(timeline.length, data.duration)  # 19 秒：默认 1 分钟就是整段
        timeline.set_window(2.0, 5.0)
        timeline.zoom(2.0, center=4.5)
        self.assertEqual(timeline.window, (0.0, 10.0))
        timeline.pan(10.0)
        self.assertAlmostEqual(timeline.low + timeline.length, data.duration)
        # 按住波形往左拖半个宽度：时间往后走半个窗口；数据还在纵轴范围里，纵轴不动。
        timeline.set_window(2.0, 6.0)
        limits = list(timeline.ylims)
        x_mid = (timeline.x0 + timeline.x1) / 2
        y_mid = (timeline.rows[0][1] + timeline.rows[0][3]) / 2
        timeline._on_press(SimpleNamespace(x=x_mid, y=y_mid))
        timeline._on_drag(SimpleNamespace(x=x_mid - (timeline.x1 - timeline.x0) / 2, y=y_mid))
        self.assertAlmostEqual(timeline.low, 5.0, places=6)
        self.assertEqual(timeline.ylims, limits)
        timeline._on_release(None)
        # 点总览条：跳到那一刻。
        ox0, _oy0, ox1, _oy1 = timeline.overview_rect
        timeline._on_overview_press(SimpleNamespace(x=ox0 + (ox1 - ox0) * 0.5))
        timeline._on_release(None)
        self.assertAlmostEqual(timeline.low + timeline.length / 2, data.duration / 2, places=3)

    def test_play_moves_forward_in_real_time_and_stops_at_the_end(self) -> None:
        import time
        timeline, data, _changes, states = self._timeline()
        timeline.set_window(0.0, 4.0)
        timeline.play(4.0)                                   # 4 倍速
        self.assertTrue(timeline.playing)
        self.assertEqual(states, [True])
        started = time.monotonic()
        while time.monotonic() - started < 0.5:
            self.root.update()
        self.assertGreater(timeline.low, 1.0)                # 0.5 秒 × 4 倍 ≈ 2 秒
        self.assertLess(timeline.low, 3.5)
        timeline.begin_drag()                                # 一碰就暂停
        self.assertFalse(timeline.playing)
        timeline.end_drag()
        timeline.set_window(data.duration - 4.5, 4.0)
        timeline.play(16.0)
        started = time.monotonic()
        while timeline.playing and time.monotonic() - started < 2:
            self.root.update()
        self.assertFalse(timeline.playing)                   # 放到头自动停
        self.assertAlmostEqual(timeline.low + timeline.length, data.duration)
        self.assertEqual(states[-1], False)

    def test_drawing_snaps_to_whole_pixels(self) -> None:
        """起点对齐到整像素：线整像素平移、形状不变；没挪满一个像素就不重画。"""
        timeline, data, _changes, _states = self._timeline()
        timeline.set_window(1.0, 8.0)
        per_second = (timeline.x1 - timeline.x0) / timeline.length
        for low in (1.0, 1.013, 2.37, 3.9999, 5.5):
            timeline.set_window(low, 8.0)
            offset = timeline._draw_low * per_second
            self.assertAlmostEqual(offset, round(offset), places=6)
            self.assertLess(abs(timeline._draw_low - low), 1 / per_second)
        timeline.set_window(round(5.5 * per_second) / per_second, 8.0)  # 正好在整像素上
        before = timeline.canvas.coords(timeline.line_items[0][0])
        timeline.set_window(timeline.low + 0.2 / per_second, 8.0)   # 不到一个像素
        self.assertEqual(timeline.canvas.coords(timeline.line_items[0][0]), before)
        # 挪了整 3 个像素：同一个采样点正好往左 3 个像素。
        timeline.set_window(timeline._draw_low + 3 / per_second, 8.0)
        after = timeline.canvas.coords(timeline.line_items[0][0])
        shifted = {round(x + 3, 4) for x in after[0::2]}
        original = {round(x, 4) for x in before[0::2]}
        self.assertGreater(len(shifted & original), 0.9 * len(original))

    def test_playback_moves_the_same_whole_pixels_every_frame(self) -> None:
        timeline, data, _changes, _states = self._timeline()
        timeline.set_window(0.0, 8.0)
        per_pixel = timeline.length / (timeline.x1 - timeline.x0)
        for speed in (0.5, 1.0, 2.0, 4.0, 10.0):
            timeline.speed = speed
            data_step, wall_step = timeline.play_step()
            pixels = data_step / per_pixel
            self.assertAlmostEqual(pixels, round(pixels), places=6)         # 整像素
            self.assertGreaterEqual(wall_step, timeline.PLAY_MIN_FRAME_S - 1e-9)
            self.assertAlmostEqual(data_step / wall_step, speed, places=6)   # 速度没变

    def test_speed_slider_maps_half_to_ten_times(self) -> None:
        from ppg_collector.tk_viewer import position_from_speed, speed_from_position
        self.assertEqual(speed_from_position(0.0), 0.5)
        self.assertEqual(speed_from_position(1.0), 10.0)
        self.assertEqual(speed_from_position(position_from_speed(1.0)), 1.0)
        self.assertEqual(speed_from_position(position_from_speed(2.0)), 2.0)
        self.assertEqual(speed_from_position(5.0), 10.0)          # 超出范围就停在头上

    def _settle(self, timeline) -> None:
        import time
        started = time.monotonic()
        while timeline._glide_job is not None and time.monotonic() - started < 2:
            self.root.update()

    def test_y_axis_glides_while_dragging_and_stays_after_release(self) -> None:
        import time
        timeline, data, _changes, _states = self._timeline()
        finger = data.columns["finger"]
        finger[200:] = 2000 + 4 * (finger[200:] - 2000)          # 后半段振幅大 4 倍
        timeline.set_window(0.0, 4.0)
        self._settle(timeline)
        small = timeline.ylims[0]
        # 稍微挪一点、数据还在范围里：纵轴一点不动。
        timeline.begin_drag()
        timeline.set_window(0.5, 4.0)
        self.assertEqual(timeline._ygoal[0], small)
        # 拖到振幅大的那段：不是一下子跳过去，而是一步步滑过去。
        timeline.set_window(12.0, 4.0)
        self.assertEqual(timeline.ylims[0], small)
        goal = timeline._ygoal[0]
        self.assertGreater(goal[1] - goal[0], 3 * (small[1] - small[0]))
        self.root.update()
        time.sleep(0.03)
        self.root.update()
        lo, hi = timeline.ylims[0]
        self.assertTrue(goal[0] < lo < small[0] and small[1] < hi < goal[1], (small, (lo, hi), goal))
        self._settle(timeline)
        self.assertEqual(timeline.ylims[0], goal)
        # 松手以后什么都不再变。
        frame = timeline.canvas.coords(timeline.line_items[0][0])
        timeline.end_drag()
        self.root.update()
        self.assertEqual(timeline.ylims[0], goal)
        self.assertEqual(timeline.canvas.coords(timeline.line_items[0][0]), frame)
        # 还没滑完就按播放：直接到位，播放中不再变。
        timeline.set_window(0.0, 4.0)
        timeline.play(1.0)
        self.assertIsNone(timeline._glide_job)
        self.assertEqual(timeline.ylims, timeline._ygoal)
        timeline.pause()

    def test_playback_keeps_the_waveform_steady(self) -> None:
        """播放时纵轴不动、抽稀的分组不跟着滑：同一段数据每一帧画出来都一样。"""
        import time
        from ppg_collector.tk_viewer import minmax_aligned
        timeline, data, _changes, _states = self._timeline()
        timeline.set_window(0.0, 4.0)
        limits = list(timeline.ylims)
        timeline.play(8.0)
        started = time.monotonic()
        while time.monotonic() - started < 0.4:
            self.root.update()
        self.assertGreater(timeline.low, 0.5)
        self.assertEqual(timeline.ylims, limits)               # 播放中没有重新缩放
        frame = timeline.canvas.coords(timeline.line_items[0][0])
        timeline.pause()
        # 一按暂停，画面一点都不变。
        self.assertEqual(timeline.ylims, limits)
        self.assertEqual(timeline.canvas.coords(timeline.line_items[0][0]), frame)
        # 分组按采样点的绝对位置：窗口起点挪了几个点，重叠的那部分一模一样。
        x, y = data.seconds, data.columns["finger"]
        a = dict(zip(*minmax_aligned(x, y, 100, 300, 4)))
        b = dict(zip(*minmax_aligned(x, y, 103, 303, 4)))
        overlap = [t for t in a if t in b]
        self.assertGreater(len(overlap), 90)
        self.assertTrue(all(a[t] == b[t] for t in overlap))
        raw_x, raw_y = minmax_aligned(x, y, 10, 20, 1)
        self.assertEqual(raw_x.size, 10)

class SettingsTests(unittest.TestCase):
    def test_round_trip(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "settings.json"
            expected = AppSettings(
                output_directory="/tmp/data",
                record_video=False,
                master_mac="AA:BB:CC:DD:EE:FF",
                firmware_fqbn="esp32:esp32:esp32doit-devkit-v1",
            )
            save_settings(expected, path)
            actual = load_settings(path)
            self.assertEqual(actual.output_directory, "/tmp/data")
            self.assertFalse(actual.record_video)
            self.assertEqual(actual.master_mac, "AA:BB:CC:DD:EE:FF")
            self.assertEqual(actual.firmware_fqbn, "esp32:esp32:esp32doit-devkit-v1")

    def test_defaults_carry_nothing_machine_specific(self) -> None:
        """A fresh install must not inherit whoever's machine built it.

        Settings live in the user's home, never in the repository, so these
        defaults are what a teammate actually starts from.
        """
        defaults = AppSettings()
        home = str(Path.home())
        self.assertTrue(
            defaults.output_directory.startswith(home),
            f"默认保存目录跑到了 home 外面：{defaults.output_directory}",
        )
        self.assertTrue(str(settings_path()).startswith(home))
        # No leftover port, MAC or subject name from the developer's bench.
        self.assertEqual(defaults.preferred_port, "")
        self.assertEqual(defaults.master_mac, "")
        self.assertEqual(defaults.driver_name, "")
        self.assertEqual(defaults.other_name, "")

    def test_default_output_directory_follows_whoever_runs_it(self) -> None:
        import importlib

        import ppg_collector.settings as settings_module

        original = Path.home
        try:
            Path.home = staticmethod(lambda: Path("/Users/someone-else"))
            importlib.reload(settings_module)
            self.assertEqual(
                settings_module.AppSettings().output_directory,
                "/Users/someone-else/Documents/PPG Data",
            )
        finally:
            Path.home = original
            importlib.reload(settings_module)


class ThresholdTests(unittest.TestCase):
    """The master only speaks every 500 ms, so thresholds have a hard floor."""

    def test_delay_threshold_cannot_go_below_the_status_cadence(self) -> None:
        monitor = HealthMonitor(offline_ms=1500, delayed_ms=300, flat_seconds=2.0)
        self.assertGreater(monitor.delayed_ms, STATUS_PERIOD_MS)
        self.assertEqual(monitor.delayed_ms, STATUS_PERIOD_MS + 200)

    def test_floor_applies_to_stored_settings_not_just_edits(self) -> None:
        # A too-tight value saved by an older build must be clamped on load,
        # not only when the user opens the settings page again.
        monitor = HealthMonitor(offline_ms=1500, delayed_ms=100, flat_seconds=0.1)
        self.assertEqual(monitor.delayed_ms, STATUS_PERIOD_MS + 200)
        self.assertEqual(monitor.flat_seconds, 0.5)

    def test_offline_must_stay_above_delayed(self) -> None:
        monitor = HealthMonitor(offline_ms=600, delayed_ms=400, flat_seconds=2.0)
        self.assertGreater(monitor.offline_ms, monitor.delayed_ms)

    def test_sane_values_pass_through_untouched(self) -> None:
        monitor = HealthMonitor(offline_ms=2000, delayed_ms=800, flat_seconds=2.0)
        self.assertEqual(
            (monitor.offline_ms, monitor.delayed_ms, monitor.flat_seconds),
            (2000, 800, 2.0),
        )


if __name__ == "__main__":
    unittest.main()
