"""Production protocol, offscreen health bar, session reports and preflight."""
import csv
import json
import os
import sys
from dataclasses import replace
from datetime import date
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/monitor"))
from PyQt5.QtWidgets import QApplication, QMessageBox
import serial_reader
from acquisition_health import AcquisitionHealth, OK, OFF
from firmware_build import FirmwareSettings
from protocol import HealthPacket, RawDataPacket, parse_health_packet, parse_status_packet
from recording_naming import RecordingMetadata, build_recording_paths
from test_raw_transport_quality import make_raw_packet, make_status_packet
from workbench import Workbench

INFO = HealthPacket("123456789ABCDEFFFEAABC12", 1 << 27, 0, 0, 0, 0, 0, 0, 0, "1.0")


def status(t, flags=10, **kw):
    return parse_status_packet(make_status_packet(mcu_time_ms=t * 1000, flags=flags,
                               frame_counter=t * 100, adc_drdy_counter=t * 220,
                               ppg_fifo_sample_total_counter=t * 200, **kw))


def raw(i):
    return RawDataPacket(*([i + 1] * 10), 1000 + i, 0, 0, i)


def healthy():
    m = AcquisitionHealth()
    m.observe_info(INFO)
    m.observe_status(status(1))
    for i in range(100):
        m.observe_raw(raw(i))
    m.observe_status(status(2))
    return m


def test_rates_faults_recovery_old_firmware_and_stale_status():
    m = healthy()
    assert all(c == OK for c in m.checks(True, True).values())
    assert m.rates == dict(raw=100, fifo=200, produced=100, drdy=220)
    m.observe_status(status(3, ppg_fault=2, adc_state=3, mimu_state=4))
    checks = m.checks(True, True)
    assert checks["PPG"].label == "地址无应答"
    assert checks["热膜"].level == checks["MIMU"].level == "bad"
    m.observe_status(status(4, flags=16))
    assert m.checks(False, False)["PPG"] == OFF
    assert m.checks(True, True)["通信"].level == "bad"
    assert m.checks(True, True)["设备"].level == "bad"
    assert m.observe_status(status(1))
    assert m.restarts == 1 and not m.frames
    m.observe_status(status(2, protocol_version=3))
    assert m.checks(False, False)["设备"].label == "旧版固件"
    assert m.checks(False, False, m.last_status + 4)["设备"].label == "状态中断"


@pytest.mark.parametrize("change,label", [
    ({"ppg_green": 262143}, "饱和"), ({"ppg_green": 0}, "全零"),
    ({"ppg_green": 80}, "冻结"), ({"ppg_red": 12}, "光路不符")])
def test_optical_alerts_do_not_modify_samples(change, label):
    m = healthy()
    packets = [replace(raw(i), **change) for i in range(100, 200)]
    for packet in packets:
        m.observe_raw(packet)
    assert label in m.checks(True, True)["PPG"].label
    assert list(m.frames) == packets


def test_daily_three_channels_spo2_spi_and_sequence_gap():
    m = healthy()
    m.observe_status(replace(status(3, flags=2), ppg_fifo_sample_total_counter=500))
    assert "红光" in m.checks(False, False)["PPG"].label
    for i in range(101, 201):
        m.observe_raw(replace(raw(i), ppg_green=0, ppg_red=i, ppg_ir=i))
    m.observe_status(replace(status(4, flags=6), ppg_fifo_sample_total_counter=750))
    assert m.checks(False, False)["PPG"] == OK
    assert m.checks(False, False)["通信"].level == "warn"
    m.observe_info(replace(INFO, adc_spi_errors=1, imu_spi_errors=1))
    assert m.checks(False, False)["热膜"].label == m.checks(False, False)["MIMU"].label == "SPI 异常"


def test_fragmented_health_packet_and_bad_checksum_do_not_swallow_raw(monkeypatch):
    packet = bytearray.fromhex("AA DE 04" + INFO.uid + "08000000" + "00"*22 + "0100" + "00"*9 + "CC")
    for value in packet[2:-2]:
        packet[-2] ^= value
    assert parse_health_packet(packet) == INFO
    broken = packet.copy()
    broken[4] ^= 0x01
    stream = bytearray(packet + make_raw_packet(10) + broken + make_status_packet() + make_raw_packet(11))
    reader = serial_reader.SerialReader("TEST", bind_mac=False)

    class Port:
        is_open = True
        in_waiting = 1

        def read(self, size):
            reader._running = len(stream) > 1
            return bytes([stream.pop(0)])

        def close(self):
            self.is_open = False

    monkeypatch.setattr(serial_reader.serial, "Serial", lambda **kw: Port())
    monkeypatch.setattr(serial_reader.time, "sleep", lambda _: None)
    info, packets, statuses = [], [], []
    reader.health_packet_received.connect(info.append)
    reader.raw_packet_received.connect(packets.append)
    reader.status_packet_received.connect(statuses.append)
    reader.run()
    assert info == [INFO] and len(statuses) == 1
    assert [p.sequence for p in packets] == [10, 11]


@pytest.fixture
def workbench(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: cls(sport_hr=2)))
    wb = Workbench(sport_hr=True)
    yield wb
    wb.close()


def test_saved_preset_and_flash_transfer(workbench):
    wb = workbench
    assert wb.firmware.settings().profile == "sport-hr-wired"
    assert not wb.monitor._bind_mac
    wb.firmware.acquisition_flashed.emit(False)
    assert wb.monitor._bind_mac
    wb.firmware.rf.setCurrentIndex(wb.firmware.rf.findData(1))
    wb.firmware.select_sport_hr_preset()
    saved = wb.firmware._preferences()
    assert saved.ble_rf_disabled == 1
    assert saved.profile == "sport-hr" and "-DBLE_RF_DISABLED=0" in saved.cmake_args()


def test_daily_preflight_cancel_override_summary_and_raw_layout(workbench, tmp_path, monkeypatch):
    win = workbench.monitor
    win.set_sport_hr_mode(False)
    win._raw_panel.set_polar_sync_enabled(False)
    bar = win.health
    bar.start(tmp_path / "test.log", "TEST")
    bar.info(INFO)
    bar.status(status(1, ppg_fault=2))
    assert "无应答" in bar.items["PPG"].text()
    meta = RecordingMetadata(tmp_path, "run", 1, "TEST", date(2026, 12, 8))
    win._raw_recording_metadata = meta
    path = build_recording_paths(meta).raw_path
    monkeypatch.setattr(QMessageBox, "exec_", lambda box: box.defaultButton().click())
    win._btn_record.click()
    assert not path.exists()
    monkeypatch.setattr(QMessageBox, "exec_", lambda box: next(
        b for b in box.buttons() if box.buttonRole(b) == QMessageBox.AcceptRole).click())
    win._btn_record.click()
    assert win._raw_panel.is_recording
    win._raw_panel.handle_raw_data(raw(1))
    win._btn_record.click()
    bar.stop()
    summary = json.loads((tmp_path / "test.summary.json").read_text("utf-8"))
    assert summary["latest"]["uid"] == INFO.uid
    assert summary["latest"]["PPG"] == "地址无应答"
    data = json.loads(path.with_name(path.stem + "_processing.json").read_text("utf-8"))
    assert "sport_hr" not in data and data["diagnostics"]["uid"] == INFO.uid
    with path.open(encoding="utf-8-sig") as f:
        rows = list(csv.reader(f))
    assert [len(row) for row in rows] == [20, 20]
    assert float(rows[1][-3]) == 1001
    assert "录制开始" in (tmp_path / "test.health.csv").read_text("utf-8-sig")


def test_new_device_and_reboot_do_not_rewind_recording_or_create_fake_gaps(workbench):
    panel = workbench.monitor._raw_panel
    bar = workbench.monitor.health
    panel.handle_raw_data(raw(40000))
    panel.handle_connection_changed(True)
    panel.handle_raw_data(raw(1))
    assert panel._quality.expected_count == 1
    bar.timer.start()
    bar.info(INFO)
    bar.status(status(20))
    bar.status(status(1))
    panel.handle_raw_data(raw(0))
    assert panel._quality.expected_count == 2
    bar.info(replace(INFO, uid="12" * 12))
    panel.handle_raw_data(raw(0))
    assert panel._quality.expected_count == 3
    assert panel._quality.missing_count == 0
