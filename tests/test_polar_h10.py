"""Unit and integration tests for Polar H10 BLE protocol, time alignment, guards, and UI."""
from __future__ import annotations

import csv
import json
import os
import struct
import sys
from datetime import date
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "monitor"))

from PyQt5.QtWidgets import QApplication
import polar_h10
from dashboard import MonitorWindow, RecordingInfoDialog
from recording_naming import (
    RecordingMetadata,
    build_recording_paths,
    ensure_recording_available,
)
from workbench import Workbench


# ── Protocol parsing tests ───────────────────────────────────────────────

def test_parse_hr_measurement_8bit_contact_and_multiple_rr():
    # Flags: bit0=0 (uint8 HR), bits1..2=11 (contact supported & detected), bit4=1 (RR present)
    flags = 0b0001_0110
    rr1_ticks = 853   # ~833.01 ms
    rr2_ticks = 819   # ~799.80 ms
    payload = struct.pack("<BBHH", flags, 74, rr1_ticks, rr2_ticks)

    pkt = polar_h10.parse_hr_measurement(payload, rx_monotonic=12.345, wall_time="2026-12-08T20:00:00.000")

    assert pkt.bpm == 74
    assert pkt.contact_supported is True
    assert pkt.contact_detected is True
    assert pkt.energy_expended_kj is None
    assert pkt.rr_ms == (round(853 * 1000.0 / 1024.0, 2), round(819 * 1000.0 / 1024.0, 2))
    assert pkt.rx_monotonic == 12.345


def test_parse_hr_measurement_16bit_poor_contact_and_energy():
    # Flags: bit0=1 (uint16 HR), bits1..2=10 (contact supported, NOT detected), bit3=1 (energy), bit4=1 (RR)
    flags = 0b0001_1101
    payload = struct.pack("<BHHH", flags, 168, 42, 366)

    pkt = polar_h10.parse_hr_measurement(payload, rx_monotonic=5.0, wall_time="2026-12-08T20:00:05.000")

    assert pkt.bpm == 168
    assert pkt.contact_supported is True
    assert pkt.contact_detected is False
    assert pkt.energy_expended_kj == 42
    assert pkt.rr_ms == (round(366 * 1000.0 / 1024.0, 2),)


def test_parse_hr_measurement_rejects_short_payload():
    with pytest.raises(ValueError):
        polar_h10.parse_hr_measurement(b"\x00")


def test_build_ecg_start_command_matches_polar_ble_sdk_spec():
    cmd = polar_h10.build_ecg_start_command()
    assert cmd == bytes([0x02, 0x00, 0x00, 0x01, 0x82, 0x00, 0x01, 0x01, 0x0E, 0x00])
    assert cmd == polar_h10.ECG_START_COMMAND


def test_parse_pmd_control_response():
    ok_resp = polar_h10.parse_pmd_control_response(bytes([0xF0, 0x02, 0x00, 0x00, 0x00]))
    assert ok_resp.ok and ok_resp.error_name == "SUCCESS"

    already_resp = polar_h10.parse_pmd_control_response(bytes([0xF0, 0x02, 0x00, 0x06, 0x00]))
    assert already_resp.ok and already_resp.error_name == "ALREADY_IN_STATE"

    fail_resp = polar_h10.parse_pmd_control_response(bytes([0xF0, 0x02, 0x00, 0x0C, 0x00]))
    assert not fail_resp.ok and fail_resp.error_name == "INVALID_STATE"


def _make_ecg_packet(samples_uv: list[int], timestamp_last_ns: int) -> bytes:
    header = struct.pack("<BQB", 0x00, timestamp_last_ns, 0x00)
    body = b"".join(int(v).to_bytes(3, byteorder="little", signed=True) for v in samples_uv)
    return header + body


def test_parse_pmd_ecg_frame_decodes_24bit_signed_uv_and_backward_timestamps():
    samples = [0, 1250, -340, 8388607, -8388608]
    ts_last = 1_000_000_000_000
    raw = _make_ecg_packet(samples, ts_last)

    frame = polar_h10.parse_pmd_ecg_frame(raw, rx_monotonic=10.5)

    assert frame.samples_uv == tuple(samples)
    assert frame.timestamp_last_ns == ts_last
    assert frame.sample_timestamps_ns[-1] == ts_last
    expected_step = round(1_000_000_000.0 / 130.0)
    assert frame.sample_timestamps_ns[-2] == ts_last - expected_step
    assert len(frame.sample_timestamps_ns) == len(samples)


def test_parse_pmd_ecg_frame_rejects_wrong_type_or_alignment():
    with pytest.raises(ValueError):
        polar_h10.parse_pmd_ecg_frame(struct.pack("<BQB", 0x02, 1000, 0x00) + b"\x00\x00\x00")
    with pytest.raises(ValueError):
        polar_h10.parse_pmd_ecg_frame(struct.pack("<BQB", 0x00, 1000, 0x00) + b"\x00\x00")


def test_polar_advertisement_filter_and_device_cache(tmp_path):
    assert polar_h10.is_polar_h10_advertisement("Polar H10 9A1B2C3D", [])
    assert polar_h10.is_polar_h10_advertisement("Polar Sense", [polar_h10.HR_SERVICE_UUID])
    assert not polar_h10.is_polar_h10_advertisement("AirPods Pro", [polar_h10.HR_SERVICE_UUID])
    assert not polar_h10.is_polar_h10_advertisement(None, [])

    cache = tmp_path / "polar_device.json"
    dev = polar_h10.PolarDeviceInfo(name="Polar H10 9A1B2C3D", address="AA:BB:CC:DD:EE:FF", rssi=-52)
    polar_h10.save_remembered_polar_device(dev, cache)
    loaded = polar_h10.load_remembered_polar_device(cache)
    assert loaded is not None
    assert loaded.name == dev.name
    assert loaded.address == dev.address
    assert loaded.remembered is True


# ── Time alignment & PolarSyncRecorder tests ─────────────────────────────

def test_sync_recorder_anchors_to_raw_start_and_eliminates_ecg_ble_jitter(tmp_path):
    hr_path = tmp_path / "run1_LYX_1208_polar_hr.csv"
    ecg_path = tmp_path / "run1_LYX_1208_polar_ecg.csv"

    rec = polar_h10.PolarSyncRecorder(
        hr_path,
        ecg_path,
        record_start_mono=100.000,
        device_name="Polar H10 TEST",
        device_address="AA:BB:CC:DD:EE:FF",
        battery_percent=91,
    )

    # Packet arrives during pre-anchor window before Raw SampleIndex=0 arrives at 100.015
    hr0 = polar_h10.PolarHRPacket(
        bpm=72, rr_ms=(833.01,), contact_supported=True, contact_detected=True,
        energy_expended_kj=None, rx_monotonic=100.010, wall_time="2026-12-08T20:00:00.010",
    )
    rec.write_hr(hr0, sample_index=None)
    assert rec.hr_row_count == 0  # buffered until raw anchor

    rec.anchor_raw_start(100.015)
    assert rec.hr_row_count == 1

    # Two consecutive 130 Hz ECG frames (5 samples each); frame 2 arrives with 180 ms PC BLE jitter,
    # yet Polar hardware ns clock advances by exact 5 / 130 s.
    step_ns = round(1_000_000_000.0 / 130.0)
    ts1 = 50_000_000_000
    ts2 = ts1 + 5 * step_ns
    frame1 = polar_h10.parse_pmd_ecg_frame(
        _make_ecg_packet([10, 20, 30, 40, 50], ts1),
        rx_monotonic=100.515,  # 0.500 s after t_raw0
    )
    frame2 = polar_h10.parse_pmd_ecg_frame(
        _make_ecg_packet([60, 70, 80, 90, 100], ts2),
        rx_monotonic=100.515 + 5 / 130.0 + 0.180,  # 180 ms OS jitter!
    )
    rec.write_ecg(frame1, sample_index=50)
    rec.write_ecg(frame2, sample_index=72)

    # Simulate mid-recording disconnect + reconnect and verify re-anchor
    rec.record_disconnect("link lost", now_mono=102.015)
    rec.record_reconnect(now_mono=105.015)
    ts3 = ts2 + 999_000_000_000  # arbitrary jump after reboot/reconnect
    frame3 = polar_h10.parse_pmd_ecg_frame(
        _make_ecg_packet([111, 222], ts3),
        rx_monotonic=105.515,  # 5.500 s after t_raw0
    )
    rec.write_ecg(frame3, sample_index=550)

    summary = rec.close()
    assert summary["hr_rows"] == 1
    assert summary["ecg_rows"] == 12
    assert summary["raw_anchor_delay_s"] == pytest.approx(0.015, abs=1e-5)
    assert [e["event"] for e in summary["connection_events"]] == ["disconnected", "reconnected"]

    with hr_path.open(encoding="utf-8-sig", newline="") as f:
        hr_rows = list(csv.DictReader(f))
    assert float(hr_rows[0]["Time(s)"]) == pytest.approx(-0.005, abs=1e-3)
    assert hr_rows[0]["HR(BPM)"] == "72"
    assert hr_rows[0]["Contact"] == "1"

    with ecg_path.open(encoding="utf-8-sig", newline="") as f:
        ecg_rows = list(csv.DictReader(f))
    times = [float(r["Time(s)"]) for r in ecg_rows]
    # Frame 1 -> Frame 2 transition must follow 130 Hz hardware clock (~0.0077s), NOT the 180ms jitter!
    assert (times[5] - times[4]) == pytest.approx(1.0 / 130.0, abs=0.0005)
    # Reconnected frame 3 re-anchors to ~5.500 s
    assert times[-1] == pytest.approx(5.500, abs=0.001)


# ── Naming guard & RecordingInfoDialog tests ─────────────────────────────

@pytest.mark.parametrize("suffix", ["_polar_hr.csv", "_polar_ecg.csv"])
def test_existing_polar_companion_files_prevent_overwrite(tmp_path, suffix):
    paths = build_recording_paths(RecordingMetadata(tmp_path, "run", 1, "LYX", date(2026, 12, 8)))
    paths.directory.mkdir(parents=True)
    paths.raw_path.with_name(paths.raw_path.stem + suffix).write_text("existing", encoding="utf-8")

    with pytest.raises(FileExistsError):
        ensure_recording_available(paths)


def test_recording_info_dialog_previews_polar_companions_and_signal_note(tmp_path):
    app = QApplication.instance() or QApplication([])
    dialog = RecordingInfoDialog(tmp_path, None, "zh", polar_sync=True)
    try:
        dialog._subject.setText("LYX")
        dialog._record_date.setDate(date(2026, 12, 8))
        dialog._scenario.setCurrentIndex(dialog._scenario.findData("run"))
        assert dialog._file_preview.text() == "run1_LYX_1208.csv"
        assert "run1_LYX_1208_polar_hr.csv" in dialog._polar_preview.text()
        assert "run1_LYX_1208_polar_ecg.csv" in dialog._polar_preview.text()
        assert dialog._polar_signal_note.isHidden()

        dialog._experiment_type.setCurrentIndex(1)
        assert not dialog._polar_signal_note.isHidden()
    finally:
        dialog.close()


# ── End-to-end UI, gate, disconnect resilience, and simulated sync tests ─

def test_polar_sync_gate_blocks_until_hr_and_ecg_ready_and_warns_poor_contact(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    win = MonitorWindow()
    try:
        win._save_dir = tmp_path
        win._raw_recording_metadata = RecordingMetadata(tmp_path, "run", 1, "TEST", date(2026, 12, 8))
        win._raw_panel.set_polar_sync_enabled(True)

        blocked_calls = []
        monkeypatch.setattr(win, "_notify_polar_not_ready", lambda: blocked_calls.append(True))

        # 1. Disconnected -> blocked
        win._btn_record.click()
        assert not win._raw_panel.is_recording
        assert len(blocked_calls) == 1

        # 2. Connected with HR only (ECG not yet received) -> still blocked
        pm = win._polar_manager
        pm._active_device = polar_h10.PolarDeviceInfo("Polar H10 TEST", "AA:BB:CC:DD:EE:FF")
        pm._set_state("connected", "Polar H10 TEST")
        pm._on_hr(
            polar_h10.PolarHRPacket(
                bpm=76, rr_ms=(789.0,), contact_supported=True, contact_detected=False,
                energy_expended_kj=None, rx_monotonic=10.0, wall_time="2026-12-08T20:00:10.000",
            )
        )
        assert not pm.is_ready
        win._btn_record.click()
        assert not win._raw_panel.is_recording
        assert len(blocked_calls) == 2

        # 3. Receive ECG -> ready! Poor contact prompts confirmation (decline first, then accept)
        pm._on_ecg(polar_h10.parse_pmd_ecg_frame(_make_ecg_packet([100, 200, 300], 1_000_000), rx_monotonic=10.2))
        assert pm.is_ready
        assert win._raw_panel._lbl_polar_bpm.text() == "76"

        contact_prompts = []
        monkeypatch.setattr(win, "_confirm_poor_polar_contact", lambda: (contact_prompts.append("no"), False)[1])
        win._btn_record.click()
        assert not win._raw_panel.is_recording
        assert contact_prompts == ["no"]

        monkeypatch.setattr(win, "_confirm_poor_polar_contact", lambda: (contact_prompts.append("yes"), True)[1])
        win._btn_record.click()
        assert win._raw_panel.is_recording
        assert contact_prompts == ["no", "yes"]
    finally:
        win.close()


def test_simulated_polar_sync_records_aligned_files_and_survives_mid_disconnect(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    clock = [1000.0]
    monkeypatch.setattr(polar_h10.time, "monotonic", lambda: clock[0])
    import raw_data_panel as rdp
    import dashboard as dash
    monkeypatch.setattr(rdp.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(dash.time, "monotonic", lambda: clock[0])

    wb = Workbench(simulate=True)
    mon = wb.monitor
    panel = mon._raw_panel
    try:
        meta = RecordingMetadata(tmp_path, "run", 1, "TEST", date(2026, 12, 8))
        mon._save_dir = tmp_path
        mon._raw_recording_metadata = meta
        paths = build_recording_paths(meta)

        # Enable Polar sync while simulating -> simulated Polar becomes ready automatically
        panel.set_polar_sync_enabled(True)
        assert mon._polar_manager.is_simulated
        assert mon._polar_manager.is_ready
        assert panel._lbl_polar_bpm.text().isdigit()

        # Start synchronized recording
        mon._btn_record.click()
        assert panel.is_recording

        # Drive sensor + simulated Polar packets across real elapsed time (0.0s -> 0.25s)
        for _ in range(25):
            panel._sim_tick()
            clock[0] += 0.01
        mon._polar_manager._simulator._emit_hr()
        mon._polar_manager._simulator._emit_ecg_batch(batch_size=20)

        # Mid-recording Polar unexpected disconnect -> main sensor keeps recording, card alerts red
        clock[0] += 0.15
        mon._polar_manager._on_unexpected_disconnect("BLE timeout")
        assert panel.is_recording
        assert panel._polar_alert is True
        for _ in range(10):
            panel._sim_tick()
            clock[0] += 0.01

        # Reconnect after 0.5s clears alert and continues writing
        clock[0] += 0.50
        mon._polar_manager._on_reconnected()
        assert panel._polar_alert is False
        clock[0] += 0.10
        mon._polar_manager._simulator._emit_hr()
        mon._polar_manager._simulator._emit_ecg_batch(batch_size=10)

        # Language switch mid-recording preserves recording state
        mon._btn_lang.click()
        assert panel.is_recording
        assert panel._chk_polar_sync.text() == "Sync Polar"

        # Stop recording
        mon._btn_record.click()
        assert not panel.is_recording

        # Verify main 20-col CSV unchanged + Polar companion CSVs & _processing.json
        with paths.raw_path.open(encoding="utf-8-sig", newline="") as f:
            raw_reader = csv.reader(f)
            header = next(raw_reader)
            raw_rows = list(raw_reader)
        assert len(header) == 20
        assert len(raw_rows) == 35

        with paths.polar_hr_path.open(encoding="utf-8-sig", newline="") as f:
            hr_rows = list(csv.DictReader(f))
        assert len(hr_rows) >= 2
        assert all(int(r["HR(BPM)"]) > 0 for r in hr_rows)

        with paths.polar_ecg_path.open(encoding="utf-8-sig", newline="") as f:
            ecg_rows = list(csv.DictReader(f))
        assert len(ecg_rows) == 30
        assert all(float(r["Time(s)"]) >= 0.0 for r in ecg_rows)

        meta_json = json.loads(
            paths.raw_path.with_name(paths.raw_path.stem + "_processing.json").read_text(encoding="utf-8")
        )
        assert meta_json["polar_sync"]["enabled"] is True
        assert meta_json["polar_sync"]["simulated"] is True
        assert meta_json["polar_sync"]["hr_file"] == paths.polar_hr_path.name
        assert meta_json["polar_sync"]["ecg_file"] == paths.polar_ecg_path.name
        assert [e["event"] for e in meta_json["polar_sync"]["connection_events"]] == [
            "disconnected",
            "reconnected",
        ]
    finally:
        wb.close()
