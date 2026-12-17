"""Tests for the presentation monitor UI: 3-wavelength PPG, selectable HF min-span, sensor icons, recording."""
from __future__ import annotations

import os
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

ROOT = Path(__file__).resolve().parents[1]
MONITOR_DIR = ROOT / "tools" / "monitor"
if str(MONITOR_DIR) not in sys.path:
    sys.path.insert(0, str(MONITOR_DIR))

import numpy as np
import pytest
from PyQt5.QtWidgets import QApplication

from presentation_monitor import (
    DEFAULT_CSV_PATH,
    HF_MIN_SPANS,
    LOGO_ASSET_PATH,
    RENDER_INTERVAL_MS,
    CsvReplaySource,
    NpzReplaySource,
    PresentationMonitorWindow,
    RealtimeInterfaceDenoiser,
    detect_motion_state,
)
from protocol import RawDataPacket


@pytest.fixture(scope="module")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


@pytest.fixture
def replay_data(tmp_path, monkeypatch):
    import analysis_replay

    if "wanju1" in analysis_replay.REPLAYS:
        return
    t = np.arange(6000) / 100.0
    samples = np.tile([1458., 1450., 0., 0., 1., 16000., 32000., 48000.], (len(t), 1))
    samples[:, 0] += 1.2 * np.sin(t)
    samples[:, 5:] += 100 * np.sin(2 * np.pi * t[:, None])
    np.savez(tmp_path / "wanju1.npz", samples=samples, truth=[[0, 60], [65, 60]])
    monkeypatch.setattr(analysis_replay, "DEMO_DIR", tmp_path)
    monkeypatch.setitem(analysis_replay.REPLAYS, "wanju1", "弯举")


def test_csv_and_npz_load_three_ppg_wavelengths(replay_data):
    if DEFAULT_CSV_PATH.exists():
        src = CsvReplaySource(DEFAULT_CSV_PATH)
        assert src.total_samples > 6000
        assert src.duration_s > 60.0
    npz = NpzReplaySource("wanju1", "弯举")
    assert npz.total_samples == 6000
    assert npz.has_ppg is True
    assert npz.frame(0).ppg_green > 0.0
    assert npz.frame(0).ppg_red > 0.0
    assert npz.frame(0).ppg_ir > 0.0


def test_logo_asset_exists():
    assert LOGO_ASSET_PATH.exists()


def test_default_live_layout_has_3_ppg_no_gyro_60_40_right_col_and_icons(qapp):
    win = PresentationMonitorWindow(auto_play=False)
    try:
        assert win.current_mode == "live"
        assert win._mode_stack.currentIndex() == 0
        assert win._replay_bar.isHidden()
        assert not hasattr(win, "_card_gyro")
        assert len(win._card_ppg.plots) == 3
        assert win._right_col_layout.stretch(0) == 6
        assert win._right_col_layout.stretch(1) == 4
        assert win._card_ppg.icon_widget is not None
        assert win._card_hf.icon_widget is not None
        assert win._card_acc.icon_widget is not None
        assert win._frame_timer.interval() == RENDER_INTERVAL_MS <= 17
    finally:
        win.close()


def test_realtime_interface_denoiser_suppresses_spikes_without_dc_shift():
    denoiser = RealtimeInterfaceDenoiser(fs=100.0, cutoff_hz=10.0, median_window=5)
    rng = np.random.default_rng(42)
    raw = np.full(300, 1458.0, dtype=float) + rng.normal(0.0, 0.4, 300)
    for k in range(15, 290, 14):
        raw[k] += 28.0
        if k % 28 == 0:
            raw[k + 1] += 22.0

    filtered = np.array([denoiser.process(float(v)) for v in raw])
    assert abs(filtered[0] - 1458.0) < 2.0
    assert float(np.max(filtered)) < 1461.5
    assert abs(float(np.median(filtered)) - 1458.0) < 0.8


def test_interface_selectable_min_spans_and_ppg_auto_scale_while_acc_stays_fixed(qapp, replay_data):
    win = PresentationMonitorWindow(auto_play=False, initial_mode="replay")
    try:
        win._load_npz("wanju1", auto_play=False)
        assert win._card_ppg.is_auto_y is True
        assert win._card_hf.is_auto_y is True
        assert win._card_acc.is_auto_y is False
        assert HF_MIN_SPANS == (10.0, 15.0, 20.0)

        acc_r0 = win._card_acc.plot.getViewBox().viewRange()[1]
        win.seek_seconds(25.0)
        assert pytest.approx(acc_r0) == win._card_acc.plot.getViewBox().viewRange()[1]

        # HF1 此时波动较小 (~2.4 mV)，切换最小跨度 10 / 15 / 20 mV 应实时反映到 Y 轴跨度，且按钮不外露数值
        assert win._card_hf._scale_btn.text() == "自适应纵轴"
        for target_span in (10.0, 15.0, 20.0):
            win._card_hf.set_min_span_mv(target_span)
            assert win._card_hf.current_min_span_mv == target_span
            assert win._card_hf._scale_btn.text() == "自适应纵轴"
            lo, hi = win._card_hf.plot_ut1.getViewBox().viewRange()[1]
            assert pytest.approx(hi - lo, abs=0.5) == target_span

        # 确认绿/红/红外三路 PPG 独立自适应
        r_g = win._card_ppg.plot_green.getViewBox().viewRange()[1]
        r_r = win._card_ppg.plot_red.getViewBox().viewRange()[1]
        r_ir = win._card_ppg.plot_ir.getViewBox().viewRange()[1]
        assert (r_g[1] - r_g[0]) > 0.0
        assert (r_r[1] - r_r[0]) > 0.0
        assert (r_ir[1] - r_ir[0]) > 0.0
    finally:
        win.close()


def test_live_csv_recording_and_replay_roundtrip(qapp, tmp_path):
    win = PresentationMonitorWindow(auto_play=False, initial_mode="live")
    try:
        out_csv = tmp_path / "live_capture_test.csv"
        started = win.start_recording(out_csv)
        assert started == out_csv
        assert win._recorder.is_recording

        for i in range(40):
            pkt = RawDataPacket(
                sequence=i,
                Uc1=1200.0,
                Uc2=850.0,
                Ut1=1458.0 + (30.0 if i >= 30 else 0.0),
                Ut2=1446.0 + (10.0 if i >= 30 else 0.0),
                acc_x=0.1,
                acc_y=-0.9,
                acc_z=0.2,
                gyro_x=0.0,
                gyro_y=0.0,
                gyro_z=0.0,
                ppg_green=16000 + i * 20,
                ppg_red=32000 + i * 15,
                ppg_ir=48000 + i * 10,
            )
            win._on_serial_raw_packet(pkt)

        saved = win.stop_recording()
        assert saved == out_csv
        assert not win._recorder.is_recording
        assert out_csv.exists()

        replayed = CsvReplaySource(out_csv)
        assert replayed.total_samples == 40
        assert pytest.approx(replayed.frame(0).ut1) == 1458.0
        assert pytest.approx(replayed.frame(35).ut1) == 1488.0
        assert replayed.frame(0).ppg_red == 32000.0
        assert replayed.frame(0).ppg_ir == 48000.0
        assert win._source_combo.currentData() == ("csv", str(out_csv))
    finally:
        win.close()


def test_detect_motion_state_distinguishes_rest_and_motion():
    rest_ax = np.zeros(100)
    rest_ay = np.zeros(100)
    rest_az = np.ones(100)
    assert detect_motion_state(rest_ax, rest_ay, rest_az) == "rest"

    t = np.linspace(0, 1, 100)
    motion_ay = -0.8 + 0.4 * np.sin(2 * np.pi * 2 * t)
    assert detect_motion_state(rest_ax, motion_ay, rest_az) == "motion"
