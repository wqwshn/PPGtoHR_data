"""Two-reference spectra, packet continuity, UI controls and stale worker results."""
from dataclasses import replace
import os
from pathlib import Path
import sys
import threading
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/monitor"))

import numpy as np
import pytest
from PyQt5.QtWidgets import QApplication

from analysis_dsp import FREQUENCIES, analyze_window
from analysis_replay import REPLAYS, Recording, band_contrast
from analysis_stream import AnalysisStream, simulation_packet
from serial_reader import SerialReader
from signal_analyzer import AnalyzerWindow
from test_raw_transport_quality import make_raw_packet


def test_dual_lms_attenuates_its_own_reference():
    stream = AnalysisStream()
    for i in range(1600):
        stream.append(simulation_packet(i))
    end, window = stream.flush()
    assert end == 1599 and window.shape == (200, 6)
    hf, acc = analyze_window(window)
    near = lambda freq: np.argmin(abs(FREQUENCIES - freq))
    assert hf.amplitudes[near(1.65)] < 0.5 * acc.amplitudes[near(1.65)]
    assert acc.amplitudes[near(2.20)] < 0.5 * hf.amplitudes[near(2.20)]
    for path in (hf, acc):
        assert np.min(abs(FREQUENCIES[path.raw_peaks] - 1.25)) < 0.03
        assert list(path.amplitudes[path.raw_peaks]) == sorted(path.amplitudes[path.raw_peaks], reverse=True)
    assert hf.centers == pytest.approx((1.65, 3.3), abs=0.015)
    assert acc.centers == pytest.approx((2.20,), abs=0.015)
    protected, independent = analyze_window(window, (hf.centers[0], None))
    idx = near(hf.centers[0])
    assert 0.40 <= hf.weights[idx] <= 0.46
    assert protected.weights[idx] == 1.0
    assert np.any(protected.weights < 1)
    np.testing.assert_array_equal(independent.weights, acc.weights)


def test_harmonic_in_band_requires_residual_peak():
    t = np.arange(200) / 25
    motion = np.sin(2 * np.pi * 1.5 * t)
    pulse = np.sin(2 * np.pi * t)
    samples = np.zeros((200, 6))
    samples[:, 0] = pulse + 0.6 * motion
    samples[:, 1] = motion
    hf, acc = analyze_window(samples)
    assert hf.centers == pytest.approx((1.5,), abs=0.01)
    assert not acc.centers and len(acc.raw_peaks) == 2
    samples[:, 0] += 0.5 * np.sin(2 * np.pi * 3.0 * t)
    hf, _ = analyze_window(samples)
    assert hf.centers == pytest.approx((1.5, 3.0), abs=0.01)
    samples[:, 0] = 0
    for result in analyze_window(samples):
        assert not len(result.raw_peaks) and not result.centers and result.prediction is None
        assert np.all(result.weights == 1)


def test_reference_maximum_at_first_in_band_fft_bin():
    t = np.arange(200) / 25
    samples = np.zeros((200, 6))
    samples[:, 1] = np.sin(2 * np.pi * 0.698 * t + 1.2)
    samples[:, 0] = np.sin(2 * np.pi * 1.25 * t) + samples[:, 1]
    hf, _ = analyze_window(samples)
    assert hf.centers[0] == FREQUENCIES[0]


def test_device_time_gap_rollover_and_rewarm():
    stream = AnalysisStream()
    for seq in (65534, 65535, 0, 0, 65535, 3):
        stream.append(simulation_packet(seq))
    assert stream.flush() is None
    assert stream.quality.missing_count == 2
    assert stream.contiguous == 1
    rows = np.asarray(stream.display)
    np.testing.assert_allclose(rows[:, 0], [0, .01, .02, .04, .05])
    assert np.isnan(rows[-2, 1:]).all()
    for seq in range(4, 802):
        stream.append(simulation_packet(seq))
    assert stream.flush() is None
    stream.append(simulation_packet(802))
    assert stream.flush()[0] == 804


def test_filter_state_independent_of_transport_chunking_and_disabled_ppg():
    single, blocks = AnalysisStream(), AnalysisStream()
    for i in range(900):
        pkt = simulation_packet(i)
        if i >= 100:
            pkt = replace(pkt, ppg_green=0.0)
        single.append(pkt)
        blocks.append(pkt)
        if i % 17 == 0:
            blocks.flush()
    _, whole = single.flush()
    _, partial = blocks.flush()
    np.testing.assert_allclose(whole, partial, atol=1e-12)
    np.testing.assert_allclose(np.asarray(single.display), np.asarray(blocks.display), atol=1e-12)
    assert np.all(whole[:, 0] == 0)


def _feed(window, start, count):
    for i in range(start, start + count):
        window.stream.append(simulation_packet(i))
    window._tick()


@pytest.mark.parametrize("key", REPLAYS)
def test_recorded_replay_final_window_and_reference(key):
    app = QApplication.instance() or QApplication([])
    win = AnalyzerWindow(replay=key)
    win.timer.stop()
    try:
        rec = Recording(key)
        assert rec.samples.shape == (6000, 8)
        assert np.isfinite(rec.samples).all()
        win.sim_origin -= 61
        win._tick()
        win.future.result(timeout=5)
        win._tick()
        assert win.end_index == 5999 and win.source.isEnabled()
        bpm = np.interp(61, rec.truth[:, 0], rec.truth[:, 1])
        for path, card in zip(win.spectra, win.cards):
            assert card.truth.value() == pytest.approx(bpm / 60)
            assert card.contrast.text() == f"峰比 {band_contrast(path.amplitudes, bpm):+.1f} dB"
        win.connect_button.click()
        assert win.spectra is None and win.sim_count == 0
    finally:
        win.close()


def test_analyzer_controls_use_same_snapshot_and_clear_stale_results():
    app = QApplication.instance() or QApplication([])
    win = AnalyzerWindow()
    win.timer.stop()
    try:
        win.show()
        _feed(win, 0, 800)
        win.future.result(timeout=5)
        win._tick()
        spectra = win.spectra
        assert win.end_index == 799
        left_filtered = win.waves[0].curves[0].getData()[1].copy()
        win.wave_mode.setCurrentIndex(1)
        assert win.spectra is spectra
        np.testing.assert_allclose(win.waves[0].curves[0].getData()[1][0],
                                   simulation_packet(0).ppg_green / 16)
        assert not np.allclose(win.waves[0].curves[0].getData()[1], left_filtered)
        win.penalty.setChecked(True)
        for path, card in zip(spectra, win.cards):
            np.testing.assert_allclose(card.line.getData()[1], path.amplitudes * path.weights)
            np.testing.assert_allclose(card.before.getData()[1], path.amplitudes)
            assert card.references[0].isVisible()
        win.penalty.setChecked(False)
        assert win.spectra is spectra
        for path, card in zip(spectra, win.cards):
            np.testing.assert_allclose(card.line.getData()[1], path.amplitudes)
            assert card.before.getData()[1] is None
        for channel in ("red", "ir"):
            start = win.stream.quality.expected_count
            _feed(win, start, 800)
            win.light.setCurrentIndex(win.light.findData(channel))
            win.future.result(timeout=5)
            win._tick()
            assert not win.spectra and not win.stream.display
            _feed(win, start + 800, 1)
            np.testing.assert_allclose(win.waves[0].curves[0].getData()[1],
                [getattr(simulation_packet(start + 800), "ppg_" + channel) / 16])
        _feed(win, win.stream.quality.expected_count, 799)
        win.future.result(timeout=5)
        _feed(win, win.stream.quality.expected_count + 1, 1)
        assert win.spectra is None and win.stream.contiguous == 1
        app.processEvents()
    finally:
        win.close()


@pytest.mark.parametrize("mode", ["wired", "ble"])
def test_analyzer_serial_reconnect_uses_real_decoder(monkeypatch, mode):
    writes = []
    opened = []

    class Device:
        def __init__(self, **config):
            assert config["port"] == "COM_TEST" and config["baudrate"] == 115200
            opened.append(self)
            self.is_open = True
            prefix = b"From    784128c58150: " if mode == "ble" else b""
            self.data = bytearray(prefix + make_raw_packet(123, green=160))

        @property
        def in_waiting(self):
            return len(self.data)

        def read(self, size):
            if not self.data:
                time.sleep(0.005)
            block = bytes(self.data[:size])
            del self.data[:size]
            return block

        def write(self, data):
            writes.append(data)
            return len(data)

        def flush(self):
            pass

        def close(self):
            self.is_open = False

    monkeypatch.setattr("serial_reader.serial.Serial", Device)
    app = QApplication.instance() or QApplication([])
    win = AnalyzerWindow()
    win.ports.clear()
    win.ports.addItem("COM_TEST", "COM_TEST")
    win.source.setCurrentIndex(win.source.findData(mode))
    win.wave_mode.setCurrentIndex(1)
    try:
        for _ in range(2):
            win.connect_button.click()
            deadline = time.monotonic() + 4
            while not win.stream.display and time.monotonic() < deadline:
                app.processEvents()
                time.sleep(0.005)
            assert win.stream.quality.last_sequence == 123
            assert win.stream.display[-1][1] == 10
            assert not win.source.isEnabled()
            win.connect_button.click()
            assert not opened[-1].is_open
            assert win.source.isEnabled() and not win.stream.display and win.spectra is None
        assert len(writes) == (4 if mode == "ble" else 0)
    finally:
        win.close()


def test_disconnect_while_port_is_opening_skips_ble_handshake(monkeypatch):
    entered = threading.Event()
    release = threading.Event()
    operations = []

    class Device:
        is_open = True

        def __init__(self, **kwargs):
            entered.set()
            release.wait(timeout=2)

        def write(self, data):
            operations.append("write")

        def flush(self):
            pass

        def read(self, size):
            operations.append("read")
            reader._running = False
            return b""

        def close(self):
            self.is_open = False

    monkeypatch.setattr("serial_reader.serial.Serial", Device)
    reader = SerialReader("COM_TEST", bind_mac=True)
    reader.start()
    try:
        assert entered.wait(timeout=2)
        # Allow run() to finish opening only after stop() requested interruption.
        threading.Timer(0.05, release.set).start()
        reader.stop()
        assert not reader.isRunning() and operations == []
    finally:
        release.set()
        reader.stop()
