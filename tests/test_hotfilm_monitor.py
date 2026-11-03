import json
import os
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/monitor"))

import pytest
from PyQt5.QtWidgets import QApplication
from firmware_build import FirmwareSettings
from firmware_panel import FirmwarePanel
from protocol import parse_status_packet
from raw_quality import RawQualityStats
from raw_data_panel import STATUS_CSV_HEADER, status_packet_to_csv_row, status_packet_to_summary
from test_raw_transport_quality import make_status_packet


@pytest.mark.parametrize("ble", [0, 1, 2, 7, 8])
@pytest.mark.parametrize("channel", [0, 1, 2])
def test_average_setting_roundtrip_and_orthogonal_build_options(tmp_path, ble, channel):
    chosen = FirmwareSettings(channel=channel, ble_rf_disabled=ble, hotfilm_average=1)
    path = tmp_path / "firmware.json"
    chosen.save(path)
    assert FirmwareSettings.load(path) == chosen
    assert "-DHOTFILM_FAST_AVERAGE=1" in chosen.cmake_args()
    assert f"-DPPG_DEFAULT_CHANNEL={channel}" in chosen.cmake_args()
    assert "-DPPG_SAMPLE_RATE=100" in chosen.cmake_args()
    assert "高速10点平均" in chosen.summary()


def test_old_settings_still_default_to_original_adc(tmp_path):
    path = tmp_path / "firmware.json"
    path.write_text(json.dumps({"channel": 2, "ble_rf_disabled": 1}), encoding="utf-8")
    chosen = FirmwareSettings.load(path)
    assert chosen.hotfilm_average == 0
    assert "-DHOTFILM_FAST_AVERAGE=0" in chosen.cmake_args()
    with pytest.raises(ValueError):
        FirmwareSettings(hotfilm_average=2)


def test_board_check_forces_baseline_but_preserves_hidden_average_preference(monkeypatch):
    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: cls(hotfilm_average=1)))
    app = QApplication.instance() or QApplication([])
    panel = FirmwarePanel(lambda: True)
    try:
        assert panel.hotfilm.currentData() == 1
        assert panel.settings().hotfilm_average == 1
        panel.purpose.setCurrentIndex(panel.purpose.findData(1))
        assert panel.hotfilm.isHidden()
        assert "-DHOTFILM_FAST_AVERAGE=0" in panel.settings().cmake_args()
        assert panel._preferences().hotfilm_average == 1
        panel.purpose.setCurrentIndex(panel.purpose.findData(0))
        assert panel.settings().hotfilm_average == 1
        panel.hotfilm.setCurrentIndex(panel.hotfilm.findData(0))
        assert "原采集方式" in panel.summary.text()
    finally:
        panel.close()


def test_adc_degradation_summary_and_csv_are_interval_level_and_reset_safely():
    stats = RawQualityStats()
    first = parse_status_packet(make_status_packet(mcu_time_ms=1000, adc_error_counter=8))
    snapshot = stats.observe_status(first)
    assert snapshot.adc_error_delta == 0  # 首次连接不知道前一秒发生了什么。
    second = parse_status_packet(make_status_packet(mcu_time_ms=2000, adc_error_counter=11))
    snapshot = stats.observe_status(second)
    assert snapshot.adc_error_delta == 3
    assert "新增3/累计11" in status_packet_to_summary(second, snapshot, "zh")
    row = status_packet_to_csv_row(second, snapshot, 2.0)
    assert row[STATUS_CSV_HEADER.index("AdcErrorDelta")] == 3
    reset = parse_status_packet(make_status_packet(mcu_time_ms=500, adc_error_counter=1))
    assert stats.observe_status(reset).adc_error_delta == 1
    stats.reset()
    assert stats.observe_status(second).adc_error_delta == 0


def test_adc_counter_wrap_is_not_interpreted_as_billions_of_errors():
    stats = RawQualityStats()
    stats.observe_status(parse_status_packet(make_status_packet(mcu_time_ms=1000, adc_error_counter=0xFFFFFFFE)))
    snapshot = stats.observe_status(parse_status_packet(make_status_packet(mcu_time_ms=2000, adc_error_counter=1)))
    assert snapshot.adc_error_delta == 3
