import json
import os
import sys
import shutil
import subprocess
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "monitor"))

import pytest
from PyQt5.QtCore import QProcess
from PyQt5.QtWidgets import QApplication, QMessageBox
from firmware_build import FirmwareSettings, flash_args, OPENOCD_CONFIG, tool_environment
from firmware_panel import FirmwarePanel


def test_stlink_config_loads_with_installed_openocd_without_hardware():
    env = tool_environment()
    openocd = shutil.which("openocd", path=env["PATH"])
    if not openocd:
        pytest.skip("OpenOCD is required to validate its transport configuration")
    result = subprocess.run(
        [openocd, "-f", str(OPENOCD_CONFIG), "-c", "shutdown"],
        env=env, capture_output=True, text=True, timeout=15,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_settings_roundtrip_and_explicit_compiler_definitions(tmp_path):
    chosen = FirmwareSettings(channel=1, ble_init=1, work_mode=1, swd_speed=400)
    path = tmp_path / "firmware.json"
    chosen.save(path)
    assert FirmwareSettings.load(path) == chosen
    args = chosen.cmake_args()
    for flag in ("-DPPG_DEFAULT_CHANNEL=1", "-DENABLE_BLE_CONFIG=1",
                 "-DCURRENT_WORK_MODE=1", "-DENABLE_RAW_DATA_PACKET=1", "-DPPG_SAMPLE_RATE=100"):
        assert flag in args
    assert "adapter speed 400" in flash_args(chosen)


@pytest.mark.parametrize("values", [{"channel": 3}, {"ble_init": "1;bad"},
                                    {"work_mode": 3}, {"swd_speed": 999},
                                    {"sport_hr": 3}, {"sport_hr": 1, "board_check": 1},
                                    {"sport_hr": 2, "board_check": 1},
                                    {"sport_hr": 1, "channel": 1}, {"sport_hr": 2, "channel": 1}])
def test_invalid_firmware_settings_are_rejected(values):
    with pytest.raises(ValueError):
        FirmwareSettings(**values)


def test_failed_build_discards_flash_step():
    app = QApplication.instance() or QApplication([])
    panel = FirmwarePanel(lambda: True)
    panel._set_busy(True)
    panel._phase = "编译固件"
    panel._queue = [("烧录与校验", "openocd", [])]
    panel._finished(1, QProcess.NormalExit)
    assert not panel.busy
    assert not panel._queue
    assert "失败" in panel.status.text()
    assert panel.process.state() == QProcess.NotRunning
    panel.close()


def test_flash_cancel_never_prepares_hardware(monkeypatch):
    app = QApplication.instance() or QApplication([])
    calls = []
    panel = FirmwarePanel(lambda: calls.append("hardware"))
    monkeypatch.setattr(QMessageBox, "question", lambda *a: QMessageBox.No)
    panel.start_build(True)
    assert not calls
    assert not panel.busy
    panel.close()


def test_no_ppg_option_is_saved_and_disables_light_mode(tmp_path):
    settings = FirmwareSettings(channel=0)
    path = tmp_path / "firmware.json"
    settings.save(path)
    assert FirmwareSettings.load(path).channel == 0
    assert "-DPPG_DEFAULT_CHANNEL=0" in settings.cmake_args()
    app = QApplication.instance() or QApplication([])
    panel = FirmwarePanel(lambda: True)
    panel.purpose.setCurrentIndex(panel.purpose.findData(0))
    panel.channel.setCurrentIndex(panel.channel.findData(0))
    assert not panel.mode.isEnabled()
    assert "双 IIC 关闭" in panel.summary.text()
    panel.channel.setCurrentIndex(panel.channel.findData(2))
    assert panel.mode.isEnabled()
    panel.close()


def test_mimu_recovery_defaults_on_and_explicit_old_settings_remain_compatible(tmp_path):
    path = tmp_path / "firmware.json"
    path.write_text('{"channel": 2, "ble_init": 0}', encoding="utf-8")
    settings = FirmwareSettings.load(path)
    assert settings.mimu_recovery == 1
    assert "-DENABLE_MIMU_RECOVERY=1" in settings.cmake_args()
    with pytest.raises(ValueError):
        FirmwareSettings(mimu_recovery=2)


def test_mimu_variant_ui_selection_persists_and_controls_build(tmp_path, monkeypatch):
    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: cls()))
    app = QApplication.instance() or QApplication([])
    panel = FirmwarePanel(lambda: True)
    assert panel.mimu.currentData() == 1
    panel.mimu.setCurrentIndex(panel.mimu.findData(1))
    chosen = panel.settings()
    assert chosen.mimu_recovery == 1
    assert "-DENABLE_MIMU_RECOVERY=1" in chosen.cmake_args()
    assert "延时重试与后台恢复" in panel.summary.text()
    path = tmp_path / "firmware.json"
    chosen.save(path)
    assert json.loads(path.read_text(encoding="utf-8"))["mimu_recovery"] == 1
    panel.purpose.setCurrentIndex(panel.purpose.findData(1))
    assert panel.mimu.isHidden()
    assert panel.settings().mimu_recovery == 0
    assert "-DENABLE_MIMU_RECOVERY=0" in panel.settings().cmake_args()
    panel.purpose.setCurrentIndex(panel.purpose.findData(0))
    assert panel.settings().mimu_recovery == 1
    panel.close()
