import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'monitor'))
import pytest
from PyQt5.QtWidgets import QApplication
from firmware_build import FirmwareSettings
from firmware_panel import FirmwarePanel


ROOT = Path(__file__).resolve().parents[1]
GCC = next((ROOT / '.local-tools').glob('xpack-arm-none-eabi-gcc-*/bin/arm-none-eabi-gcc.exe'), None)
GCC = str(GCC) if GCC else shutil.which('arm-none-eabi-gcc')


def test_rf_off_overrides_initialization_and_roundtrips(tmp_path):
    settings = FirmwareSettings(channel=0, ble_init=1, ble_rf_disabled=1)
    assert '-DBLE_RF_DISABLED=1' in settings.cmake_args()
    assert '-DENABLE_BLE_CONFIG=0' in settings.cmake_args()
    path = tmp_path / 'settings.json'
    settings.save(path)
    assert FirmwareSettings.load(path) == settings
    with pytest.raises(ValueError):
        FirmwareSettings(ble_rf_disabled=9)


def test_rf_three_cycle_ui_selection_and_saved_settings(tmp_path, monkeypatch):
    path = tmp_path / 'settings.json'
    app = QApplication.instance() or QApplication([])
    panel = FirmwarePanel(lambda: True)
    panel.purpose.setCurrentIndex(panel.purpose.findData(0))
    panel.rf.setCurrentIndex(panel.rf.findData(0))
    panel.ble.setCurrentIndex(panel.ble.findData(1))
    assert panel.rf.findData(2) >= 0
    panel.rf.setCurrentIndex(panel.rf.findData(2))
    assert not panel.ble.isEnabled()
    settings = panel.settings()
    assert settings.ble_init == 0
    assert settings.ble_rf_disabled == 2
    args = settings.cmake_args()
    assert '-DBLE_RF_EXPERIMENT=1' in args
    for flag in ('BLE_RF_DISABLED', 'ENABLE_BLE_CONFIG', 'BLE_POWER_EXPERIMENT',
                 'BLE_FIXED_MINUS10', 'BLE_BATCH5', 'BLE_SINGLE25'):
        assert f'-D{flag}=0' in args
    settings.save(path)
    load_settings = FirmwareSettings.load
    monkeypatch.setattr(FirmwareSettings, 'load', classmethod(lambda cls: load_settings(path)))
    restored = FirmwarePanel(lambda: True)
    assert restored.settings() == settings
    restored.close()
    panel.close()


def test_standard_ui_uses_explicit_power_configuration():
    app = QApplication.instance() or QApplication([])
    panel = FirmwarePanel(lambda: True)
    panel.purpose.setCurrentIndex(panel.purpose.findData(0))
    panel.rf.setCurrentIndex(panel.rf.findData(0))
    panel.ble.setCurrentIndex(panel.ble.findData(1))
    panel.rf.setCurrentIndex(panel.rf.findData(8))
    assert not panel.ble.isEnabled()
    assert panel.settings().ble_init == 0
    assert panel.settings().ble_rf_disabled == 8
    panel.rf.setCurrentIndex(panel.rf.findData(0))
    assert panel.ble.isEnabled()
    panel.close()


def test_wired_only_is_visible_in_standard_settings_and_restores_legacy_choice(tmp_path, monkeypatch):
    load_settings = FirmwareSettings.load
    monkeypatch.setattr(FirmwareSettings, 'load', classmethod(lambda cls: cls(channel=2)))
    app = QApplication.instance() or QApplication([])
    panel = FirmwarePanel(lambda: True)
    try:
        assert panel.ble.findData(2) >= 0
        panel.ble.setCurrentIndex(panel.ble.findData(2))
        settings = panel.settings()
        assert settings.channel == 2
        assert settings.ble_init == 0 and settings.ble_rf_disabled == 1
        assert not panel.ble.isHidden()
        assert '仅有线' in panel.output_note.text()
        args = settings.cmake_args()
        for flag in ('-DPPG_DEFAULT_CHANNEL=2', '-DBLE_RF_DISABLED=1',
                     '-DENABLE_BLE_CONFIG=0', '-DBLE_RF_EXPERIMENT=0',
                     '-DBLE_POWER_EXPERIMENT=0', '-DENABLE_RAW_DATA_PACKET=1'):
            assert flag in args

        path = tmp_path / 'settings.json'
        settings.save(path)
        monkeypatch.setattr(FirmwareSettings, 'load', classmethod(lambda cls: load_settings(path)))
        restored = FirmwarePanel(lambda: True)
        try:
            assert restored.ble.currentData() == 2
            assert restored.settings() == settings
        finally:
            restored.close()

        # Board check must use its own BLE behavior without losing the runtime choice.
        panel.purpose.setCurrentIndex(panel.purpose.findData(1))
        assert not panel.ble.model().item(panel.ble.findData(2)).isEnabled()
        assert panel.settings().board_check == 1
        assert '-DBLE_RF_DISABLED=0' in panel.settings().cmake_args()
        panel.purpose.setCurrentIndex(panel.purpose.findData(0))
        assert panel.ble.currentData() == 2
        assert panel.settings().ble_rf_disabled == 1

        panel.ble.setCurrentIndex(panel.ble.findData(0))
        assert panel.settings().ble_rf_disabled == 0
        panel.rf.setCurrentIndex(panel.rf.findData(1))
        assert panel.ble.currentData() == 2
    finally:
        panel.close()


@pytest.mark.skipif(not GCC, reason='ARM GCC is required for firmware preprocessing')
@pytest.mark.parametrize('channel', [0, 2])
def test_wired_firmware_holds_ble_reset_and_keeps_raw_uart(channel):
    includes = ['Core/Inc', 'Drivers/CMSIS/Include', 'Drivers/CMSIS/DSP/Include',
                'Drivers/CMSIS/Device/ST/STM32L4xx/Include', 'Drivers/STM32L4xx_HAL_Driver/Inc']
    options = [GCC, '-E', '-P', '-DSTM32L452xx', '-DUSE_HAL_DRIVER',
               f'-DPPG_DEFAULT_CHANNEL={channel}', '-DBLE_RF_DISABLED=1', '-DENABLE_BLE_CONFIG=0',
               *[f'-I{ROOT / path}' for path in includes]]

    def preprocess(name):
        result = subprocess.run(options + [str(ROOT / 'Core/Src' / name)],
                                capture_output=True, check=True)
        return result.stdout.decode('utf-8', errors='replace')

    gpio = preprocess('gpio.c').split('void MX_GPIO_Init(void)', 1)[1]
    assert re.search(r'HAL_GPIO_WritePin\([^\n]*0x2000[^\n]*GPIO_PIN_SET\)', gpio)
    main = preprocess('main.c').split('int main(void)', 1)[1].split('void SystemClock_Config(void)', 1)[0]
    assert 'BLE_Init();' not in main
    assert re.search(r'HAL_UART_Transmit_DMA\(&huart2,\s*allData,\s*35\)', main)
