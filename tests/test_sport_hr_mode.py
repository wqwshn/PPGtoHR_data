"""Unit and integration tests for Sport-HR dedicated collection & Green-only firmware mode."""
from __future__ import annotations

import csv
import json
import os
import sys
from datetime import date
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "monitor"))

from PyQt5.QtWidgets import QApplication, QLabel, QPushButton
from firmware_build import BUILD, FirmwareSettings, flash_args
from firmware_panel import FirmwarePanel
from protocol import RawDataPacket
from raw_data_panel import compute_ctd_temp_ratio
from recording_naming import RecordingMetadata, build_recording_paths, ensure_recording_available
from sport_hr_protocol import (
    SPORT_HR_SUBDIR,
    SubjectProfile,
    chinese_name_to_initials,
    count_completed_scenarios,
    load_subjects,
    registry_path,
    suggest_next_subject_code,
    upsert_subject,
)
from workbench import Workbench


# ── Offline Chinese -> Pinyin initials ───────────────────────────────────

@pytest.mark.parametrize(
    ("name", "expected"),
    [
        ("张三", "ZS"),
        ("李四", "LS"),
        ("王小明", "WXM"),
        ("欧阳修", "OYX"),
        ("曾国藩", "ZGF"),
        ("单田芳", "STF"),
        ("沈括", "SK"),
        ("仇英", "QY"),
        ("解缙", "XJ"),
        ("查良镛", "ZLY"),
        ("翟志刚", "ZZG"),
        ("闫梓轩", "YZX"),
        ("窦涵睿", "DHR"),
        ("Alice 张", "ALICEZ"),
        ("", ""),
    ],
)
def test_chinese_name_to_initials_handles_common_polyphones_and_level2(name, expected):
    assert chinese_name_to_initials(name) == expected


# ── Subject Registry & Privacy Boundary ──────────────────────────────────

def test_subject_registry_upserts_without_duplicates_and_hides_pii_in_metadata(tmp_path):
    p1 = SubjectProfile(
        name="张三",
        initials="ZS",
        gender="男",
        age=26,
        height_cm=176.5,
        weight_kg=69.0,
        subject_code="S01",
        device_no="2号机",
        env_temp_c=23.5,
        env_humidity_rh=46.0,
        registered_date="2026-12-09",
    )
    upsert_subject(tmp_path, p1)
    assert registry_path(tmp_path).is_file()
    loaded = load_subjects(tmp_path)
    assert len(loaded) == 1
    assert loaded[0].name == "张三" and loaded[0].subject_code == "S01"
    assert suggest_next_subject_code(loaded) == "S02"

    # Editing same subject code updates in-place instead of appending a duplicate row.
    p1_edit = SubjectProfile(
        name="张三",
        initials="ZS",
        gender="男",
        age=27,
        height_cm=177.0,
        weight_kg=68.5,
        subject_code="S01",
        device_no="3号机",
        env_temp_c=24.0,
        env_humidity_rh=48.0,
        registered_date="2026-12-09",
    )
    upsert_subject(tmp_path, p1_edit)
    loaded = load_subjects(tmp_path)
    assert len(loaded) == 1
    assert loaded[0].age == 27 and loaded[0].device_no == "3号机"

    # Non-PII metadata must never include Chinese real name.
    non_pii = p1_edit.to_non_pii_metadata()
    assert "name" not in non_pii
    assert "张三" not in json.dumps(non_pii, ensure_ascii=False)
    assert non_pii["subject_code"] == "S01"
    assert non_pii["height_cm"] == 177.0 and non_pii["weight_kg"] == 68.5


def test_sport_hr_paths_and_scenario_completion_counts(tmp_path):
    rec_date = date(2026, 12, 9)
    meta = RecordingMetadata(tmp_path, "strength", 1, "ZS", rec_date, subdir=SPORT_HR_SUBDIR)
    paths = build_recording_paths(meta)
    assert paths.directory == tmp_path / "sport_hr" / "1209-ZS"
    assert paths.raw_path == paths.directory / "strength1_ZS_1209.csv"

    paths.directory.mkdir(parents=True)
    paths.raw_path.touch()
    paths.status_path.touch()
    (paths.directory / "run1_ZS_1209.csv").touch()
    (paths.directory / "run2_ZS_1209.csv").touch()
    (paths.directory / "run2_ZS_1209_polar_hr.csv").touch()

    counts = count_completed_scenarios(tmp_path, "ZS", rec_date)
    assert counts["strength"] == 1
    assert counts["run"] == 2
    assert counts["hiit"] == 0
    assert counts["rope"] == 0

    with pytest.raises(FileExistsError):
        ensure_recording_available(paths)


# ── STM32 Green-Only Firmware Constants & Flash Preset ───────────────────

def test_firmware_green_only_constants_and_main_integration():
    main_h = (ROOT / "Core" / "Inc" / "main.h").read_text(encoding="utf-8")
    rate_h = (ROOT / "Core" / "Inc" / "sample_rate_config.h").read_text(encoding="utf-8")
    main_c = (ROOT / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    cmake = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")

    assert "#define MODE_GREEN_ONLY 2" in main_h
    assert 'ppg_option(CURRENT_WORK_MODE "0|1|2")' in cmake
    assert "#define MAX30101_GREEN_ONLY_SPO2_CONFIG_VAL    0x73U" in rate_h
    assert "#define MAX30101_GREEN_ONLY_FIFO_CONFIG_VAL    0x5FU" in rate_h
    assert "#define MAX30101_GREEN_ONLY_CTRL1_VAL          0x03U" in rate_h
    assert "#define MAX30101_GREEN_ONLY_CTRL2_VAL          0x00U" in rate_h
    assert "#define MAX30101_GREEN_ONLY_LED3_PA_VAL        0xFFU" in rate_h
    assert "#define MAX30101_GREEN_ONLY_LED4_PA_VAL        0xFFU" in rate_h
    assert "#define MAX30101_GREEN_ONLY_FIFO_SAMPLE_BYTES  3U" in rate_h
    assert "PPG_Config_GreenOnly_Hardcoded" in main_c


def test_firmware_sport_hr_preset_isolates_build_and_preserves_runtime_prefs(monkeypatch):
    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: cls(acquisition_debug=1)))
    app = QApplication.instance() or QApplication([])
    panel = FirmwarePanel(lambda: True)
    try:
        panel.select_sport_hr_preset()
        chosen = panel.settings()
        assert chosen.sport_hr == 1
        assert chosen.profile == "sport-hr"
        assert chosen.build_dir == BUILD / "sport-hr"
        args = chosen.cmake_args()
        for expected in (
            "-DPPG_DEFAULT_CHANNEL=2",
            "-DCURRENT_WORK_MODE=2",
            "-DENABLE_MIMU_RECOVERY=1",
            "-DENABLE_ACQUISITION_DEBUG=0",
            "-DHOTFILM_FAST_AVERAGE=0",
            "-DENABLE_BOARD_CHECK=0",
        ):
            assert expected in args
        assert "build/desktop/sport-hr/L452CEU6.elf" in flash_args(chosen)[-1]
        assert "仅绿光" in panel.summary.text()

        # Switching back to runtime restores hidden diagnostic preference.
        panel.purpose.setCurrentIndex(panel.purpose.findData(0))
        assert panel.settings().acquisition_debug == 1
        assert panel.settings().sport_hr == 0
    finally:
        panel.close()


def test_firmware_sport_hr_wired_preset_holds_ble_reset_and_isolates_build(monkeypatch, tmp_path):
    orig_load = FirmwareSettings.load
    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: cls(acquisition_debug=1, ble_rf_disabled=7)))
    app = QApplication.instance() or QApplication([])
    panel = FirmwarePanel(lambda: True)
    try:
        panel.select_sport_hr_wired_preset()
        chosen = panel.settings()
        assert chosen.sport_hr == 2
        assert chosen.ble_rf_disabled == 1
        assert chosen.profile == "sport-hr-wired"
        assert chosen.build_dir == BUILD / "sport-hr-wired"
        assert panel.ble.isHidden()
        args = chosen.cmake_args()
        for expected in (
            "-DPPG_DEFAULT_CHANNEL=2",
            "-DCURRENT_WORK_MODE=2",
            "-DBLE_RF_DISABLED=1",
            "-DENABLE_BLE_CONFIG=0",
            "-DENABLE_MIMU_RECOVERY=1",
            "-DENABLE_ACQUISITION_DEBUG=0",
            "-DHOTFILM_FAST_AVERAGE=0",
            "-DENABLE_BOARD_CHECK=0",
        ):
            assert expected in args
        assert "build/desktop/sport-hr-wired/L452CEU6.elf" in flash_args(chosen)[-1]
        assert "保持硬件复位" in panel.summary.text()
        assert "sport-hr-wired" in panel.artifact_note.text()

        # Saving wired Sport-HR preserves hidden runtime RF/debug preferences and reloads into purpose=3.
        saved_path = tmp_path / "firmware.json"
        panel._preferences().save(saved_path)
        reloaded = orig_load(saved_path)
        assert reloaded.sport_hr == 2
        assert reloaded.acquisition_debug == 1
        assert reloaded.ble_rf_disabled == 7
        assert reloaded.profile == "sport-hr-wired"
        assert "-DBLE_RF_DISABLED=1" in reloaded.cmake_args()

        # Switching back to runtime restores hidden diagnostic & RF preferences.
        panel.purpose.setCurrentIndex(panel.purpose.findData(0))
        assert panel.settings().acquisition_debug == 1
        assert panel.settings().ble_rf_disabled == 7
        assert panel.settings().sport_hr == 0
    finally:
        panel.close()

    # Reloading saved sport_hr=2 opens FirmwarePanel directly on the wired Sport-HR preset.
    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: orig_load(saved_path)))
    panel2 = FirmwarePanel(lambda: True)
    try:
        assert panel2.purpose.currentData() == 3
        assert panel2.settings().profile == "sport-hr-wired"
    finally:
        panel2.close()


# ── End-to-End Sport-HR Workbench UI & Recording Flow ────────────────────

def test_sport_hr_workbench_layout_compliance_and_guided_recording(tmp_path, monkeypatch):
    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: cls()))
    app = QApplication.instance() or QApplication([])
    wb = Workbench(simulate=True, sport_hr=True)
    wb.resize(1380, 860)
    wb.show()
    app.processEvents()
    try:
        mon = wb.monitor
        panel = mon._raw_panel
        sidebar = mon._sport_hr_sidebar
        mon._save_dir = tmp_path
        sidebar.set_save_root(tmp_path)

        # 1. Privacy compliance: zero mention of partner name in visible UI text.
        assert "华为" not in wb.windowTitle() and "huawei" not in wb.windowTitle().lower()
        for widget in wb.findChildren((QLabel, QPushButton)):
            txt = widget.text()
            assert "华为" not in txt and "huawei" not in txt.lower()

        # 2. Waveform layout: Red/IR hidden; Green left of stacked Ut1/Ut2; 3-col aux strip collapsible.
        assert mon.sport_hr_mode is True
        assert panel.display_mode == "sport_hr"
        assert not panel._plot_ppg_r.isVisible()
        assert not panel._plot_ppg_ir.isVisible()
        assert panel._plot_ppg_g.isVisible()
        assert panel._plot_Ut1.isVisible()
        assert panel._plot_Ut2.isVisible()
        assert panel._plot_ppg_g.geometry().right() < panel._plot_Ut1.geometry().left()
        assert panel._plot_Ut1.geometry().bottom() < panel._plot_Ut2.geometry().top()
        assert panel._plot_ctd_ref1.isVisible()
        assert panel._plot_ctd_ref2.isVisible()
        assert panel._plot_ctd_ref1.geometry().bottom() < panel._plot_ctd_ref2.geometry().top()
        assert panel._sport_aux_widget.isVisible()
        panel._btn_toggle_aux.click()
        app.processEvents()
        assert not panel._sport_aux_widget.isVisible()
        panel._btn_toggle_aux.click()
        app.processEvents()
        assert panel._sport_aux_widget.isVisible()

        # 3. Polar H10 sync defaults to ON in Sport-HR mode (and auto-simulates when simulating).
        assert panel.polar_sync_enabled is True
        assert mon._polar_manager.is_ready is True

        # 4. One-time subject registration with Chinese name -> automatic initials.
        sidebar._inp_name.setText("张三")
        assert sidebar._inp_initials.text() == "ZS"
        sidebar._inp_age.setValue(25)
        sidebar._inp_height.setValue(175.0)
        sidebar._inp_weight.setValue(68.0)
        sidebar._inp_code.setText("S01")
        sidebar._combo_device.setCurrentIndex(sidebar._combo_device.findData("2号机"))
        sidebar._btn_confirm_subject.click()
        app.processEvents()

        assert sidebar.active_subject is not None
        assert sidebar._form_box.isHidden()
        assert not sidebar._summary_box.isHidden()
        assert registry_path(tmp_path).is_file()

        # 5. Select scenario via dropdown, verify step timeline & progress bar, record, add guided markers, stop.
        assert sidebar._combo_scenario.count() == 5
        sidebar.select_scenario("hiit")
        assert len(sidebar._step_rows) == 9
        sidebar.select_scenario("strength")
        assert len(sidebar._step_rows) == 7
        assert sidebar._progress_bar.value() == 0
        assert all(row.step_state == "pending" for row in sidebar._step_rows)

        sidebar._inp_remark.setText("跪姿俯卧撑")
        meta = sidebar.current_metadata()
        assert meta is not None
        paths = build_recording_paths(meta)

        mon._btn_record.click()
        assert panel.is_recording
        for _ in range(30):
            panel._sim_tick()
        sidebar._btn_guided_marker.click()
        assert sidebar._step_rows[0].step_state == "active"
        assert sidebar._progress_bar.value() >= 1
        for _ in range(20):
            panel._sim_tick()
        mon._btn_marker.click()
        assert sidebar._step_rows[0].step_state == "done"
        assert sidebar._step_rows[1].step_state == "active"
        assert sidebar._progress_bar.value() > 10
        mon._btn_record.click()
        assert not panel.is_recording

        # Verify main 20-col CSV (Red/IR=0 in simulated sport_hr mode), guided Marker notes, and non-PII JSON.
        with paths.raw_path.open(encoding="utf-8-sig", newline="") as f:
            raw_rows = list(csv.DictReader(f))
        assert len(raw_rows) == 50
        assert float(raw_rows[0]["PPG_Green"]) > 0
        assert float(raw_rows[0]["PPG_Red"]) == 0.0
        assert float(raw_rows[0]["PPG_IR"]) == 0.0

        with paths.marker_path.open(encoding="utf-8-sig", newline="") as f:
            marker_rows = list(csv.DictReader(f))
        assert [r["Note"] for r in marker_rows] == ["起始静止开始", "哑铃弯举开始"]

        proc_json = json.loads(
            paths.raw_path.with_name(paths.raw_path.stem + "_processing.json").read_text(encoding="utf-8")
        )
        assert proc_json["sport_hr"]["scenario_token"] == "strength"
        assert proc_json["sport_hr"]["trial_remark"] == "跪姿俯卧撑"
        assert proc_json["sport_hr"]["subject"]["subject_code"] == "S01"
        assert "张三" not in json.dumps(proc_json, ensure_ascii=False)

        # Completion badge & dropdown text updated and next trial auto-incremented!
        assert sidebar._lbl_scenario_badge.text() == "✓ 1次"
        assert "✓ 力量训练" in sidebar._combo_scenario.currentText()
        assert sidebar._lbl_progress_pill.text() == "1/4 核心完成"
        assert sidebar._spin_trial.value() == 2

        # 6. Light / Dark theme toggle propagates across workbench, plots, sidebar, and firmware panel.
        assert wb.theme_name == "dark"
        assert panel._plot_ppg_g.backgroundBrush().color().name() == "#111b27"
        wb.theme_button.click()
        app.processEvents()
        assert wb.theme_name == "light"
        assert wb.theme_button.text() == "深色模式"
        assert mon.theme_name == "light"
        assert panel._plot_ppg_g.backgroundBrush().color().name() == "#ffffff"
        assert sidebar._theme.name == "light"
        assert wb.firmware._theme.name == "light"
        wb.theme_button.click()
        app.processEvents()
        assert wb.theme_name == "dark"
        assert wb.theme_button.text() == "浅色模式"
        assert panel._plot_ppg_g.backgroundBrush().color().name() == "#111b27"

        # 7. Switching back to standard mode restores Red & IR plots cleanly.
        wb.sport_hr_button.click()
        app.processEvents()
        assert mon.sport_hr_mode is False
        assert panel.display_mode == "standard"
        assert panel._plot_ppg_r.isVisible()
        assert panel._plot_ppg_ir.isVisible()
    finally:
        wb.close()


def test_sport_hr_protocol_completes_progress_bar_to_100(tmp_path, monkeypatch):
    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: cls()))
    app = QApplication.instance() or QApplication([])
    wb = Workbench(simulate=False, sport_hr=True, theme="light")
    try:
        sidebar = wb.monitor._sport_hr_sidebar
        sidebar.set_save_root(tmp_path)
        sidebar.select_scenario("rope")
        assert len(sidebar._step_rows) == 5
        sidebar.on_recording_started()
        assert sidebar._progress_bar.value() == 0

        # Step through all 6 markers of rope (5 phases + terminal marker).
        notes = [sidebar.consume_next_marker_note() for _ in range(6)]
        assert notes[0] == "起始静止开始"
        assert notes[-1] == "结束静止完成"
        assert sidebar._progress_bar.value() == 100
        assert sidebar._lbl_protocol_pct.text() == "100%"
        assert all(row.step_state == "done" for row in sidebar._step_rows)
        sidebar.on_recording_stopped()
    finally:
        wb.close()


def test_ctd_temp_ratio_conversion_and_sport_hr_curve_data(monkeypatch):
    import math

    assert math.isclose(compute_ctd_temp_ratio(1200.0, 600.0), 2.0, rel_tol=1e-9)
    assert math.isclose(compute_ctd_temp_ratio(1198.0, 601.0), 1198.0 / 597.0, rel_tol=1e-9)
    assert math.isnan(compute_ctd_temp_ratio(600.0, 600.0))
    assert math.isnan(compute_ctd_temp_ratio(math.nan, 600.0))

    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: cls()))
    app = QApplication.instance() or QApplication([])
    wb = Workbench(simulate=False, sport_hr=True)
    try:
        panel = wb.monitor._raw_panel
        panel.handle_raw_data(
            RawDataPacket(
                Ut2=1200.0, Ut1=1250.0, Uc2=600.0, Uc1=500.0,
                acc_x=0.0, acc_y=0.0, acc_z=1.0,
                gyro_x=0.0, gyro_y=0.0, gyro_z=0.0,
                ppg_green=50000, ppg_red=0, ppg_ir=0, sequence=1,
            )
        )
        # Second packet with Ut1 == Uc1 verifies NaN guard does not crash plotting.
        panel.handle_raw_data(
            RawDataPacket(
                Ut2=1500.0, Ut1=500.0, Uc2=500.0, Uc1=500.0,
                acc_x=0.0, acc_y=0.0, acc_z=1.0,
                gyro_x=0.0, gyro_y=0.0, gyro_z=0.0,
                ppg_green=50000, ppg_red=0, ppg_ir=0, sequence=2,
            )
        )
        panel._update_plots()
        _, y1 = panel._curve_ctd_ref1.getData()
        _, y2 = panel._curve_ctd_ref2.getData()
        assert math.isclose(float(y1[0]), 1250.0 / 750.0, rel_tol=1e-6)
        assert math.isnan(float(y1[1]))
        assert math.isclose(float(y2[0]), 2.0, rel_tol=1e-6)
        assert math.isclose(float(y2[1]), 1.5, rel_tol=1e-6)
    finally:
        wb.close()
