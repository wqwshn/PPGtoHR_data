"""Experiment groups, restored metadata and flattened recording previews."""
import os
import sys
from datetime import date
from dataclasses import replace
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/monitor"))

import pytest
from PyQt5.QtWidgets import QApplication, QWidget
from dashboard import DARK_QSS, RecordingInfoDialog
from recording_naming import RecordingMetadata


@pytest.mark.parametrize("token,group", [
    ("run", 0), ("rest", 0), ("quanji", 0),
    ("kaiji", 1), ("wenpiao", 1), ("PnP_up", 1), ("PnP_down", 1), ("huayi", 1),
    ("TYP", 2), ("RUN", 2)])
def test_reopening_metadata_selects_its_experiment_group(tmp_path, token, group):
    app = QApplication.instance() or QApplication([])
    metadata = RecordingMetadata(tmp_path, token, 3, "LYX", date(2026, 10, 27))
    dialog = RecordingInfoDialog(tmp_path, metadata, "zh")
    try:
        assert dialog._experiment_type.currentIndex() == group
        assert dialog._scenario.currentData() == token
        assert dialog._trial.value() == 3
        assert dialog._subject.isHidden() == (group == 1)
        directory = {0: "1027-LYX", 1: "20261027", 2: "pattern_recognition/1027-LYX"}
        assert dialog._directory_preview.text() == str(tmp_path / directory[group])
        dialog.accept()
        assert dialog.recording_metadata == (replace(metadata, subject="") if group == 1 else metadata)
    finally:
        dialog.close()


def test_experiment_groups_filter_scenarios_and_preview_flat_slip_recording(tmp_path):
    app = QApplication.instance() or QApplication([])
    host = QWidget()
    host.setStyleSheet(DARK_QSS)
    dialog = RecordingInfoDialog(tmp_path, None, "zh", host)
    try:
        tabs = dialog._experiment_type
        assert [tabs.tabText(i) for i in range(tabs.count())] == [
            "运动场景采集实验", "信号性能实验", "模式识别实验"]
        assert dialog._scenario.findData("run") >= 0
        assert dialog._scenario.findData("huayi") == -1
        dialog._subject.setText("lyx")
        dialog._record_date.setDate(date(2026, 10, 27))
        tabs.setCurrentIndex(1)
        assert dialog._scenario.findData("run") == -1
        assert {dialog._scenario.itemData(i) for i in range(dialog._scenario.count())} == {
            None, "kaiji", "wenpiao", "PnP_down", "PnP_up", "huayi"}
        dialog._scenario.setCurrentIndex(dialog._scenario.findData("huayi"))
        assert dialog._subject.isHidden()
        assert dialog._subject_label.isHidden()
        assert dialog._directory_preview.text() == str(tmp_path / "20261027")
        assert dialog._file_preview.text() == "huayi1_20261027.csv"
        dialog.accept()
        assert dialog.recording_metadata.scenario_token == "huayi"
        assert dialog.recording_metadata.subject == ""
        assert not list(tmp_path.iterdir())
        tabs.setCurrentIndex(0)
        assert not dialog._subject.isHidden()
        assert dialog._subject.text() == "LYX"
        assert dialog._scenario.currentData() is None
    finally:
        dialog.close()
        host.close()


@pytest.mark.parametrize("lang,tab_name,labels", [
    ("zh", "模式识别实验", [
        "静息放松", "握力计", "单手刷手机", "敲键盘", "执笔写字", "用鼠标",
        "腕部背伸掌屈", "拧瓶盖", "跑步", "开合跳", "跳绳",
    ]),
    ("en", "Pattern recognition experiment", [
        "Resting", "Handgrip", "Smartphone scrolling", "Typing", "Handwriting",
        "Mouse operating", "Wrist extension–flexion", "Bottle-cap twisting",
        "Running", "Jumping jacks", "Rope skipping",
    ]),
])
def test_pattern_recognition_scenarios_and_trial_preview(tmp_path, lang, tab_name, labels):
    app = QApplication.instance() or QApplication([])
    existing_dir = tmp_path / "pattern_recognition" / "1027-LYX"
    existing_dir.mkdir(parents=True)
    (existing_dir / "SPS2_LYX_1027.csv").touch()
    dialog = RecordingInfoDialog(tmp_path, None, lang)
    try:
        dialog._subject.setText("lyx")
        dialog._record_date.setDate(date(2026, 10, 27))
        dialog._experiment_type.setCurrentIndex(2)
        assert dialog._experiment_type.tabText(2) == tab_name
        tokens = ["RST", "HG", "SPS", "TYP", "HW", "MO", "WEF", "BCT", "RUN", "JJ", "RS"]
        assert [dialog._scenario.itemData(i) for i in range(dialog._scenario.count())] == [
            None, *tokens,
        ]
        assert [dialog._scenario.itemText(i) for i in range(1, dialog._scenario.count())] == [
            f"{label} ({token})" for label, token in zip(labels, tokens)
        ]
        dialog._scenario.setCurrentIndex(dialog._scenario.findData("SPS"))
        assert dialog._file_preview.text() == "SPS3_LYX_1027.csv"
        dialog._scenario.setCurrentIndex(dialog._scenario.findData("MO"))
        assert dialog._file_preview.text() == "MO1_LYX_1027.csv"
    finally:
        dialog.close()
