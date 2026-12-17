"""Render application dropdowns through their actual parent stylesheets."""
import os
import sys
from pathlib import Path
from types import SimpleNamespace

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/monitor"))

import pytest
from PyQt5.QtCore import QPoint
from PyQt5.QtGui import QPalette
from PyQt5.QtWidgets import QApplication, QStyle, QStyleOptionComboBox
from dashboard import RecordingInfoDialog
from firmware_build import FirmwareSettings
from workbench import Workbench


@pytest.mark.parametrize("style", ["Windows", "Fusion"])
@pytest.mark.parametrize("location", ["acquisition-link", "acquisition-port", "recording-scenario", "recording-signal", "check-port"])
def test_application_dropdowns_match_firmware_dark_theme(monkeypatch, tmp_path, style, location):
    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: cls()))
    monkeypatch.setattr("serial.tools.list_ports.comports", lambda: [
        SimpleNamespace(device="COM_TEST1", description="Test port 1", hwid="USB VID:PID=1234:5678"),
        SimpleNamespace(device="COM_TEST2", description="Test port 2", hwid="USB VID:PID=1234:5678")])
    app = QApplication.instance() or QApplication([])
    previous_style = app.style().objectName()
    app.setStyle(style)
    window = Workbench()
    dialog = None
    try:
        window.show()
        if location == "acquisition-link":
            combo = window.monitor._combo_link
        elif location == "acquisition-port":
            combo = window.monitor._combo_port
        elif location in ("recording-scenario", "recording-signal"):
            dialog = RecordingInfoDialog(tmp_path, None, "zh", window.monitor)
            if location == "recording-signal":
                dialog._experiment_type.setCurrentIndex(1)
            dialog.show()
            combo = dialog._scenario
        else:
            window.tabs.setCurrentIndex(1)
            window.firmware.purpose.setCurrentIndex(1)
            combo = window.firmware.check_panel.port
        app.processEvents()
        combo.showPopup()
        app.processEvents()
        view = combo.view()
        row = 1 if combo.currentIndex() == 0 else 0
        index = combo.model().index(row, 0)
        rect = view.visualRect(index)
        point = view.viewport().mapTo(view.window(),
            QPoint(view.viewport().width() - 12, rect.center().y()))
        background = view.window().grab().toImage().pixelColor(point)
        assert background.alpha() == 255
        assert background.name() == "#1b2a39"
        assert view.palette().color(QPalette.Text).name() == "#e4edf5"
        assert rect.height() >= 34
        view.setCurrentIndex(index)
        app.processEvents()
        selected = view.window().grab().toImage().pixelColor(point)
        assert selected.name() == "#24566c"
        assert view.palette().color(QPalette.HighlightedText).name() == "#ffffff"
        combo.hidePopup()
    finally:
        if dialog is not None:
            dialog.close()
        window.close()
        app.setStyle(previous_style)


@pytest.mark.parametrize("style", ["Windows", "Fusion"])
@pytest.mark.parametrize("language", ["zh", "en"])
def test_capture_link_fits_next_to_the_port_at_minimum_window_size(monkeypatch, style, language):
    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: cls()))
    app = QApplication.instance() or QApplication([])
    previous_style = app.style().objectName()
    app.setStyle(style)
    window = Workbench()
    try:
        window.resize(1000, 750)
        window.show()
        if language == "en":
            window.monitor._toggle_language()
        app.processEvents()
        monitor = window.monitor
        combo = monitor._combo_link
        option = QStyleOptionComboBox()
        combo.initStyleOption(option)
        field = combo.style().subControlRect(QStyle.CC_ComboBox, option, QStyle.SC_ComboBoxEditField, combo)
        assert all(combo.fontMetrics().horizontalAdvance(combo.itemText(i)) <= field.width()
                   for i in range(combo.count()))
        assert combo.geometry().right() < monitor._combo_port.geometry().left()
        assert monitor._combo_port.geometry().right() < monitor._btn_connect.geometry().left()
    finally:
        window.close()
        app.setStyle(previous_style)


@pytest.mark.parametrize("style", ["Windows", "Fusion"])
@pytest.mark.parametrize("location", ["acquisition-link", "sport-hr-scenario", "check-port"])
def test_application_dropdowns_match_light_theme(monkeypatch, style, location):
    monkeypatch.setattr(FirmwareSettings, "load", classmethod(lambda cls: cls()))
    monkeypatch.setattr("serial.tools.list_ports.comports", lambda: [
        SimpleNamespace(device="COM_TEST1", description="Test port 1", hwid="USB VID:PID=1234:5678"),
        SimpleNamespace(device="COM_TEST2", description="Test port 2", hwid="USB VID:PID=1234:5678")])
    app = QApplication.instance() or QApplication([])
    previous_style = app.style().objectName()
    app.setStyle(style)
    window = Workbench(sport_hr=(location == "sport-hr-scenario"), theme="light")
    try:
        window.show()
        if location == "acquisition-link":
            combo = window.monitor._combo_link
        elif location == "sport-hr-scenario":
            combo = window.monitor._sport_hr_sidebar._combo_scenario
        else:
            window.tabs.setCurrentIndex(1)
            window.firmware.purpose.setCurrentIndex(1)
            combo = window.firmware.check_panel.port
        app.processEvents()
        combo.showPopup()
        app.processEvents()
        view = combo.view()
        row = 1 if combo.currentIndex() == 0 else 0
        index = combo.model().index(row, 0)
        rect = view.visualRect(index)
        point = view.viewport().mapTo(view.window(),
            QPoint(view.viewport().width() - 12, rect.center().y()))
        background = view.window().grab().toImage().pixelColor(point)
        assert background.alpha() == 255
        assert background.name() == "#ffffff"
        assert view.palette().color(QPalette.Text).name() == "#0f172a"
        assert rect.height() >= 34
        view.setCurrentIndex(index)
        app.processEvents()
        selected = view.window().grab().toImage().pixelColor(point)
        assert selected.name() == "#0284c7"
        assert view.palette().color(QPalette.HighlightedText).name() == "#ffffff"
        combo.hidePopup()
    finally:
        window.close()
        app.setStyle(previous_style)
