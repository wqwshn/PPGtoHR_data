"""Device metadata must help select a port without changing its COM identity."""
import os
from pathlib import Path
import sys
from types import SimpleNamespace

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/monitor"))

import pytest
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QApplication
from PyQt5.QtTest import QTest
from port_selector import SerialPortComboBox, port_description
from dashboard import MonitorWindow


def usb(device, chip):
    return SimpleNamespace(device=device, description=f"USB-SERIAL {chip} ({device})",
                           vid=0x1A86, hwid="USB VID:PID=1A86:7523", manufacturer="wch.cn")


@pytest.mark.parametrize("port,priority,label", [
    (usb("COM25", "CH343"), 0, "CH343 USB 转串口"),
    (usb("COM5", "CH340"), 0, "CH340 USB 转串口"),
    (usb("COM8", "HJ-380"), 0, "HJ-380 接收器"),
    (usb("COM9", "CP210x"), 0, "USB 转串口"),
    (SimpleNamespace(device="COM16", description="标准串行", hwid="BTHENUM\\VID&0001"),
     2, "蓝牙虚拟串口"),
    (SimpleNamespace(device="COM1"), 1, "其他串口"),
])
def test_device_type_requires_system_evidence(port, priority, label):
    rank, text, tooltip = port_description(port)
    assert rank == priority
    assert text == f"{port.device} · {label}"
    assert text in tooltip
    if "CH340" in text:
        assert "HJ-380" not in text


def test_usb_first_natural_order_selection_and_disconnect(monkeypatch):
    app = QApplication.instance() or QApplication([])
    ports = [SimpleNamespace(device="COM16", hwid="BTHENUM\\xxx"),
             usb("COM25", "CH343"), usb("COM5", "CH340"), SimpleNamespace(device="COM1")]
    monkeypatch.setattr("serial.tools.list_ports.comports", lambda: ports)
    combo = SerialPortComboBox()
    try:
        combo.refresh_ports()
        assert [combo.itemData(i) for i in range(combo.count())
                if combo.itemData(i)] == ["COM5", "COM25"]
        assert combo.itemText(combo.count() - 1) == "显示全部串口"
        assert combo.findData("COM16") == -1
        assert combo.currentData() == "COM5"
        combo.setCurrentIndex(combo.findData("COM25"))
        combo.refresh_ports()
        assert combo.currentData() == "COM25"
        assert "CH343" in combo.toolTip()
        assert "VID:PID" in combo.currentData(Qt.ToolTipRole)
        combo.setCurrentIndex(combo.count() - 1)
        assert combo.currentData() == "COM25"
        assert [combo.itemData(i) for i in range(combo.count())
                if combo.itemData(i)] == ["COM5", "COM25", "COM1", "COM16"]
        assert combo.itemText(combo.count() - 1) == "仅显示 USB 串口"
        combo.setCurrentIndex(combo.findData("COM16"))
        combo.refresh_ports()
        assert combo.currentData() == "COM16"  # Explicit virtual-port choices remain usable.
        ports.clear()
        combo.refresh_ports()
        assert combo.currentData() is None
        assert combo.currentText() == "未发现串口"
    finally:
        combo.close()


def test_no_usb_requires_explicit_show_all_and_can_return_to_usb(monkeypatch):
    app = QApplication.instance() or QApplication([])
    ports = [SimpleNamespace(device="COM16", hwid="BTHENUM\\xxx")]
    monkeypatch.setattr("serial.tools.list_ports.comports", lambda: ports)
    combo = SerialPortComboBox()
    try:
        combo.refresh_ports()
        assert combo.currentData() is None
        assert combo.currentText() == "未发现 USB 串口"
        assert combo.findData("COM16") == -1
        combo.setCurrentIndex(combo.count() - 1)
        assert combo.currentData() == "COM16"
        combo.set_language("en")
        assert combo.itemText(combo.count() - 1) == "Show USB ports only"
        combo.setCurrentIndex(combo.count() - 1)
        assert combo.currentData() is None
        assert combo.currentText() == "No USB ports found"
        assert combo.itemText(combo.count() - 1) == "Show all ports"
        combo.refresh_ports("en")
        assert combo.findData("COM16") == -1
    finally:
        combo.close()


@pytest.mark.parametrize("style", ["Windows", "Fusion"])
def test_popup_filter_click_keeps_a_real_port_selected(monkeypatch, style):
    app = QApplication.instance() or QApplication([])
    previous_style = app.style().objectName()
    app.setStyle(style)
    monkeypatch.setattr("serial.tools.list_ports.comports", lambda: [
        usb("COM25", "CH343"), SimpleNamespace(device="COM16", hwid="BTHENUM\\xxx")])
    combo = SerialPortComboBox()
    try:
        combo.refresh_ports()
        combo.show()
        combo.showPopup()
        app.processEvents()
        for expect_all in (True, False):
            view = combo.view()
            index = combo.model().index(combo.count() - 1, 0)
            QTest.mouseClick(view.viewport(), Qt.LeftButton, pos=view.visualRect(index).center())
            app.processEvents()
            assert combo.currentData() == "COM25"
            assert (combo.findData("COM16") >= 0) == expect_all
            assert view.isVisible()
        combo.hidePopup()
    finally:
        combo.close()
        app.setStyle(previous_style)


def test_connected_refresh_and_language_preserve_port_without_rescanning(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr("serial.tools.list_ports.comports", lambda: [usb("COM25", "CH343")])
    monitor = MonitorWindow()
    try:
        monitor.refresh_ports()
        monitor.set_connected(True)

        def unexpected_scan():
            pytest.fail("Connected refresh or translation must not rescan ports")

        monkeypatch.setattr("serial.tools.list_ports.comports", unexpected_scan)
        monitor.refresh_ports()
        monitor._toggle_language()
        assert monitor._combo_port.currentData() == "COM25"
        assert monitor._combo_port.currentText() == "COM25 · CH343 USB serial"
        assert not monitor._combo_port.isEnabled()
    finally:
        monitor.close()
