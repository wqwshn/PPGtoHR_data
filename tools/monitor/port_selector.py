"""串口按系统提供的设备信息分类；不打开端口探测设备。"""
import re

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QComboBox, QListView, QStyle, QStyleOptionComboBox, QStylePainter


def port_description(port, language: str = "zh") -> tuple[int, str, str]:
    device = port.device
    description = getattr(port, "description", None) or ""
    product = getattr(port, "product", None) or ""
    hwid = getattr(port, "hwid", None) or ""
    identity = f"{description} {product}".upper()
    bluetooth = hwid.upper().startswith(("BTHENUM\\", "BTHMODEM\\"))
    usb = not bluetooth and (getattr(port, "vid", None) is not None or "USB" in hwid.upper())
    if bluetooth:
        name = "蓝牙虚拟串口" if language == "zh" else "Bluetooth virtual port"
        priority = 2
    elif usb:
        chip = re.search(r"\bCH\d{3}[A-Z]?\b", identity)
        if re.search(r"\bHJ[- ]?380\b", identity):
            name = "HJ-380 接收器" if language == "zh" else "HJ-380 receiver"
        else:
            prefix = f"{chip.group()} " if chip else ""
            name = prefix + ("USB 转串口" if language == "zh" else "USB serial")
        priority = 0
    else:
        name = description if description and description != device else (
            "其他串口" if language == "zh" else "Other serial port")
        priority = 1
    label = f"{device} · {name}"
    details = [label]
    for value in (description, getattr(port, "manufacturer", None), product, hwid):
        if value and value not in details:
            details.append(value)
    return priority, label, "\n".join(details)


class SerialPortComboBox(QComboBox):
    """收起时只显示端口号，展开时显示分类和设备名。"""

    _PORT_ROLE = Qt.UserRole + 1
    _TOGGLE_ROLE = Qt.UserRole + 2

    def __init__(self, parent=None):
        super().__init__(parent)
        self._ports = None
        self._language = "zh"
        self._show_all = False
        self._selected_port = None
        self.setView(QListView(self))
        self.currentIndexChanged.connect(self._on_index_changed)

    def refresh_ports(self, language: str = "zh") -> None:
        from serial.tools.list_ports import comports

        self._language = language
        self._ports = sorted(comports(), key=lambda port: (
            port_description(port, language)[0],
            [int(part) if part.isdigit() else part for part in re.split(r"(\d+)", port.device)]))
        self._populate(self.currentData())

    def _populate(self, selected) -> None:
        language = self._language
        ports = [port for port in self._ports
                 if self._show_all or port_description(port, language)[0] == 0]
        blocked = self.blockSignals(True)
        try:
            self.clear()
            for port in ports:
                _, label, tooltip = port_description(port, language)
                self.addItem(label, port.device)
                index = self.count() - 1
                self.setItemData(index, port, self._PORT_ROLE)
                self.setItemData(index, tooltip, Qt.ToolTipRole)
            if not ports:
                if self._show_all:
                    text = "未发现串口" if language == "zh" else "No ports found"
                else:
                    text = "未发现 USB 串口" if language == "zh" else "No USB ports found"
                self.addItem(text, None)
            self.addItem(self._toggle_text(), None)
            self.setItemData(self.count() - 1, True, self._TOGGLE_ROLE)
            index = self.findData(selected) if selected else -1
            self.setCurrentIndex(index if index >= 0 else 0)
            self._selected_port = self.currentData()
        finally:
            self.blockSignals(blocked)
        self._update_tooltip()

    def set_language(self, language: str) -> None:
        self._language = language
        if self._ports is not None:
            self._populate(self.currentData())

    def _toggle_text(self) -> str:
        if self._show_all:
            return "仅显示 USB 串口" if self._language == "zh" else "Show USB ports only"
        return "显示全部串口" if self._language == "zh" else "Show all ports"

    def _on_index_changed(self, index: int) -> None:
        if self.itemData(index, self._TOGGLE_ROLE):
            self._show_all = not self._show_all
            self._populate(self._selected_port)
            QTimer.singleShot(0, self._reopen_popup)
            return
        self._selected_port = self.currentData()
        self._update_tooltip()

    def _reopen_popup(self) -> None:
        if self.isEnabled() and self.isVisible():
            self.showPopup()

    def _update_tooltip(self) -> None:
        self.setToolTip(self.currentData(Qt.ToolTipRole) or self.currentText())

    def showPopup(self):
        width = max((self.fontMetrics().horizontalAdvance(self.itemText(i))
                     for i in range(self.count())), default=0)
        self.view().setMinimumWidth(min(640, max(360, width + 48)))
        super().showPopup()

    def paintEvent(self, event):
        option = QStyleOptionComboBox()
        self.initStyleOption(option)
        option.currentText = self.currentData() or self.currentText()
        painter = QStylePainter(self)
        painter.drawComplexControl(QStyle.CC_ComboBox, option)
        painter.drawControl(QStyle.CE_ComboBoxLabel, option)
