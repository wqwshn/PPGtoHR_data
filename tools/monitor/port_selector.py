"""串口按系统提供的设备信息分类；不打开端口探测设备。"""
import re

from PyQt5.QtCore import Qt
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

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setView(QListView(self))
        self.currentIndexChanged.connect(self._update_tooltip)

    def refresh_ports(self, language: str = "zh") -> None:
        from serial.tools.list_ports import comports

        selected = self.currentData()
        ports = sorted(comports(), key=lambda port: (
            port_description(port, language)[0],
            [int(part) if part.isdigit() else part for part in re.split(r"(\d+)", port.device)]))
        self.clear()
        for port in ports:
            _, label, tooltip = port_description(port, language)
            self.addItem(label, port.device)
            index = self.count() - 1
            self.setItemData(index, port, self._PORT_ROLE)
            self.setItemData(index, tooltip, Qt.ToolTipRole)
        if not ports:
            self.addItem("未发现串口" if language == "zh" else "No ports found", None)
        index = self.findData(selected)
        if index >= 0:
            self.setCurrentIndex(index)
        self._update_tooltip()

    def set_language(self, language: str) -> None:
        for index in range(self.count()):
            port = self.itemData(index, self._PORT_ROLE)
            if port is not None:
                _, label, tooltip = port_description(port, language)
                self.setItemText(index, label)
                self.setItemData(index, tooltip, Qt.ToolTipRole)
        self._update_tooltip()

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
