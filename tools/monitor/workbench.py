"""Single desktop entry point for acquisition and firmware management."""
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QMainWindow, QTabWidget, QMessageBox, QPushButton, QScrollArea, QWidget, QHBoxLayout,
)

from dashboard import MonitorWindow, DARK_QSS, ui_font
from firmware_panel import FirmwarePanel
from firmware_build import ROOT
from theme import ThemePalette, get_theme, workbench_qss


class Workbench(QMainWindow):
    def __init__(self, simulate=False, firmware=False, capture_link=None, sport_hr=False, theme="dark"):
        super().__init__()
        from main import AppController
        self._capture_link = capture_link
        self._theme: ThemePalette = get_theme(theme)
        self.setWindowTitle("PPG 工作台 · 采集与烧录")
        self.setFont(ui_font())
        self.resize(1360, 900)
        self.tabs = QTabWidget()
        self.setCentralWidget(self.tabs)
        self.monitor = MonitorWindow(bind_mac=capture_link != "wired", link_locked=capture_link is not None)
        self.monitor.setWindowFlags(Qt.Widget)
        self.monitor.setMinimumSize(1000, 650)
        self.monitor._save_dir = ROOT / "recordings"
        if capture_link is not None:
            self.monitor._save_dir /= capture_link
            label = {'wired': '有线参考', 'wireless': '无线链路'}[capture_link]
            self.setWindowTitle(f"PPG 数据采集 · {label}")
            self.monitor._btn_save_path.setText('有线目录' if capture_link == 'wired' else '无线目录')
        self.monitor._save_dir.mkdir(parents=True, exist_ok=True)
        self.monitor._sport_hr_sidebar.set_save_root(self.monitor._save_dir)
        self.monitor._btn_save_path.setToolTip(str(self.monitor._save_dir))
        self.controller = AppController(self.monitor)
        self.monitor.refresh_ports()
        self.tabs.addTab(self.monitor, "原始数据采集")
        self.firmware = FirmwarePanel(self._prepare_hardware)
        firmware_scroll = QScrollArea()
        firmware_scroll.setWidgetResizable(True)
        firmware_scroll.setFrameShape(QScrollArea.NoFrame)
        firmware_scroll.setWidget(self.firmware)
        self.tabs.addTab(firmware_scroll, "固件配置与烧录")
        self.firmware.acquisition_flashed.connect(self._select_capture_link)
        self.firmware.busy_changed.connect(self._update_hardware_controls)
        self.firmware.check_panel.active_changed.connect(self._update_hardware_controls)
        corner = QWidget()
        corner.setObjectName("workbenchCorner")
        corner.setStyleSheet("QWidget#workbenchCorner { background: transparent; }")
        corner_layout = QHBoxLayout(corner)
        corner_layout.setContentsMargins(0, 3, 10, 3)
        corner_layout.setSpacing(6)

        self.sport_hr_button = QPushButton("运动心率专项")
        self.sport_hr_button.setObjectName("btn_sport_hr_toggle")
        self.sport_hr_button.setCheckable(True)
        self.sport_hr_button.setMinimumHeight(28)
        self.sport_hr_button.setCursor(Qt.PointingHandCursor)
        self.sport_hr_button.setToolTip("切换运动心率专项采集模式（仅绿光 + 桥顶电压左右对照 + 受试者登记与四场景引导）")
        self.sport_hr_button.clicked.connect(self._toggle_sport_hr_mode)
        if capture_link is None:
            corner_layout.addWidget(self.sport_hr_button)

        self.theme_button = QPushButton("浅色模式")
        self.theme_button.setObjectName("btn_theme_toggle")
        self.theme_button.setMinimumHeight(28)
        self.theme_button.setCursor(Qt.PointingHandCursor)
        self.theme_button.setToolTip("切换上位机深色 / 浅色外观主题")
        self.theme_button.clicked.connect(self._toggle_theme)
        corner_layout.addWidget(self.theme_button)

        self.demo_button = QPushButton("开始模拟")
        self.demo_button.setObjectName("btn_demo_toggle")
        self.demo_button.setMinimumHeight(28)
        self.demo_button.setCursor(Qt.PointingHandCursor)
        self.demo_button.clicked.connect(self._toggle_simulation)
        self.monitor._btn_disconnect.clicked.connect(lambda: self._set_demo_button_active(False))
        corner_layout.addWidget(self.demo_button)
        self.tabs.setCornerWidget(corner)
        self.set_theme(self._theme.name)
        if sport_hr and capture_link is None:
            self._apply_sport_hr_mode(True, sync_firmware_preset=True)
        if simulate:
            self._toggle_simulation()
        if firmware:
            self.tabs.setCurrentIndex(1)

    @property
    def theme_name(self) -> str:
        return self._theme.name

    def _toggle_theme(self) -> None:
        self.set_theme("light" if self._theme.name == "dark" else "dark")

    def set_theme(self, theme_name: str) -> None:
        self._theme = get_theme(theme_name)
        th = self._theme
        self.setStyleSheet(workbench_qss(th))
        self.theme_button.setText("深色模式" if th.name == "light" else "浅色模式")

        sport_checked_bg = "#0F5132" if th.name == "dark" else "#15803D"
        sport_checked_border = "#22C55E" if th.name == "dark" else "#166534"
        self.sport_hr_button.setStyleSheet(f"""
            QPushButton#btn_sport_hr_toggle {{
                background: {th.sec_bg};
                color: {th.text};
                border: 1px solid {th.sec_border};
                border-radius: 6px;
                padding: 4px 12px;
                font-weight: 500;
            }}
            QPushButton#btn_sport_hr_toggle:hover {{
                background: {th.sec_hover};
                border-color: {th.accent_light};
                color: {th.text_strong};
            }}
            QPushButton#btn_sport_hr_toggle:checked {{
                background: {sport_checked_bg};
                border-color: {sport_checked_border};
                color: #FFFFFF;
                font-weight: 600;
            }}
        """)
        self.theme_button.setStyleSheet(f"""
            QPushButton#btn_theme_toggle {{
                background: {th.sec_bg};
                color: {th.text};
                border: 1px solid {th.sec_border};
                border-radius: 6px;
                padding: 4px 12px;
                font-weight: 500;
            }}
            QPushButton#btn_theme_toggle:hover {{
                background: {th.sec_hover};
                border-color: {th.accent_light};
                color: {th.text_strong};
            }}
        """)
        self.demo_button.setStyleSheet(f"""
            QPushButton#btn_demo_toggle {{
                background: {th.sec_bg};
                color: {th.text};
                border: 1px solid {th.sec_border};
                border-radius: 6px;
                padding: 4px 14px;
                font-weight: 500;
            }}
            QPushButton#btn_demo_toggle:hover {{
                background: {th.sec_hover};
                border-color: {th.accent_light};
                color: {th.text_strong};
            }}
            QPushButton#btn_demo_toggle[active="true"] {{
                background: {th.primary};
                border-color: {th.accent_light};
                color: #FFFFFF;
                font-weight: 600;
            }}
        """)
        self.monitor.set_theme(th.name)
        self.firmware.set_theme(th.name)

    def _toggle_sport_hr_mode(self):
        self._apply_sport_hr_mode(self.sport_hr_button.isChecked(), sync_firmware_preset=False)

    def _apply_sport_hr_mode(self, enabled: bool, *, sync_firmware_preset: bool = False) -> None:
        if not self.monitor.set_sport_hr_mode(enabled):
            self.sport_hr_button.blockSignals(True)
            self.sport_hr_button.setChecked(self.monitor.sport_hr_mode)
            self.sport_hr_button.blockSignals(False)
            return
        self.sport_hr_button.blockSignals(True)
        self.sport_hr_button.setChecked(enabled)
        self.sport_hr_button.blockSignals(False)
        if self._capture_link is None:
            self.setWindowTitle(
                "运动心率专项采集 · 采集与烧录" if enabled else "PPG 工作台 · 采集与烧录"
            )
            self.tabs.setTabText(0, "运动心率专项采集" if enabled else "原始数据采集")
        if enabled and sync_firmware_preset:
            if self.firmware.purpose.currentData() not in (2, 3):
                self.firmware.select_sport_hr_preset()
            self._select_capture_link(self.firmware.purpose.currentData() == 3)

    def _select_capture_link(self, wired: bool) -> None:
        if self._capture_link is None and not self.monitor._connected:
            combo = self.monitor._combo_link
            combo.setCurrentIndex(combo.findData("wired" if wired else "wireless"))

    def _set_demo_button_active(self, active: bool) -> None:
        self.demo_button.setText("停止模拟" if active else "开始模拟")
        self.demo_button.setProperty("active", active)
        self.demo_button.style().unpolish(self.demo_button)
        self.demo_button.style().polish(self.demo_button)

    def _toggle_simulation(self):
        if self.monitor._raw_panel.is_recording:
            QMessageBox.information(self, "正在录制", "请先停止录制，再切换模拟或真实采集。")
            return
        if self.monitor._simulating:
            self.monitor.stop_simulations()
            self.monitor.set_connected(False)
            self._set_demo_button_active(False)
        else:
            self.controller._disconnect()
            self.monitor._clear_active_panel()
            self.monitor.start_raw_simulation()
            self._set_demo_button_active(True)

    def _update_hardware_controls(self, _active):
        available = not (self.firmware.busy or self.firmware.check_panel.listening)
        self.monitor.setEnabled(available)
        self.demo_button.setEnabled(available)
        self.sport_hr_button.setEnabled(available)

    def _prepare_hardware(self):
        if self.monitor._raw_panel.is_recording:
            QMessageBox.information(self, "正在录制", "请先停止数据录制，再连接目标芯片。")
            return False
        self.controller.cleanup()
        self._set_demo_button_active(False)
        return True

    def closeEvent(self, event):
        if self.firmware.busy:
            QMessageBox.information(self, "操作进行中", "请等待当前编译或烧录结束后再关闭工作台。")
            event.ignore()
            return
        if not self.firmware.check_panel.stop_listening():
            event.ignore()
            return
        self.controller.cleanup()
        self.monitor.close()
        super().closeEvent(event)
