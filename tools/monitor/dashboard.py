"""
PPG Monitor - 主窗口与心率面板

暗色主题实时监测仪表盘, 包含:
  - MonitorWindow: 顶层窗口, 管理工具栏/面板切换/状态栏
  - HRPanel: 在线心率展示面板
  - StatusDot: 连接状态指示灯

设计系统 (UI/UX Pro Max):
  风格: Dark Mode + Real-Time Monitoring
  配色: Primary #0891B2, Accent #059669
  背景: #0F1923, 卡片: #1A2332
"""

import csv
import os
import time
from collections import deque
from dataclasses import replace
from datetime import date, datetime
from pathlib import Path
from typing import Optional

from PyQt5.QtCore import Qt, QDate, QTimer, pyqtProperty, QSize
from PyQt5.QtGui import QFont, QColor, QFontDatabase
from PyQt5.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QComboBox, QPushButton, QProgressBar, QStatusBar,
    QFrame, QFileDialog, QStackedWidget, QButtonGroup,
    QDateEdit, QDialog, QDialogButtonBox, QFormLayout, QLineEdit,
    QMessageBox, QSpinBox, QSizePolicy, QPlainTextEdit, QListView, QTabBar, QLayout,
)
import pyqtgraph as pg

from protocol import HRPacket
from health_bar import HealthBar
from port_selector import SerialPortComboBox
from polar_h10 import PolarDeviceInfo, PolarManager, PolarSyncRecorder
from recording_naming import (
    MOTION_SCENARIOS, SIGNAL_SCENARIOS, PATTERN_RECOGNITION_SCENARIOS,
    is_signal_scenario, is_pattern_recognition_scenario,
    RecordingMetadata,
    build_recording_paths,
    ensure_recording_available,
    suggest_next_trial,
)
from theme import (
    DARK_THEME,
    ThemePalette,
    app_qss,
    combo_popup_qss,
    get_theme,
    toolbar_qss,
)


# ── 配色常量 (供 raw_data_panel / workbench 复用) ─────────
COLOR_BG = "#0B121B"
COLOR_SURFACE = "#121C29"
COLOR_CARD = "#162231"
COLOR_PLOT_BG = "#111B27"
COLOR_CARD_BORDER = "#25374C"
COLOR_PRIMARY = "#0891B2"
COLOR_TEXT = "#E6EEF7"
COLOR_TEXT_DIM = "#8FA3B8"
COLOR_GREEN = "#22C55E"
COLOR_ORANGE = "#F59E0B"
COLOR_RED = "#EF4444"
COLOR_BLUE = "#3B82F6"
COLOR_POLAR = "#FB7185"

# 心率颜色阈值
HR_COLOR_LOW = COLOR_BLUE        # < 60 BPM
HR_COLOR_NORMAL = COLOR_GREEN    # 60-100 BPM
HR_COLOR_ELEVATED = COLOR_ORANGE # 100-140 BPM
HR_COLOR_HIGH = COLOR_RED        # > 140 BPM

TREND_SECONDS = 60   # 趋势图显示最近 60 秒

# ── 国际化翻译表 ──────────────────────────────────────────
TRANSLATIONS = {
    "zh": {
        "window_title": "PPG Monitor",
        "connect": "连接",
        "disconnect": "断开",
        "refresh": "刷新",
        "clear": "清屏",
        "record": "录制",
        "stop": "停止",
        "marker": "标记",
        "save": "保存",
        "select_save_path": "选择保存路径",
        "recording_info": "实验信息",
        "recording_info_title": "Raw 录制实验信息",
        "recording_root": "保存根目录",
        "recording_type": "实验类型",
        "recording_motion": "运动场景采集实验",
        "recording_signal": "信号性能实验",
        "recording_pattern_recognition": "模式识别实验",
        "recording_scenario": "实验场景",
        "recording_trial": "实验编号",
        "recording_subject": "受试者缩写",
        "recording_date": "实验日期",
        "recording_preview": "文件预览",
        "recording_info_required": "请先填写 Raw 录制实验信息",
        "recording_to": "录制中 ->",
        "record_saved": "录制已保存",
        "record_cancelled": "录制已取消",
        "record_pts": "录制",
        "lang": "EN",
        "disconnected": "未连接",
        "mac_configuring": "正在配置设备绑定...",
        "mac_configured": "已绑定设备 MAC: ",
        "mac_config_failed": "MAC 配置失败，请检查设备",
        "connected": "已连接",
        "simulated": "模拟中",
        "no_ports": "未发现串口",
        "link_wireless": "蓝牙接收",
        "link_wired": "有线接收",
        "link_tooltip": "有线只读取 USB-TTL 串口；蓝牙向 HJ-380 发送设备绑定命令。",
        "algorithm_paths": "算法路径",
        "ppg_signal": "PPG 信号:",
        "calibration": "校准进度:",
        "window": "数据窗口:",
        "sampling_rate": "采样率:",
        "calibrated": "已校准",
        "pending": "待校准",
        "ready": "就绪",
        "filling": "填充中...",
        "rest": "静息",
        "motion": "运动",
        "pkt_count": "数据包",
        "uptime": "运行时间",
        "save_success": "数据已保存",
        "save_fail": "保存失败",
        "clear_confirm": "已清除所有数据",
        # 面板切换
        "panel_hr": "在线心率",
        "panel_raw": "原始数据",
        # 原始数据面板
        "mode": "模式",
        "hr_mode": "心率模式",
        "spo2_mode": "血氧模式",
        "sample_rate": "采样率",
        "rx_rate": "接收",
        "dev_rate": "设备",
        "packet_loss": "丢包率",
        "diag": "诊断",
        "realtime_hr": "实时心率",
        "hr_filling": "填充中",
        "hr_weak": "信号弱",
        "hr_calc": "计算",
        "ppg_green": "PPG Green (nA)",
        "ppg_red": "PPG Red (nA)",
        "ppg_ir": "PPG IR (nA)",
        "bridge_top": "桥顶电压",
        "bridge_mid": "桥中电压",
        "acceleration": "加速度",
        "temperature": "温度",
        # Polar H10 真值同步
        "polar_sync": "同步真值",
        "polar_sync_tip": "开启后点击录制前需 Polar H10 已连接且 HR 与 130Hz ECG 均已出数，并同步保存 _polar_hr.csv 与 _polar_ecg.csv",
        "polar_scan": "扫描",
        "polar_scanning": "扫描中",
        "polar_connect": "连接",
        "polar_disconnect": "断开",
        "polar_no_device": "未发现 Polar H10",
        "polar_disconnected": "未连接",
        "polar_sync_armed": "已开启同步 · 请连接 Polar H10",
        "polar_connecting": "正在连接 Polar H10...",
        "polar_waiting_streams": "已连接 · 等待 HR + ECG...",
        "polar_ready": "已就绪 · HR + 130Hz ECG",
        "polar_sim_ready": "模拟就绪 · HR + 130Hz ECG",
        "polar_reconnecting": "连接断开 · 自动重连中...",
        "polar_disconnect_recording": "断连告警 · 主采集继续 · 重连中",
        "polar_contact_ok": "佩戴正常",
        "polar_contact_poor": "接触不良",
        "polar_not_ready_title": "Polar H10 未就绪",
        "polar_not_ready_msg": "已开启「同步真值」，请先连接 Polar H10 并等待 HR 与 130Hz ECG 数据流就绪后再开始录制。",
        "polar_contact_warn_title": "Polar 胸带接触提醒",
        "polar_contact_warn_msg": "当前检测到 Polar H10 佩戴接触不良 (Contact=0)，建议湿润电极带并调整松紧。\n是否仍要立即开始同步录制？",
        "polar_scan_empty_hint": "未发现 Polar H10：请确认已佩戴胸带并断开手机端 Polar Beat / Flow 连接",
        "polar_preview_label": "真值伴生文件",
        "polar_signal_note": "提示：信号性能实验通常无需 Polar 真值，如需仅录传感器可在主界面取消勾选「同步真值」。",
    },
    "en": {
        "window_title": "PPG Monitor",
        "connect": "Connect",
        "disconnect": "Disconnect",
        "refresh": "Refresh",
        "clear": "Clear",
        "record": "Record",
        "stop": "Stop",
        "marker": "Mark",
        "save": "Save",
        "select_save_path": "Select Save Path",
        "recording_info": "Experiment Info",
        "recording_info_title": "Raw Recording Information",
        "recording_root": "Save root",
        "recording_type": "Experiment type",
        "recording_motion": "Motion collection",
        "recording_signal": "Signal performance",
        "recording_pattern_recognition": "Pattern recognition experiment",
        "recording_scenario": "Scenario",
        "recording_trial": "Trial",
        "recording_subject": "Subject initials",
        "recording_date": "Record date",
        "recording_preview": "File preview",
        "recording_info_required": "Set Raw recording information first",
        "recording_to": "Recording ->",
        "record_saved": "Recording saved",
        "record_cancelled": "Recording cancelled",
        "record_pts": "Rec",
        "lang": "中文",
        "disconnected": "Disconnected",
        "mac_configuring": "Configuring device binding...",
        "mac_configured": "Bound MAC: ",
        "mac_config_failed": "MAC config failed, check device",
        "connected": "Connected",
        "simulated": "Simulated",
        "no_ports": "No ports found",
        "link_wireless": "BLE",
        "link_wired": "Wired",
        "link_tooltip": "Wired reads USB-TTL only; BLE sends binding commands to HJ-380.",
        "algorithm_paths": "Algorithm Paths",
        "ppg_signal": "PPG Signal:",
        "calibration": "Calibration:",
        "window": "Window:",
        "sampling_rate": "Sample Rate:",
        "calibrated": "Calibrated",
        "pending": "Pending",
        "ready": "Ready",
        "filling": "Filling...",
        "rest": "REST",
        "motion": "MOTION",
        "pkt_count": "Packets",
        "uptime": "Uptime",
        "save_success": "Data saved",
        "save_fail": "Save failed",
        "clear_confirm": "All data cleared",
        # 面板切换
        "panel_hr": "Online HR",
        "panel_raw": "Raw Data",
        # 原始数据面板
        "mode": "Mode",
        "hr_mode": "HR Mode",
        "spo2_mode": "SpO2 Mode",
        "sample_rate": "Rate",
        "rx_rate": "RX",
        "dev_rate": "DEV",
        "packet_loss": "Loss",
        "diag": "Diag",
        "realtime_hr": "Realtime HR",
        "hr_filling": "Filling",
        "hr_weak": "Weak signal",
        "hr_calc": "Calc",
        "ppg_green": "PPG Green (nA)",
        "ppg_red": "PPG Red (nA)",
        "ppg_ir": "PPG IR (nA)",
        "bridge_top": "Bridge Top",
        "bridge_mid": "Bridge Mid",
        "acceleration": "Acceleration",
        "temperature": "Temperature",
        # Polar H10 ground-truth sync
        "polar_sync": "Sync Polar",
        "polar_sync_tip": "Require Polar H10 (HR + 130 Hz ECG) before recording and save aligned _polar_hr.csv & _polar_ecg.csv",
        "polar_scan": "Scan",
        "polar_scanning": "Scanning",
        "polar_connect": "Connect",
        "polar_disconnect": "Disconnect",
        "polar_no_device": "No Polar H10",
        "polar_disconnected": "Disconnected",
        "polar_sync_armed": "Sync armed · connect Polar H10",
        "polar_connecting": "Connecting Polar H10...",
        "polar_waiting_streams": "Connected · waiting HR + ECG...",
        "polar_ready": "Ready · HR + 130Hz ECG",
        "polar_sim_ready": "Simulated · HR + 130Hz ECG",
        "polar_reconnecting": "Link lost · reconnecting...",
        "polar_disconnect_recording": "Drop alert · sensor recording continues",
        "polar_contact_ok": "Contact OK",
        "polar_contact_poor": "Poor contact",
        "polar_not_ready_title": "Polar H10 Not Ready",
        "polar_not_ready_msg": "Polar truth sync is enabled. Connect Polar H10 and wait for both HR and 130 Hz ECG streams before recording.",
        "polar_contact_warn_title": "Polar Strap Contact Warning",
        "polar_contact_warn_msg": "Polar H10 reports poor skin contact (Contact=0). Moisten electrodes and adjust the strap.\nStart synchronized recording anyway?",
        "polar_scan_empty_hint": "No Polar H10 found: wear the strap and disconnect Polar Beat / Flow on your phone",
        "polar_preview_label": "Polar companions",
        "polar_signal_note": "Note: Signal performance tests usually do not require Polar truth; uncheck Sync Polar if not needed.",
    },
}

COMBO_POPUP_QSS = combo_popup_qss(DARK_THEME)

DARK_QSS = app_qss(DARK_THEME)


def ui_font(size: int = 10) -> QFont:
    font = QFont("Arial", size)
    font.setFamilies(["Arial", "SimSun"])
    font.setStyleHint(QFont.SansSerif)
    return font


def hr_color(bpm: float) -> str:
    """根据 BPM 返回对应颜色"""
    if bpm < 60:
        return HR_COLOR_LOW
    elif bpm <= 100:
        return HR_COLOR_NORMAL
    elif bpm <= 140:
        return HR_COLOR_ELEVATED
    else:
        return HR_COLOR_HIGH


class StatusDot(QLabel):
    """带脉冲动画的连接状态指示灯"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedSize(14, 14)
        self._opacity = 1.0
        self._connected = False
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._pulse)
        self._phase = 0
        self._update_style()

    def set_connected(self, connected: bool):
        self._connected = connected
        if connected:
            self._timer.start(1000)
        else:
            self._timer.stop()
            self._opacity = 1.0
        self._update_style()

    def _pulse(self):
        self._phase = (self._phase + 1) % 2
        self._opacity = 0.5 if self._phase else 1.0
        self._update_style()

    def _update_style(self):
        color = COLOR_GREEN if self._connected else COLOR_RED
        self.setStyleSheet(
            f"background-color: {color}; border-radius: 7px; "
            f"opacity: {int(self._opacity * 255)};"
        )


# ── 顶层窗口 ──────────────────────────────────────────────

class RecordingInfoDialog(QDialog):
    """Collect and preview metadata required for one Raw recording."""

    def __init__(
        self,
        save_root: Path,
        metadata: Optional[RecordingMetadata],
        lang: str,
        parent: Optional[QWidget] = None,
        *,
        polar_sync: bool = False,
        theme_name: str = "dark",
    ) -> None:
        super().__init__(parent)
        self._lang = lang
        self._polar_sync = polar_sync
        self._theme: ThemePalette = get_theme(theme_name)
        th = self._theme
        self._confirmed_metadata: Optional[RecordingMetadata] = None
        t = TRANSLATIONS[lang]
        self.setWindowTitle(t["recording_info_title"])
        self.setModal(True)
        self.setMinimumWidth(720)
        self.setStyleSheet(app_qss(th))

        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(12)
        form = QFormLayout()
        form.setSpacing(10)
        layout.addLayout(form)

        self._root_input = QLineEdit(str(save_root))
        self._root_input.setReadOnly(True)
        root_row = QWidget()
        root_layout = QHBoxLayout(root_row)
        root_layout.setContentsMargins(0, 0, 0, 0)
        root_layout.setSpacing(6)
        root_layout.addWidget(self._root_input, 1)
        browse_button = QPushButton("...")
        browse_button.setFixedWidth(34)
        browse_button.setStyleSheet("QPushButton { padding: 5px 6px; }")
        browse_button.clicked.connect(self._browse_root)
        root_layout.addWidget(browse_button)
        form.addRow(t["recording_root"], root_row)

        self._experiment_type = QTabBar()
        self._experiment_type.addTab(t["recording_motion"])
        self._experiment_type.addTab(t["recording_signal"])
        self._experiment_type.addTab(t["recording_pattern_recognition"])
        self._experiment_type.setExpanding(True)
        self._experiment_type.setDrawBase(False)
        self._experiment_type.setStyleSheet(f"""
            QTabBar::tab {{ background: {th.card}; color: {th.text_dim};
                border: 1px solid {th.sec_border}; padding: 9px 16px; border-radius: 6px; margin-right: 4px; }}
            QTabBar::tab:selected {{ background: {th.tab_selected_bg if th.name == 'light' else '#204A60'}; color: #FFFFFF;
                border-color: {th.accent_light}; font-weight: 600; }}
        """)
        form.addRow(t["recording_type"], self._experiment_type)
        self._scenario = QComboBox()
        self._scenario.setView(QListView(self._scenario))
        form.addRow(t["recording_scenario"], self._scenario)

        self._trial = QSpinBox()
        self._trial.setRange(1, 9999)
        form.addRow(t["recording_trial"], self._trial)

        self._subject = QLineEdit()
        self._subject.setMaxLength(8)
        self._subject.setPlaceholderText("LYX")
        self._subject_label = QLabel(t["recording_subject"])
        form.addRow(self._subject_label, self._subject)

        self._record_date = QDateEdit(QDate.currentDate())
        self._record_date.setCalendarPopup(True)
        self._record_date.setDisplayFormat("yyyy-MM-dd")
        form.addRow(t["recording_date"], self._record_date)

        self._directory_preview = QLabel("--")
        self._directory_preview.setWordWrap(True)
        self._directory_preview.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self._directory_preview.setStyleSheet(f"color: {th.text_dim};")
        self._file_preview = QLabel("--")
        self._file_preview.setWordWrap(True)
        self._file_preview.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self._file_preview.setStyleSheet(f"color: {th.accent_light}; font-weight: 600;")
        form.addRow(t["recording_preview"], self._directory_preview)
        form.addRow("", self._file_preview)

        self._polar_preview_label = QLabel(t["polar_preview_label"])
        self._polar_preview = QLabel("--")
        self._polar_preview.setWordWrap(True)
        self._polar_preview.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self._polar_preview.setStyleSheet(f"color: {th.polar};")
        form.addRow(self._polar_preview_label, self._polar_preview)
        self._polar_preview_label.setVisible(self._polar_sync)
        self._polar_preview.setVisible(self._polar_sync)

        self._polar_signal_note = QLabel(t["polar_signal_note"])
        self._polar_signal_note.setWordWrap(True)
        self._polar_signal_note.setStyleSheet(
            f"color: {th.orange}; background: {th.orange_bg}; border: 1px solid {th.orange_border}; "
            f"border-radius: 6px; padding: 6px 10px; font-size: 9pt;"
        )
        self._polar_signal_note.hide()
        layout.addWidget(self._polar_signal_note)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        cancel_btn = buttons.button(QDialogButtonBox.Cancel)
        if cancel_btn is not None:
            cancel_btn.setStyleSheet(
                f"QPushButton {{ background: {th.sec_bg}; color: {th.text}; "
                f"border: 1px solid {th.sec_border}; padding: 6px 16px; border-radius: 6px; }}"
                f"QPushButton:hover {{ background: {th.sec_hover}; }}"
            )
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

        self._experiment_type.currentChanged.connect(self._set_experiment_type)
        self._set_experiment_type(0)
        if metadata is not None:
            self._root_input.setText(str(metadata.save_root))
            if is_signal_scenario(metadata.scenario_token):
                self._experiment_type.setCurrentIndex(1)
            elif is_pattern_recognition_scenario(metadata.scenario_token):
                self._experiment_type.setCurrentIndex(2)
            scenario_index = self._scenario.findData(metadata.scenario_token)
            self._scenario.setCurrentIndex(max(scenario_index, 0))
            self._trial.setValue(metadata.trial)
            self._subject.setText(metadata.subject)
            self._record_date.setDate(
                QDate(metadata.record_date.year, metadata.record_date.month, metadata.record_date.day)
            )

        self._scenario.currentIndexChanged.connect(self._suggest_trial)
        self._subject.textChanged.connect(self._normalize_subject)
        self._subject.textChanged.connect(self._suggest_trial)
        self._record_date.dateChanged.connect(self._suggest_trial)
        self._trial.valueChanged.connect(self._update_preview)
        self._update_preview()

    @property
    def recording_metadata(self) -> Optional[RecordingMetadata]:
        return self._confirmed_metadata

    def _set_experiment_type(self, index: int) -> None:
        pattern_options = tuple(
            (en if self._lang == "en" else zh, token)
            for zh, en, token in PATTERN_RECOGNITION_SCENARIOS
        )
        options = (MOTION_SCENARIOS, SIGNAL_SCENARIOS, pattern_options)[index]
        self._subject.setVisible(index != 1)
        self._subject_label.setVisible(index != 1)
        self._polar_signal_note.setVisible(self._polar_sync and index == 1)
        self._scenario.blockSignals(True)
        self._scenario.clear()
        self._scenario.addItem("--", None)
        for label, token in options:
            self._scenario.addItem(f"{label} ({token})", token)
        self._scenario.blockSignals(False)
        self._suggest_trial()

    def _browse_root(self) -> None:
        path = QFileDialog.getExistingDirectory(
            self, TRANSLATIONS[self._lang]["select_save_path"], self._root_input.text()
        )
        if path:
            self._root_input.setText(path)
            self._suggest_trial()

    def _normalize_subject(self, text: str) -> None:
        uppercase = text.upper()
        if uppercase != text:
            self._subject.setText(uppercase)

    def _metadata_from_fields(self) -> RecordingMetadata:
        selected_date = self._record_date.date()
        scenario = self._scenario.currentData()
        return RecordingMetadata(
            save_root=Path(self._root_input.text()),
            scenario_token=scenario,
            trial=self._trial.value(),
            subject="" if is_signal_scenario(scenario) else self._subject.text().strip(),
            record_date=date(selected_date.year(), selected_date.month(), selected_date.day()),
        )

    def _suggest_trial(self, *args: object) -> None:
        try:
            self._trial.setValue(suggest_next_trial(self._metadata_from_fields()))
        except ValueError:
            pass
        self._update_preview()

    def _update_preview(self, *args: object) -> None:
        try:
            paths = build_recording_paths(self._metadata_from_fields())
        except ValueError:
            self._directory_preview.setText("--")
            self._file_preview.setText("--")
            self._polar_preview.setText("--")
            return
        self._directory_preview.setText(str(paths.directory))
        self._file_preview.setText(paths.raw_path.name)
        self._polar_preview.setText(
            f"{paths.polar_hr_path.name}  ·  {paths.polar_ecg_path.name}"
        )

    def accept(self) -> None:
        try:
            self._confirmed_metadata = self._metadata_from_fields()
            build_recording_paths(self._confirmed_metadata)
        except ValueError as exc:
            QMessageBox.warning(self, self.windowTitle(), str(exc))
            return
        super().accept()


class MonitorWindow(QMainWindow):
    """统一监测主窗口: 管理工具栏、面板切换和状态栏"""

    def __init__(self, parent=None, bind_mac=True, link_locked=False, theme_name: str = "dark"):
        super().__init__(parent)
        self._bind_mac = bind_mac
        self._capture_link_locked = link_locked
        self._lang = "zh"
        self._theme: ThemePalette = get_theme(theme_name)
        self._conn_style_state = "dim"
        self.setWindowTitle(TRANSLATIONS[self._lang]["window_title"])
        self.setMinimumSize(1000, 700)
        self.resize(1200, 750)

        # 默认保存目录
        self._save_dir = Path.home() / "Desktop"
        if not self._save_dir.exists():
            self._save_dir = Path.home()
        self._raw_recording_metadata: Optional[RecordingMetadata] = None

        self.setFont(ui_font())
        self._connected = False
        self._simulating = False
        self._sport_hr_mode = False
        self._sidebar_expanded = True
        self._polar_manager = PolarManager(parent=self)
        self._raw_panel = self._create_raw_panel()
        self._sport_hr_sidebar = self._create_sport_hr_sidebar()
        self._sport_hr_sidebar.hide()

        # 主布局
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setSpacing(6)
        root.setContentsMargins(10, 6, 10, 6)
        self._toolbar = self._build_toolbar()
        root.addWidget(self._toolbar)
        self.health = HealthBar(self)
        root.addWidget(self.health)

        body = QHBoxLayout()
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(8)
        body.addWidget(self._sport_hr_sidebar, 0)
        body.addWidget(self._raw_panel, 1)
        root.addLayout(body, 1)

        # 状态栏
        self._status_bar = QStatusBar()
        self.setStatusBar(self._status_bar)
        self._status_label = QLabel(TRANSLATIONS[self._lang]["disconnected"])
        self._status_bar.addPermanentWidget(self._status_label, 1)
        self._init_capture_log()
        self._bind_polar_manager()

        self.set_theme(self._theme.name)
        self._update_marker_button()

    def _bind_polar_manager(self) -> None:
        pm = self._polar_manager
        panel = self._raw_panel
        panel.set_polar_devices(pm.devices)
        panel.polar_scan_requested.connect(self._start_polar_scan)
        panel.polar_connect_requested.connect(self._connect_polar_device)
        panel.polar_disconnect_requested.connect(pm.disconnect_device)
        panel.polar_sync_toggled.connect(self._on_polar_sync_toggled)

        pm.devices_updated.connect(self._on_polar_devices_updated)
        pm.state_changed.connect(self._on_polar_state_changed)
        pm.readiness_changed.connect(panel.set_polar_readiness)
        pm.hr_updated.connect(panel.handle_polar_hr)
        pm.ecg_updated.connect(panel.handle_polar_ecg)
        pm.battery_updated.connect(panel.set_polar_battery)
        pm.error_occurred.connect(self._on_polar_error)
        pm.unexpected_disconnect.connect(self._on_polar_unexpected_disconnect)
        pm.reconnected.connect(self._on_polar_reconnected)

    def _start_polar_scan(self) -> None:
        if self._polar_manager.start_scan():
            self._raw_panel.set_polar_scanning(True)

    def _on_polar_devices_updated(self, devices: list[PolarDeviceInfo]) -> None:
        self._raw_panel.set_polar_scanning(False)
        self._raw_panel.set_polar_devices(devices)
        if not devices:
            self._status_label.setText(TRANSLATIONS[self._lang]["polar_scan_empty_hint"])

    def _connect_polar_device(self, device: PolarDeviceInfo) -> None:
        # 自动勾选「同步真值」（信号性能场景保持用户当前选择）
        meta = self._raw_recording_metadata
        if meta is None or not is_signal_scenario(meta.scenario_token):
            if not self._raw_panel.polar_sync_enabled:
                self._raw_panel.set_polar_sync_enabled(True)
        self._polar_manager.connect_device(device)

    def _on_polar_sync_toggled(self, enabled: bool) -> None:
        self.health.refresh()
        if not self._simulating:
            return
        if enabled:
            if not self._polar_manager.is_connected:
                self._polar_manager.start_simulation()
        elif self._polar_manager.is_simulated:
            self._polar_manager.stop_simulation()

    def _on_polar_state_changed(self, state: str, detail: str) -> None:
        self._raw_panel.set_polar_state(
            state, detail, ready=self._polar_manager.is_ready
        )

    def _on_polar_error(self, msg: str) -> None:
        self._status_label.setText(f"Polar: {msg}")
        self.append_capture_log(f"[POLAR] {msg}\n")

    def _on_polar_unexpected_disconnect(self, reason: str) -> None:
        self._raw_panel.handle_polar_disconnect(reason)
        msg = TRANSLATIONS[self._lang]["polar_disconnect_recording"]
        self._status_label.setText(f"Polar: {msg}")
        self.append_capture_log(f"[POLAR] unexpected disconnect: {reason}\n")

    def _on_polar_reconnected(self) -> None:
        self._raw_panel.handle_polar_reconnect()
        self.append_capture_log("[POLAR] reconnected\n")

    def _init_capture_log(self):
        from debug_logging import LogTools
        self._capture_log_dialog = QDialog(self)
        self._capture_log_dialog.setWindowTitle("串口接收日志（连接后自动保存）")
        self._capture_log_dialog.resize(900, 500)
        layout = QVBoxLayout(self._capture_log_dialog)
        self._capture_log_display = QPlainTextEdit()
        self._capture_log_display.setReadOnly(True)
        self._capture_log_display.setMaximumBlockCount(2000)
        layout.addWidget(self._capture_log_display)
        self._capture_log_tools = LogTools(self._capture_log_display)
        layout.addWidget(self._capture_log_tools)
        self._btn_capture_log = QPushButton("接收日志")
        self._btn_capture_log.setCursor(Qt.PointingHandCursor)
        self._btn_capture_log.clicked.connect(self._capture_log_dialog.show)
        self._status_bar.addPermanentWidget(self._btn_capture_log)
        self._apply_capture_log_theme()

    def _apply_capture_log_theme(self) -> None:
        th = self._theme
        self._btn_capture_log.setStyleSheet(
            f"QPushButton {{ background: {th.card}; color: {th.text_dim}; "
            f"border: 1px solid {th.border}; border-radius: 5px; padding: 2px 10px; font-size: 9pt; }}"
            f"QPushButton:hover {{ background: {th.sec_hover}; color: {th.text}; border-color: {th.sec_hover_border}; }}"
        )
        self._capture_log_dialog.setStyleSheet(app_qss(th))

    @property
    def theme_name(self) -> str:
        return self._theme.name

    def set_theme(self, theme_name: str) -> None:
        self._theme = get_theme(theme_name)
        th = self._theme
        self.setStyleSheet(app_qss(th))
        self._toolbar.setStyleSheet(toolbar_qss(th))
        self._apply_page_title_style()
        self._apply_conn_label_style()
        self._apply_capture_log_theme()
        self.health.refresh()
        self._raw_panel.set_theme(th.name)
        self._sport_hr_sidebar.set_theme(th.name)

    def _apply_page_title_style(self) -> None:
        th = self._theme
        if self._sport_hr_mode:
            self._page_title.setStyleSheet(
                f"color: {th.pill_sport_text}; background: {th.pill_sport_bg}; "
                f"border: 1px solid {th.pill_sport_border}; "
                f"border-radius: 6px; font-size: 9pt; font-weight: 600; padding: 0 8px;"
            )
        else:
            self._page_title.setStyleSheet(
                f"color: {th.pill_info_text}; background: {th.pill_info_bg}; "
                f"border: 1px solid {th.pill_info_border}; "
                f"border-radius: 6px; font-size: 9pt; font-weight: 600; padding: 0 8px;"
            )

    def _apply_conn_label_style(self) -> None:
        th = self._theme
        mapping = {
            "dim": f"color: {th.text_dim}; font-size: 12px;",
            "warn": f"color: {th.orange}; font-size: 12px;",
            "err": f"color: {th.red}; font-size: 12px;",
            "ok_bold": f"color: {th.green}; font-size: 12px; font-weight: bold;",
            "err_bold": f"color: {th.red}; font-size: 12px; font-weight: bold;",
        }
        self._conn_label.setStyleSheet(mapping.get(self._conn_style_state, mapping["dim"]))

    def set_capture_log(self, path: Path):
        self._capture_log_tools.set_path(path)
        try:
            self._capture_log_display.setPlainText(path.read_text(encoding="utf-8"))
        except (OSError, UnicodeError) as exc:
            self._capture_log_display.setPlainText(f"读取日志失败：{exc}")

    def append_capture_log(self, text: str):
        from debug_logging import append_log_text
        append_log_text(self._capture_log_display, text)

    def _create_raw_panel(self):
        """延迟导入避免循环依赖"""
        from raw_data_panel import RawDataPanel
        return RawDataPanel(self)

    def _create_sport_hr_sidebar(self):
        from sport_hr_sidebar import SportHRSidebar
        sidebar = SportHRSidebar(self._save_dir, self)
        sidebar.marker_requested.connect(self._add_marker_active)
        sidebar.metadata_changed.connect(self._on_sport_hr_metadata_changed)
        return sidebar

    @property
    def sport_hr_mode(self) -> bool:
        return self._sport_hr_mode

    def set_sport_hr_mode(self, enabled: bool) -> bool:
        """Toggle Sport-HR dedicated collection mode without breaking active links."""
        if enabled == self._sport_hr_mode:
            return True
        if self._raw_panel.is_recording:
            QMessageBox.information(self, "正在录制", "请先停止当前录制，再切换采集模式。")
            return False
        self._sport_hr_mode = enabled
        self._sport_hr_sidebar.set_save_root(self._save_dir)
        self._sport_hr_sidebar.setVisible(enabled and self._sidebar_expanded)
        self._btn_toggle_sidebar.setVisible(enabled)
        self._btn_recording_info.setVisible(not enabled)
        self._raw_panel.set_display_mode("sport_hr" if enabled else "standard")
        self.health.refresh()
        if enabled:
            self._page_title.setText("运动心率专项" if self._lang == "zh" else "Sport-HR")
            self._apply_page_title_style()
            if not self._raw_panel.polar_sync_enabled:
                self._raw_panel.set_polar_sync_enabled(True)
            self._on_sport_hr_metadata_changed()
        else:
            self._page_title.setText(TRANSLATIONS[self._lang]["panel_raw"])
            self._apply_page_title_style()
        self._update_sidebar_toggle_button()
        self._update_marker_button()
        return True

    def _toggle_sport_hr_sidebar(self) -> None:
        self._sidebar_expanded = not self._sidebar_expanded
        if self._sport_hr_mode:
            self._sport_hr_sidebar.setVisible(self._sidebar_expanded)
        self._update_sidebar_toggle_button()

    def _update_sidebar_toggle_button(self) -> None:
        if self._lang == "zh":
            self._btn_toggle_sidebar.setText("收起登记" if self._sidebar_expanded else "展开登记")
        else:
            self._btn_toggle_sidebar.setText("Hide Info" if self._sidebar_expanded else "Show Info")

    def _on_sport_hr_metadata_changed(self) -> None:
        if not self._sport_hr_mode or self._raw_panel.is_recording:
            return
        meta = self._sport_hr_sidebar.current_metadata()
        if meta is not None:
            paths = build_recording_paths(meta)
            self._status_label.setText(str(paths.raw_path))

    # ── 工具栏 ───────────────────────────────────────────

    def _build_toolbar(self) -> QFrame:
        frame = QFrame()
        frame.setObjectName("toolbar")
        frame.setStyleSheet(toolbar_qss(self._theme))
        toolbar = QHBoxLayout(frame)
        toolbar.setSizeConstraint(QLayout.SetMinimumSize)
        toolbar.setContentsMargins(10, 5, 10, 5)
        toolbar.setSpacing(6)
        t = TRANSLATIONS[self._lang]

        def add_divider() -> None:
            sep = QFrame()
            sep.setObjectName("toolbarDivider")
            sep.setFixedSize(1, 20)
            toolbar.addWidget(sep)

        self._page_title = QLabel(t["panel_raw"])
        self._page_title.setFixedHeight(28)
        self._page_title.setToolTip("热膜显示与保存均为原始信号（不做中值滤波）")
        self._apply_page_title_style()
        toolbar.addWidget(self._page_title)
        self._combo_link = QComboBox()
        self._combo_link.setObjectName("captureLink")
        self._combo_link.setView(QListView(self._combo_link))
        self._combo_link.addItem(t["link_wireless"], "wireless")
        self._combo_link.addItem(t["link_wired"], "wired")
        self._combo_link.setCurrentIndex(self._combo_link.findData("wireless" if self._bind_mac else "wired"))
        self._combo_link.setFixedWidth(116)
        self._combo_link.setFixedHeight(30)
        self._combo_link.setToolTip(t["link_tooltip"])
        self._combo_link.setEnabled(not self._capture_link_locked)
        self._combo_link.currentIndexChanged.connect(self._on_capture_link_changed)
        toolbar.addWidget(self._combo_link)
        self._combo_port = SerialPortComboBox()
        self._combo_port.setFixedWidth(96)
        self._combo_port.setFixedHeight(30)
        toolbar.addWidget(self._combo_port)

        def button(text, secondary=False):
            btn = QPushButton(text)
            btn.setProperty("secondary", secondary)
            btn.setFixedHeight(30)
            btn.setCursor(Qt.PointingHandCursor)
            toolbar.addWidget(btn)
            return btn

        self._btn_connect = button(t["connect"])
        self._btn_disconnect = button(t["disconnect"], True)
        self._btn_disconnect.setEnabled(False)
        self._btn_refresh = button(t["refresh"], True)
        self._btn_refresh.clicked.connect(self.refresh_ports)
        add_divider()
        self._btn_recording_info = button(t["recording_info"], True)
        self._btn_recording_info.clicked.connect(self._open_recording_info)
        self._btn_toggle_sidebar = button("收起登记", True)
        self._btn_toggle_sidebar.clicked.connect(self._toggle_sport_hr_sidebar)
        self._btn_toggle_sidebar.hide()
        self._btn_save_path = button(t["select_save_path"], True)
        self._btn_save_path.setToolTip(str(self._save_dir))
        self._btn_save_path.clicked.connect(self._browse_save_dir)
        self._btn_clear = button(t["clear"], True)
        self._btn_clear.clicked.connect(self._clear_active_panel)
        self._btn_marker = button(t["marker"], True)
        self._btn_marker.setObjectName("btn_marker")
        self._btn_marker.clicked.connect(self._add_marker_active)
        self._btn_record = button(t["record"])
        self._btn_record.setObjectName("btn_record")
        self._btn_record.clicked.connect(self._toggle_record_active)
        add_divider()
        self._status_dot = StatusDot()
        toolbar.addWidget(self._status_dot)
        self._conn_label = QLabel(t["disconnected"])
        self._conn_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        toolbar.addWidget(self._conn_label, 1)
        self._btn_lang = button(t["lang"], True)
        self._btn_lang.clicked.connect(self._toggle_language)
        return frame

    def _update_record_button(self):
        recording = self._raw_panel.is_recording
        self._btn_record.setText(TRANSLATIONS[self._lang]["stop" if recording else "record"])
        self._btn_record.setProperty("recording", recording)
        self._btn_record.style().unpolish(self._btn_record)
        self._btn_record.style().polish(self._btn_record)

    def _browse_save_dir(self):
        """浏览选择保存目录"""
        t = TRANSLATIONS[self._lang]
        path = QFileDialog.getExistingDirectory(
            self, t["select_save_path"], str(self._save_dir)
        )
        if path:
            self._save_dir = Path(path)
            if self._raw_recording_metadata is not None:
                updated = replace(self._raw_recording_metadata, save_root=self._save_dir)
                self._raw_recording_metadata = replace(
                    updated, trial=suggest_next_trial(updated)
                )
            self._sport_hr_sidebar.set_save_root(self._save_dir)
            self._update_save_dir_button()

    def _update_save_dir_button(self):
        self._btn_save_path.setText(TRANSLATIONS[self._lang]["select_save_path"])
        self._btn_save_path.setToolTip(str(self._save_dir))

    def _open_recording_info(self):
        dialog = RecordingInfoDialog(
            self._save_dir,
            self._raw_recording_metadata,
            self._lang,
            self,
            polar_sync=self._raw_panel.polar_sync_enabled,
            theme_name=self._theme.name,
        )
        if dialog.exec_() != QDialog.Accepted or dialog.recording_metadata is None:
            return
        self._raw_recording_metadata = dialog.recording_metadata
        self._save_dir = self._raw_recording_metadata.save_root
        self._update_save_dir_button()
        paths = build_recording_paths(self._raw_recording_metadata)
        self._status_label.setText(str(paths.raw_path))

    # ── 公共接口 ─────────────────────────────────────────

    def _on_capture_link_changed(self):
        self._bind_mac = self._combo_link.currentData() == "wireless"

    def refresh_ports(self):
        """刷新串口列表"""
        if not self._connected:
            self._combo_port.refresh_ports(self._lang)

    def set_connected(self, connected: bool):
        """更新连接状态 UI"""
        t = TRANSLATIONS[self._lang]
        self._connected = connected
        if self._status_label.text() in (t["disconnected"], t["connected"], t["simulated"]):
            self._status_label.setText(t["connected"] if connected else t["disconnected"])
        if not connected:
            self.health.stop()
        else:
            self.health.refresh()
        self._status_dot.set_connected(connected)
        self._btn_connect.setEnabled(not connected)
        self._btn_disconnect.setEnabled(connected)
        self._combo_port.setEnabled(not connected)
        self._combo_link.setEnabled(not connected and not self._capture_link_locked)
        if connected:
            self._conn_label.setText(t["mac_configuring"] if self._bind_mac else t["connected"])
            self._conn_style_state = "warn"
        else:
            self._conn_label.setText(t["disconnected"])
            self._conn_style_state = "dim"
        self._apply_conn_label_style()

    def show_error(self, msg: str):
        self._conn_label.setText(msg)
        self._conn_label.setToolTip(msg)
        self._conn_style_state = "err"
        self._apply_conn_label_style()

    def on_mac_configured(self, mac: str, success: bool):
        """HJ-380 MAC 绑定配置结果回调"""
        self.health.model.binding = success
        self.health.refresh()
        t = TRANSLATIONS[self._lang]
        if success:
            self._conn_label.setText(t["mac_configured"] + mac.upper())
            self._conn_style_state = "ok_bold"
        else:
            self._conn_label.setText(t["mac_config_failed"])
            self._conn_style_state = "err_bold"
        self._apply_conn_label_style()
        self._conn_label.setToolTip(self._conn_label.text())

    def update_status(self, text: str):
        self._status_label.setText(text)

    # ── 委托操作 ─────────────────────────────────────────

    def _clear_active_panel(self):
        was_recording = self._raw_panel.is_recording
        self._raw_panel._clear_screen()
        if was_recording and self._sport_hr_mode:
            self._sport_hr_sidebar.on_recording_stopped()
        self._update_record_button()
        self._update_marker_button()
        t = TRANSLATIONS[self._lang]
        self._status_label.setText(t["clear_confirm"])

    def _notify_polar_not_ready(self) -> None:
        t = TRANSLATIONS[self._lang]
        self.show_error(t["polar_not_ready_msg"])
        self._status_label.setText(t["polar_not_ready_msg"])
        if self.isVisible():
            QMessageBox.warning(self, t["polar_not_ready_title"], t["polar_not_ready_msg"])

    def _confirm_poor_polar_contact(self) -> bool:
        t = TRANSLATIONS[self._lang]
        self._status_label.setText(t["polar_contact_poor"])
        if not self.isVisible():
            return True
        reply = QMessageBox.warning(
            self,
            t["polar_contact_warn_title"],
            t["polar_contact_warn_msg"],
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.Yes,
        )
        return reply == QMessageBox.Yes

    def _toggle_record_active(self):
        if self._raw_panel.is_recording:
            if self._sport_hr_mode:
                self._raw_panel.update_sport_hr_processing_meta(
                    self._sport_hr_sidebar.build_processing_metadata()
                )
            self._raw_panel._stop_recording()
            if self._sport_hr_mode:
                self._sport_hr_sidebar.on_recording_stopped()
        else:
            if self._sport_hr_mode:
                metadata = self._sport_hr_sidebar.current_metadata()
                if metadata is None:
                    if not self._sidebar_expanded:
                        self._toggle_sport_hr_sidebar()
                    self.show_error("请先在左侧完成受试者登记")
                    return
                extra_meta = self._sport_hr_sidebar.build_processing_metadata()
            else:
                metadata = self._raw_recording_metadata
                if metadata is None:
                    self.show_error(TRANSLATIONS[self._lang]["recording_info_required"])
                    return
                extra_meta = None

            polar_recorder: Optional[PolarSyncRecorder] = None
            try:
                paths = build_recording_paths(metadata)
                ensure_recording_available(paths)
                if not self.health.confirm_recording():
                    return
                diagnostics = None
                if self.health.log:
                    diagnostics = {
                        "session": self.health.log.csv.name,
                        "uid": self.health.model.info.uid if self.health.model.info else None,
                        "preflight": {k: v.label for k, v in self.health.checks().items()},
                    }
                if self._raw_panel.polar_sync_enabled:
                    if not self._polar_manager.is_ready:
                        self._notify_polar_not_ready()
                        return
                    last_hr = self._polar_manager.last_hr
                    if (
                        last_hr is not None
                        and last_hr.contact_supported
                        and last_hr.contact_detected is False
                        and not self._confirm_poor_polar_contact()
                    ):
                        return
                    dev = self._polar_manager.active_device
                    polar_recorder = PolarSyncRecorder(
                        paths.polar_hr_path,
                        paths.polar_ecg_path,
                        record_start_mono=time.monotonic(),
                        device_name=dev.name if dev else "",
                        device_address=dev.address if dev else "",
                        battery_percent=self._polar_manager.battery_percent,
                        simulated=self._polar_manager.is_simulated,
                    )
                self._raw_panel._toggle_record(
                    raw_path=paths.raw_path,
                    polar_recorder=polar_recorder,
                    extra_processing_meta=extra_meta,
                    diagnostics=diagnostics,
                )
            except (OSError, ValueError, FileExistsError) as exc:
                if polar_recorder is not None:
                    polar_recorder.close()
                self.show_error(str(exc))
                return
            if self._sport_hr_mode:
                self._sport_hr_sidebar.on_recording_started()
            suffix = " (+ Polar HR/ECG)" if polar_recorder is not None else ""
            self._status_label.setText(
                f"{TRANSLATIONS[self._lang]['recording_to']} {paths.raw_path}{suffix}"
            )
        self.health.refresh("录制开始" if self._raw_panel.is_recording else "录制结束")
        self._update_record_button()
        self._update_marker_button()

    def _add_marker_active(self):
        if self._sport_hr_mode and self._raw_panel.is_recording:
            note = self._sport_hr_sidebar.consume_next_marker_note()
            self._raw_panel.add_marker(note=note)
        else:
            self._raw_panel.add_marker()
        self._update_marker_button()

    def _update_marker_button(self):
        t = TRANSLATIONS[self._lang]
        recording = self._raw_panel.is_recording
        self._btn_marker.setEnabled(recording)
        self._btn_marker.setProperty("recording", recording)
        self._btn_marker.style().unpolish(self._btn_marker)
        self._btn_marker.style().polish(self._btn_marker)
        cnt = self._raw_panel.marker_count
        if cnt > 0:
            self._btn_marker.setText(f"{t['marker']} ({cnt})")
        else:
            self._btn_marker.setText(t["marker"])
        if self._sport_hr_mode and recording:
            self._btn_marker.setToolTip(
                f"下一标准打标：{self._sport_hr_sidebar.peek_next_marker_note()}"
            )
        else:
            self._btn_marker.setToolTip("")

    def _toggle_language(self):
        self._lang = "en" if self._lang == "zh" else "zh"
        self._apply_language()

    def _apply_language(self):
        t = TRANSLATIONS[self._lang]
        self.setWindowTitle(t["window_title"])
        self._btn_connect.setText(t["connect"])
        self._btn_disconnect.setText(t["disconnect"])
        self._btn_refresh.setText(t["refresh"])
        self._btn_clear.setText(t["clear"])
        self._btn_recording_info.setText(t["recording_info"])
        self._btn_lang.setText(t["lang"])
        self._page_title.setText(
            ("运动心率专项" if self._lang == "zh" else "Sport-HR")
            if self._sport_hr_mode
            else t["panel_raw"]
        )
        self._update_sidebar_toggle_button()
        self._combo_link.setItemText(self._combo_link.findData("wireless"), t["link_wireless"])
        self._combo_link.setItemText(self._combo_link.findData("wired"), t["link_wired"])
        self._combo_link.setToolTip(t["link_tooltip"])
        self._btn_save_path.setText(t["select_save_path"])
        self._update_record_button()
        self._update_marker_button()
        self._raw_panel._apply_language(self._lang)
        state = "simulated" if self._simulating else "connected" if self._connected else "disconnected"
        self._conn_label.setText(t[state])
        self._status_label.setText(t[state])
        self._combo_port.set_language(self._lang)
        self._toolbar.layout().activate()
        self.setMinimumWidth(max(1000, self._toolbar.minimumSizeHint().width() + 16))

    # ── 模拟模式 ─────────────────────────────────────────

    def start_raw_simulation(self):
        self._simulating = True
        self._raw_panel.start_simulation()
        if self._raw_panel.polar_sync_enabled and not self._polar_manager.is_connected:
            self._polar_manager.start_simulation()
        self.set_connected(True)
        self._conn_label.setText(TRANSLATIONS[self._lang]["simulated"])
        self._status_label.setText(self._conn_label.text())

    def stop_simulations(self):
        self._simulating = False
        self._raw_panel.stop_simulation()
        if self._polar_manager.is_simulated:
            self._polar_manager.stop_simulation()

    def closeEvent(self, event):
        self.stop_simulations()
        if self._raw_panel.is_recording and self._sport_hr_mode:
            self._raw_panel.update_sport_hr_processing_meta(
                self._sport_hr_sidebar.build_processing_metadata()
            )
        self._raw_panel._stop_recording()
        self.health.stop()
        self._polar_manager.cleanup()
        super().closeEvent(event)


# ── 在线心率面板 ──────────────────────────────────────────

class HRPanel(QWidget):
    """在线心率展示面板"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._lang = "zh"

        # 数据存储
        self._trend_bpm = deque(maxlen=TREND_SECONDS)
        self._trend_time = deque(maxlen=TREND_SECONDS)
        self._start_time = time.time()
        self._pkt_count = 0

        # 数据记录缓冲区
        self._recorded_data: list[dict] = []
        self._recording_start: Optional[float] = None
        self._last_device_ts: int = -1

        # 录制状态
        self._is_recording = False
        self._record_file_path: Optional[str] = None
        self._marker_count = 0

        self._init_ui()
        self._init_plot()
        self._sim_step = 0

    @property
    def is_recording(self) -> bool:
        return self._is_recording

    @property
    def marker_count(self) -> int:
        return self._marker_count

    def add_marker(self, note: str = ""):
        """录制时记录一个 marker 标记点"""
        if not self._is_recording:
            return
        self._marker_count += 1
        elapsed = time.time() - (self._recording_start or time.time())
        self._recorded_data.append({
            "type": "marker",
            "elapsed": elapsed,
            "note": note,
        })

    # ── UI 构建 ──────────────────────────────────────────

    def _init_ui(self):
        layout = QVBoxLayout(self)
        layout.setSpacing(8)
        layout.setContentsMargins(0, 0, 0, 0)

        top_row = QHBoxLayout()
        top_row.setSpacing(12)
        top_row.addWidget(self._build_hr_card(), 2)
        top_row.addWidget(self._build_paths_card(), 3)
        layout.addLayout(top_row, 3)

        layout.addWidget(self._build_trend_card(), 4)

    def _build_hr_card(self) -> QFrame:
        card = QFrame()
        card.setObjectName("card")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(20, 16, 20, 16)
        layout.setAlignment(Qt.AlignCenter)

        self._lbl_bpm = QLabel("--.-")
        self._lbl_bpm.setAlignment(Qt.AlignCenter)
        font = QFont("Segoe UI", 72, QFont.Bold)
        self._lbl_bpm.setFont(font)
        self._lbl_bpm.setStyleSheet(f"color: {COLOR_TEXT_DIM};")
        layout.addWidget(self._lbl_bpm)

        lbl_unit = QLabel("BPM")
        lbl_unit.setAlignment(Qt.AlignCenter)
        lbl_unit.setStyleSheet(f"color: {COLOR_TEXT_DIM}; font-size: 16px; font-weight: bold;")
        layout.addWidget(lbl_unit)

        self._lbl_motion = QLabel("REST")
        self._lbl_motion.setAlignment(Qt.AlignCenter)
        self._lbl_motion.setStyleSheet(
            f"color: {COLOR_GREEN}; font-size: 18px; font-weight: bold; "
            f"background-color: #0D2818; border-radius: 8px; padding: 4px 24px;"
        )
        layout.addWidget(self._lbl_motion)

        return card

    def _build_paths_card(self) -> QFrame:
        card = QFrame()
        card.setObjectName("card")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(10, 6, 10, 6)

        t = TRANSLATIONS[self._lang]
        self._paths_card_title = QLabel(t["algorithm_paths"])
        self._paths_card_title.setStyleSheet(
            f"color: {COLOR_TEXT_DIM}; font-size: 13px; font-weight: bold;"
        )
        layout.addWidget(self._paths_card_title)

        self._path_bars = {}
        paths = [
            ("LMS-HF", COLOR_PRIMARY),
            ("LMS-ACC", "#8B5CF6"),
            ("FFT", COLOR_ORANGE),
        ]
        for name, color in paths:
            row = QHBoxLayout()
            lbl_name = QLabel(f"{name}:")
            lbl_name.setFixedWidth(70)
            lbl_name.setStyleSheet(f"color: {COLOR_TEXT_DIM}; font-size: 13px;")
            row.addWidget(lbl_name)

            bar = QProgressBar()
            bar.setRange(0, 2000)
            bar.setValue(0)
            bar.setFormat("--.- BPM")
            bar.setStyleSheet(f"""
                QProgressBar::chunk {{
                    background-color: {color}; border-radius: 4px;
                }}
            """)
            row.addWidget(bar)
            self._path_bars[name] = bar
            layout.addLayout(row)

        layout.addSpacing(12)

        info_grid = QGridLayout()
        info_grid.setSpacing(6)

        info_items = [
            (t["ppg_signal"], "_lbl_ppg", "--"),
            (t["calibration"], "_lbl_calib", "-- / 8"),
            (t["window"], "_lbl_window", "--"),
            (t["sampling_rate"], "_lbl_sample_rate", "-- Hz"),
            ("HF1 AC:", "_lbl_hf1_ac", "--"),
            ("HF1 corr:", "_lbl_hf1_corr", "--"),
            ("ACC corr:", "_lbl_acc_corr", "--"),
            ("HF2 AC:", "_lbl_hf2_ac", "--"),
            ("HF2 corr:", "_lbl_hf2_corr", "--"),
        ]
        self._info_name_labels = []
        for row_idx, (label_text, attr_name, default) in enumerate(info_items):
            lbl = QLabel(label_text)
            lbl.setStyleSheet(f"color: {COLOR_TEXT_DIM}; font-size: 12px;")
            info_grid.addWidget(lbl, row_idx, 0)
            self._info_name_labels.append(lbl)
            val = QLabel(default)
            val.setStyleSheet(f"color: {COLOR_TEXT}; font-size: 12px; font-weight: bold;")
            info_grid.addWidget(val, row_idx, 1)
            setattr(self, attr_name, val)

        layout.addLayout(info_grid)
        layout.addStretch()
        return card

    def _build_trend_card(self) -> QFrame:
        card = QFrame()
        card.setObjectName("card")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(8, 8, 8, 8)

        pg.setConfigOptions(
            antialias=True,
            background=COLOR_CARD,
            foreground=COLOR_TEXT_DIM,
        )
        self._plot_widget = pg.PlotWidget()
        self._plot_widget.setLabel("left", "Heart Rate", units="BPM")
        self._plot_widget.setLabel("bottom", "Time", units="s")
        self._plot_widget.setYRange(40, 160)
        self._plot_widget.showGrid(x=True, y=True, alpha=0.15)
        self._plot_widget.getAxis("left").setPen(pg.mkPen(COLOR_TEXT_DIM))
        self._plot_widget.getAxis("bottom").setPen(pg.mkPen(COLOR_TEXT_DIM))
        self._plot_widget.setBackground(COLOR_CARD)

        self._curve = self._plot_widget.plot(
            pen=pg.mkPen(COLOR_PRIMARY, width=2.5),
            symbol=None,
        )

        normal_region = pg.LinearRegionItem(
            values=[60, 100], movable=False,
            brush=pg.mkBrush(34, 197, 94, 25),
        )
        normal_region.lines[0].setPen(pg.mkPen(COLOR_GREEN, style=Qt.DashLine, width=1))
        normal_region.lines[1].setPen(pg.mkPen(COLOR_GREEN, style=Qt.DashLine, width=1))
        self._plot_widget.addItem(normal_region)

        layout.addWidget(self._plot_widget)
        return card

    def _init_plot(self):
        pass

    # ── 数据更新 ─────────────────────────────────────────

    def update_data(self, pkt: HRPacket):
        """接收并展示一个心率数据包"""
        t = TRANSLATIONS[self._lang]

        if pkt.timestamp == self._last_device_ts:
            return
        self._last_device_ts = pkt.timestamp

        self._pkt_count += 1
        elapsed = time.time() - self._start_time

        if self._is_recording:
            if self._recording_start is None:
                self._recording_start = elapsed
            self._recorded_data.append({
                "time": round(elapsed - self._recording_start, 3),
                "fused_bpm": pkt.fused_bpm,
                "is_motion": int(pkt.is_motion),
                "win_filled": int(pkt.win_filled),
                "hr_lms_hf": pkt.hr_lms_hf, "hr_lms_acc": pkt.hr_lms_acc,
                "hr_fft": pkt.hr_fft, "ppg_mean": pkt.ppg_mean,
                "motion_calibrated": int(pkt.motion_calibrated),
                "timestamp": pkt.timestamp, "calib_progress": pkt.calib_progress,
                "sampling_rate": pkt.sampling_rate, "hf1_ac_mv": pkt.hf1_ac_mv,
                "hf1_ppg_corr": pkt.hf1_ppg_corr, "acc_ppg_corr": pkt.acc_ppg_corr,
                "hf2_ac_mv": pkt.hf2_ac_mv, "hf2_ppg_corr": pkt.hf2_ppg_corr,
            })

        bpm = pkt.fused_bpm
        self._lbl_bpm.setText(f"{bpm:.1f}")
        self._lbl_bpm.setStyleSheet(f"color: {hr_color(bpm)};")

        if pkt.is_motion:
            self._lbl_motion.setText(t["motion"])
            self._lbl_motion.setStyleSheet(
                f"color: {COLOR_ORANGE}; font-size: 18px; font-weight: bold; "
                f"background-color: #2D1B0E; border-radius: 8px; padding: 4px 24px;"
            )
        else:
            self._lbl_motion.setText(t["rest"])
            self._lbl_motion.setStyleSheet(
                f"color: {COLOR_GREEN}; font-size: 18px; font-weight: bold; "
                f"background-color: #0D2818; border-radius: 8px; padding: 4px 24px;"
            )

        for name, val in [("LMS-HF", pkt.hr_lms_hf), ("LMS-ACC", pkt.hr_lms_acc), ("FFT", pkt.hr_fft)]:
            bar = self._path_bars[name]
            bar.setValue(int(val * 10))
            bar.setFormat(f"{val:.1f} BPM")

        self._lbl_ppg.setText(str(pkt.ppg_mean))
        self._lbl_calib.setText(
            f"{pkt.calib_progress} / 8  ({t['calibrated'] if pkt.motion_calibrated else t['pending']})"
        )
        self._lbl_window.setText(t["ready"] if pkt.win_filled else t["filling"])
        self._lbl_sample_rate.setText(f"{pkt.sampling_rate} Hz")
        self._lbl_hf1_ac.setText(f"{pkt.hf1_ac_mv:.2f} mV")
        self._lbl_hf1_corr.setText(f"{pkt.hf1_ppg_corr:.3f}")
        self._lbl_acc_corr.setText(f"{pkt.acc_ppg_corr:.3f}")
        self._lbl_hf2_ac.setText(f"{pkt.hf2_ac_mv:.2f} mV")
        self._lbl_hf2_corr.setText(f"{pkt.hf2_ppg_corr:.3f}")

        self._trend_bpm.append(bpm)
        self._trend_time.append(elapsed)
        self._curve.setData(list(self._trend_time), list(self._trend_bpm))
        if self._trend_time:
            t_max = self._trend_time[-1]
            t_min = max(0, t_max - TREND_SECONDS)
            self._plot_widget.setXRange(t_min, max(t_max, t_min + 10))
            bpm_list = list(self._trend_bpm)
            if bpm_list:
                y_min = min(max(0, min(bpm_list) - 10), 40)
                y_max = max(min(250, max(bpm_list) + 10), 160)
                self._plot_widget.setYRange(y_min, y_max)

    # ── 清屏 ─────────────────────────────────────────────

    def _clear_screen(self):
        self._trend_bpm.clear()
        self._trend_time.clear()
        self._pkt_count = 0
        self._start_time = time.time()
        self._recorded_data.clear()
        self._recording_start = None
        self._is_recording = False
        self._record_file_path = None
        self._last_device_ts = -1
        self._marker_count = 0

        self._curve.setData([], [])
        self._lbl_bpm.setText("--.-")
        self._lbl_bpm.setStyleSheet(f"color: {COLOR_TEXT_DIM};")

        t = TRANSLATIONS[self._lang]
        self._lbl_motion.setText(t["rest"])
        self._lbl_motion.setStyleSheet(
            f"color: {COLOR_GREEN}; font-size: 18px; font-weight: bold; "
            f"background-color: #0D2818; border-radius: 8px; padding: 4px 24px;"
        )

        for name in ("LMS-HF", "LMS-ACC", "FFT"):
            bar = self._path_bars[name]
            bar.setValue(0)
            bar.setFormat("--.- BPM")

        self._lbl_ppg.setText("--")
        self._lbl_calib.setText("-- / 8")
        self._lbl_window.setText("--")
        self._lbl_sample_rate.setText("-- Hz")
        self._lbl_hf1_ac.setText("--")
        self._lbl_hf1_corr.setText("--")
        self._lbl_acc_corr.setText("--")
        self._lbl_hf2_ac.setText("--")
        self._lbl_hf2_corr.setText("--")

        self._plot_widget.setXRange(0, 10)
        self._plot_widget.setYRange(40, 160)

    # ── 录制 ─────────────────────────────────────────────

    def _toggle_record(self, save_dir: Path = None):
        t = TRANSLATIONS[self._lang]
        if not self._is_recording:
            if save_dir is None:
                save_dir = Path.home() / "Desktop"
            save_dir.mkdir(parents=True, exist_ok=True)
            self._record_file_path = str(
                save_dir / f"hr_data_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            )
            self._recorded_data.clear()
            self._recording_start = None
            self._is_recording = True
            self._marker_count = 0
        else:
            self._is_recording = False
            if self._recorded_data and self._record_file_path:
                try:
                    self._write_csv(self._record_file_path)
                except Exception:
                    pass
            self._record_file_path = None

    def _write_csv(self, path: str):
        fieldnames = [
            "time", "fused_bpm", "is_motion", "win_filled",
            "hr_lms_hf", "hr_lms_acc", "hr_fft",
            "ppg_mean", "motion_calibrated", "timestamp", "calib_progress",
            "sampling_rate", "hf1_ac_mv", "hf1_ppg_corr", "acc_ppg_corr",
            "hf2_ac_mv", "hf2_ppg_corr",
        ]
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(self._recorded_data)

    # ── 语言切换 ─────────────────────────────────────────

    def _apply_language(self, lang: str):
        self._lang = lang
        t = TRANSLATIONS[lang]
        self._paths_card_title.setText(t["algorithm_paths"])
        info_keys = ["ppg_signal", "calibration", "window", "sampling_rate"]
        for lbl, key in zip(self._info_name_labels, info_keys):
            lbl.setText(t[key])

    # ── 模拟模式 ─────────────────────────────────────────

    def _sim_tick(self):
        """生成一个模拟心率包"""
        self._sim_step += 1
        t = self._sim_step

        import math
        base = 72 + 8 * math.sin(t * 0.05)
        noise = (hash(t * 7) % 20 - 10) / 10.0
        bpm = base + noise
        is_motion = 30 < (t % 60) < 45

        pkt = HRPacket(
            fused_bpm=round(bpm, 1), is_motion=is_motion,
            win_filled=t >= 8, hr_lms_hf=round(bpm + 1.2, 1),
            hr_lms_acc=round(bpm - 0.8, 1), hr_fft=round(bpm + 0.3, 1),
            ppg_mean=85000 + (hash(t) % 5000), motion_calibrated=t >= 8,
            timestamp=t, calib_progress=min(t, 8), sampling_rate=100,
            hf1_ac_mv=round(0.5 + (hash(t * 7) % 100) / 100.0, 2),
            hf1_ppg_corr=round(0.3 + (hash(t * 13) % 50) / 100.0, 3),
            acc_ppg_corr=round(0.2 + (hash(t * 17) % 40) / 100.0, 3),
            hf2_ac_mv=round(0.4 + (hash(t * 11) % 80) / 100.0, 2),
            hf2_ppg_corr=round(0.25 + (hash(t * 19) % 45) / 100.0, 3),
        )
        self.update_data(pkt)
