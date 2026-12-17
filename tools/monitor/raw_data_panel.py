"""
PPG Monitor - 原始传感器数据可视化面板

暗色主题实时波形面板, 接收 35 字节多光谱原始传感器数据包 (100Hz),
展示 PPG 三通道波形 (Green/Red/IR) / 热膜桥压 / 三轴加速度 / 陀螺仪角速度.
"""
from __future__ import annotations

import csv
import json
import math
import time
from collections import deque
from pathlib import Path
from typing import Optional

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QFrame, QSizePolicy,
    QCheckBox, QComboBox, QPushButton, QListView,
)
import pyqtgraph as pg

from protocol import RawDataPacket, StatusPacket
from rf_events import RF_CSV_HEADER, event_row
from raw_quality import DiagnosticSnapshot, RawQualityStats
from realtime_hr import timed_estimate_green_fft_hr
from polar_h10 import (
    PolarDeviceInfo, PolarECGFrame, PolarHRPacket, PolarSyncRecorder,
)

# 复用 dashboard 的配色常量
from dashboard import (
    COLOR_BG, COLOR_CARD, COLOR_CARD_BORDER, COLOR_PLOT_BG,
    COLOR_PRIMARY, COLOR_TEXT, COLOR_TEXT_DIM,
    COLOR_GREEN, COLOR_ORANGE, COLOR_RED, COLOR_POLAR,
    COMBO_POPUP_QSS, TRANSLATIONS, ui_font,
)
from theme import ThemePalette, combo_popup_qss, get_theme

# 数据缓冲区大小 (存储量, 大于可见窗口以平滑过渡)
PLOT_BUFFER = 2000
# 可见窗口大小 (实际绘制点数)
VISIBLE_POINTS = 800
RAW_RECORD_SAMPLE_RATE_HZ = 100.0

# MAX30101 ADU → nA 转换系数
# 18-bit/16384nA: 16384/262143 ≈ 0.0625 nA/ADU
# 17-bit/8192nA:   8192/131071 ≈ 0.0625 nA/ADU
PPG_ADU_TO_NA = 1.0 / 16.0


def compute_ctd_temp_ratio(ut_mv: float, uc_mv: float, *, eps: float = 1e-6) -> float:
    """Compute CTD circuit temperature-reference output ratio Ut / (Ut - Uc)."""
    denom = ut_mv - uc_mv
    if not (math.isfinite(ut_mv) and math.isfinite(uc_mv)) or abs(denom) < eps:
        return math.nan
    return ut_mv / denom
TIMELINE_CSV_HEADER = [
    "Time(s)", "SampleIndex", "Seq", "ValidFlag", "InterpFlag", "GapLen", "MissingBefore",
    "Uc1(mV)", "Uc2(mV)", "Ut1(mV)", "Ut2(mV)",
    "AccX(g)", "AccY(g)", "AccZ(g)",
    "GyroX(dps)", "GyroY(dps)", "GyroZ(dps)",
    "PPG_Green", "PPG_Red", "PPG_IR",
]
HF_NAMES = ("Uc1", "Uc2", "Ut1", "Ut2")
RAW_CSV_HEADER = TIMELINE_CSV_HEADER.copy()
QUALITY_EVENTS_CSV_HEADER = [
    "EventTime(s)", "EventType", "GapStartSampleIndex", "GapLen", "NextSeq", "PcMissingRaw",
]
STATUS_CSV_HEADER = [
    "RxTime(s)", "McuTime(ms)", "SampleCounter", "FrameCounter",
    "TxStartCounter", "TxDoneCounter", "TxBusyCounter", "TxErrorCounter",
    "AdcDrdyCounter", "AdcErrorCounter", "ImuErrorCounter",
    "PpgFifoEmptyCounter", "PpgFifoOverflowCounter",
    "PpgFifoSampleTotalCounter", "PpgFifoNonemptyCounter",
    "PpgFifoSingleSampleCounter", "PpgFifoMultiSampleCounter",
    "PcReceivedRaw", "PcExpectedRaw", "PcMissingRaw",
    "PcMissingAfterTxDone", "TxInflight",
    "PcRawTotalCandidates", "PcRawInvalidCandidates", "PcRawInvalidDelta",
    "MimuState",
    "AdcErrorDelta",
]


def sample_index_to_elapsed_seconds(
    sample_index: int,
    sample_rate_hz: float = RAW_RECORD_SAMPLE_RATE_HZ,
) -> float:
    """Return deterministic sample time for fixed-rate raw recording."""
    return round(sample_index / sample_rate_hz, 3)


def recording_output_paths(raw_path: Path) -> tuple[Path, Path, Path]:
    return (
        raw_path,
        raw_path.with_name(f"{raw_path.stem}_status{raw_path.suffix}"),
        raw_path.with_name(f"{raw_path.stem}_markers{raw_path.suffix}"),
    )


def raw_packet_to_csv_row(pkt: RawDataPacket, elapsed: float, missing_before: int) -> list:
    return [
        elapsed,
        pkt.sequence,
        missing_before,
        round(pkt.Uc1, 5), round(pkt.Uc2, 5),
        round(pkt.Ut1, 5), round(pkt.Ut2, 5),
        round(pkt.acc_x, 5), round(pkt.acc_y, 5), round(pkt.acc_z, 5),
        round(pkt.gyro_x, 3), round(pkt.gyro_y, 3), round(pkt.gyro_z, 3),
        pkt.ppg_green, pkt.ppg_red, pkt.ppg_ir,
    ]


def _packet_values(pkt: RawDataPacket) -> list:
    return [
        round(pkt.Uc1, 5), round(pkt.Uc2, 5),
        round(pkt.Ut1, 5), round(pkt.Ut2, 5),
        round(pkt.acc_x, 5), round(pkt.acc_y, 5), round(pkt.acc_z, 5),
        round(pkt.gyro_x, 3), round(pkt.gyro_y, 3), round(pkt.gyro_z, 3),
        pkt.ppg_green, pkt.ppg_red, pkt.ppg_ir,
    ]


def timeline_packet_to_csv_rows(
    pkt: RawDataPacket,
    sample_index: int,
    missing_before: int,
) -> list[list]:
    rows: list[list] = []
    missing_start = sample_index - missing_before
    missing_seq_start = (pkt.sequence - missing_before) & 0xFFFF
    for offset in range(missing_before):
        idx = missing_start + offset
        seq = (missing_seq_start + offset) & 0xFFFF
        rows.append([
            sample_index_to_elapsed_seconds(idx),
            idx,
            seq,
            0,
            0,
            missing_before,
            "",
            *(["NaN"] * 13),
        ])

    rows.append([
        sample_index_to_elapsed_seconds(sample_index),
        sample_index,
        pkt.sequence,
        1,
        0,
        0,
        missing_before,
        *_packet_values(pkt),
    ])
    return rows


def quality_gap_event_to_csv_row(
    pkt: RawDataPacket,
    sample_index: int,
    missing_before: int,
    total_missing: int,
) -> list:
    gap_start = sample_index - missing_before
    return [
        sample_index_to_elapsed_seconds(gap_start),
        "seq_gap",
        gap_start,
        missing_before,
        pkt.sequence,
        total_missing,
    ]


def status_packet_to_summary(
    status: StatusPacket,
    snapshot: DiagnosticSnapshot,
    lang: str = "en",
) -> str:
    ppg_avg = (
        status.ppg_fifo_sample_total_counter / status.ppg_fifo_nonempty_counter
        if status.ppg_fifo_nonempty_counter > 0
        else 0.0
    )
    if lang == "zh":
        return (
            f"诊断: 发送忙 {status.tx_busy_counter} | "
            f"ADC降级/异常 新增{snapshot.adc_error_delta}/累计{status.adc_error_counter} | "
            f"发送错误 {status.tx_error_counter} | "
            f"发送后缺口 {snapshot.pc_missing_after_tx_done} | "
            f"FIFO空/溢出 {status.ppg_fifo_empty_counter}/{status.ppg_fifo_overflow_counter} | "
            f"PPG均值 {ppg_avg:.2f}"
        )
    return (
        f"Diag: Busy {status.tx_busy_counter} | Err {status.tx_error_counter} | "
        f"ADC degraded/errors +{snapshot.adc_error_delta}/total {status.adc_error_counter} | "
        f"PCGap {snapshot.pc_missing_after_tx_done} | "
        f"FIFO {status.ppg_fifo_empty_counter}/{status.ppg_fifo_overflow_counter} | "
        f"PPGAvg {ppg_avg:.2f}"
    )


def status_packet_to_csv_row(
    status: StatusPacket,
    snapshot: DiagnosticSnapshot,
    rx_elapsed: float,
) -> list:
    return [
        round(rx_elapsed, 3),
        status.mcu_time_ms,
        status.sample_counter,
        status.frame_counter,
        status.tx_start_counter,
        status.tx_done_counter,
        status.tx_busy_counter,
        status.tx_error_counter,
        status.adc_drdy_counter,
        status.adc_error_counter,
        status.imu_error_counter,
        status.ppg_fifo_empty_counter,
        status.ppg_fifo_overflow_counter,
        status.ppg_fifo_sample_total_counter,
        status.ppg_fifo_nonempty_counter,
        status.ppg_fifo_single_sample_counter,
        status.ppg_fifo_multi_sample_counter,
        snapshot.pc_received_raw,
        snapshot.pc_expected_raw,
        snapshot.pc_missing_raw,
        snapshot.pc_missing_after_tx_done,
        snapshot.tx_inflight,
        snapshot.pc_raw_total_candidates,
        snapshot.pc_raw_invalid_candidates,
        snapshot.pc_raw_invalid_delta,
        status.mimu_state if status.mimu_state is not None else "",
        snapshot.adc_error_delta,
    ]


def mimu_status_text(status: StatusPacket, lang: str = "zh") -> str:
    if lang == "zh":
        states = {0: "初始化中", 1: "启动成功", 2: "仍在重试", 3: "后台恢复成功",
                  4: "未就绪（自动重试关闭）"}
        state = states.get(status.mimu_state, "未知状态")
        if status.mimu_state is None:
            return f"MIMU：旧固件未提供状态 · 错误计数 {status.imu_error_counter}"
        return f"MIMU：{state} · 初始化失败累计 {status.imu_error_counter} 次"
    states = {0: "Initializing", 1: "Ready at startup", 2: "Retrying",
              3: "Recovered in background", 4: "Offline (retry disabled)"}
    if status.mimu_state is None:
        return f"MIMU: State unavailable in legacy firmware · Errors {status.imu_error_counter}"
    return f"MIMU: {states.get(status.mimu_state, 'Unknown state')} · Init failures {status.imu_error_counter}"


class _ElidedInfoLabel(QLabel):
    """保持信息栏单行，完整诊断或设备消息可通过悬浮提示查看。"""

    def __init__(self, text: str):
        super().__init__()
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.setText(text)

    def setText(self, text: str):
        self._full_text = text
        self.setToolTip(text)
        self._update_display()

    def text(self) -> str:
        return self._full_text

    def _update_display(self):
        super().setText(self.fontMetrics().elidedText(self._full_text, Qt.ElideRight, self.width()))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._update_display()


class RawDataPanel(QWidget):
    """原始传感器数据可视化面板（含 Polar H10 真值卡片与同步录制）"""

    polar_scan_requested = pyqtSignal()
    polar_connect_requested = pyqtSignal(object)   # PolarDeviceInfo
    polar_disconnect_requested = pyqtSignal()
    polar_sync_toggled = pyqtSignal(bool)

    def __init__(self, parent=None, *, theme_name: str = "dark"):
        super().__init__(parent)
        self._lang = "zh"
        self._theme: ThemePalette = get_theme(theme_name)
        self._diag_warn = False
        self._calib_state = "green"
        self._hr_state = "dim"
        self.setFont(ui_font())

        # 数据缓冲区
        self._data_Uc1 = deque(maxlen=PLOT_BUFFER)
        self._data_Uc2 = deque(maxlen=PLOT_BUFFER)
        self._data_Ut1 = deque(maxlen=PLOT_BUFFER)
        self._data_Ut2 = deque(maxlen=PLOT_BUFFER)
        self._data_Accx = deque(maxlen=PLOT_BUFFER)
        self._data_Accy = deque(maxlen=PLOT_BUFFER)
        self._data_Accz = deque(maxlen=PLOT_BUFFER)
        self._data_Gyrox = deque(maxlen=PLOT_BUFFER)
        self._data_Gyroy = deque(maxlen=PLOT_BUFFER)
        self._data_Gyroz = deque(maxlen=PLOT_BUFFER)
        self._data_ppg_g = deque(maxlen=PLOT_BUFFER)
        self._data_ppg_r = deque(maxlen=PLOT_BUFFER)
        self._data_ppg_ir = deque(maxlen=PLOT_BUFFER)

        # 状态
        self._packet_count = 0
        self._sample_count = 0  # 每秒重置, 用于采样率计算
        self._start_time = time.monotonic()
        self._quality = RawQualityStats()
        self._last_missing_before = 0
        self._last_rx_hz = 0
        self._last_device_hz = 0
        self._last_expected_count = 0
        self._last_hr_calc_ms: Optional[float] = None
        self._last_status: Optional[StatusPacket] = None
        self._mimu_status_time: Optional[float] = None
        self._mimu_connected = False
        self._mimu_simulating = False

        # Polar H10 状态
        self._polar_state = "disconnected"
        self._polar_detail = ""
        self._polar_ready = False
        self._polar_scanning = False
        self._polar_alert = False
        self._polar_last_hr: Optional[PolarHRPacket] = None
        self._polar_battery: Optional[int] = None
        self._polar_devices: list[PolarDeviceInfo] = []

        # 信息条最新包缓存 (按帧率更新, 不逐包刷新)
        self._last_pkt: Optional[RawDataPacket] = None

        # 录制
        self._is_recording = False
        self._csv_file = None
        self._csv_writer = None
        self._status_csv_file = None
        self._status_csv_writer = None
        self._marker_path: Optional[Path] = None
        self._marker_csv_file = None
        self._marker_csv_writer = None
        self._marker_count = 0
        self._rf_csv_file = None
        self._rf_csv_writer = None
        self._rf_last = None
        self._rf_path = None
        self._recording_start_time: Optional[float] = None
        self._recorded_sample_count = 0
        self._flush_counter = 0
        self._polar_recorder: Optional[PolarSyncRecorder] = None
        self._processing_json_path: Optional[Path] = None
        self._processing_meta: Optional[dict] = None
        self._raw_first_packet_anchored = False
        self._display_mode = "standard"
        self._aux_expanded = True

        self._init_ui()

        # 波形刷新定时器 (33ms = 30FPS)
        self._plot_timer = QTimer(self)
        self._plot_timer.timeout.connect(self._update_plots)
        self._plot_timer.start(33)

        # 采样率计算定时器 (1s)
        self._rate_timer = QTimer(self)
        self._rate_timer.timeout.connect(self._update_sample_rate)
        self._rate_timer.start(1000)

        # 1Hz 轻量绿光 PPG FFT 估计。只读取现有显示缓冲区，
        # 不进入串口解析和 CSV 逐包写入路径。
        self._hr_timer = QTimer(self)
        self._hr_timer.timeout.connect(self._update_realtime_hr)
        self._hr_timer.start(1000)

        # 模拟定时器
        self._sim_timer = QTimer(self)
        self._sim_timer.timeout.connect(self._sim_tick)
        self._sim_step = 0

    # ── UI 构建 ──────────────────────────────────────────

    def _init_ui(self):
        layout = QVBoxLayout(self)
        layout.setSpacing(6)
        layout.setContentsMargins(0, 0, 0, 0)
        self._main_layout = layout

        # 顶部信息条
        layout.addWidget(self._build_info_bar())

        # PPG 三通道波形区: 左=Green, 右上=Red, 右下=IR
        ppg_widget = QWidget()
        ppg_layout = QHBoxLayout(ppg_widget)
        ppg_layout.setContentsMargins(0, 0, 0, 0)
        ppg_layout.setSpacing(6)
        self._ppg_widget = ppg_widget
        self._ppg_layout = ppg_layout

        # 左侧: 绿光
        self._plot_ppg_g, self._curve_ppg_g = self._make_plot(
            "PPG Green (nA)", COLOR_GREEN
        )
        self._plot_ppg_g._base_title = "PPG Green (nA)"
        ppg_layout.addWidget(self._plot_ppg_g, 1)

        # 右侧: 红光 + 红外 上下排列
        right = QWidget()
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(6)
        self._plot_ppg_r, self._curve_ppg_r = self._make_plot("PPG Red (nA)", COLOR_RED)
        self._plot_ppg_r._base_title = "PPG Red (nA)"
        self._plot_ppg_ir, self._curve_ppg_ir = self._make_plot("PPG IR (nA)", "#3B82F6")
        self._plot_ppg_ir._base_title = "PPG IR (nA)"
        right_layout.addWidget(self._plot_ppg_r)
        right_layout.addWidget(self._plot_ppg_ir)
        ppg_layout.addWidget(right, 1)

        layout.addWidget(ppg_widget, 3)

        # 桥顶电压 Ut1, Ut2
        ut_widget = QWidget()
        ut_layout = QHBoxLayout(ut_widget)
        ut_layout.setContentsMargins(0, 0, 0, 0)
        ut_layout.setSpacing(6)
        self._ut_widget = ut_widget
        self._ut_layout = ut_layout
        self._plot_Ut1, self._curve_Ut1 = self._make_plot("Ut1 (mV)", COLOR_ORANGE)
        self._plot_Ut1._base_title = "Ut1 (mV)"
        self._plot_Ut2, self._curve_Ut2 = self._make_plot("Ut2 (mV)", "#D946EF")
        self._plot_Ut2._base_title = "Ut2 (mV)"
        ut_layout.addWidget(self._plot_Ut1)
        ut_layout.addWidget(self._plot_Ut2)
        layout.addWidget(ut_widget, 3)  # Ut:Uc 高度保持 3:2

        # 桥中电压 Uc1, Uc2
        uc_widget = QWidget()
        uc_layout = QHBoxLayout(uc_widget)
        uc_layout.setContentsMargins(0, 0, 0, 0)
        uc_layout.setSpacing(6)
        self._uc_widget = uc_widget
        self._plot_Uc1, self._curve_Uc1 = self._make_plot("Uc1 (mV)", COLOR_RED)
        self._plot_Uc1._base_title = "Uc1 (mV)"
        self._plot_Uc2, self._curve_Uc2 = self._make_plot("Uc2 (mV)", "#3B82F6")
        self._plot_Uc2._base_title = "Uc2 (mV)"
        uc_layout.addWidget(self._plot_Uc1)
        uc_layout.addWidget(self._plot_Uc2)
        layout.addWidget(uc_widget, 2)

        # MIMU 区域: 左=ACC, 右=GYRO (水平布局)
        imu_widget = QWidget()
        imu_layout = QHBoxLayout(imu_widget)
        imu_layout.setContentsMargins(0, 0, 0, 0)
        imu_layout.setSpacing(6)
        self._imu_widget = imu_widget
        self._imu_layout = imu_layout

        # 三轴加速度
        self._plot_acc, self._curve_accx = self._make_plot("ACC (g)", COLOR_RED)
        self._curve_accy = self._plot_acc.plot(pen=pg.mkPen(COLOR_GREEN, width=1.5))
        self._curve_accz = self._plot_acc.plot(pen=pg.mkPen("#3B82F6", width=1.5))
        self._plot_acc._base_title = "ACC (g)"
        self._plot_acc.addLegend(offset=(60, 10))
        imu_layout.addWidget(self._plot_acc)

        # 三轴陀螺仪
        self._plot_gyro, self._curve_gyrox = self._make_plot("GYRO (dps)", COLOR_RED)
        self._curve_gyroy = self._plot_gyro.plot(pen=pg.mkPen(COLOR_GREEN, width=1.5))
        self._curve_gyroz = self._plot_gyro.plot(pen=pg.mkPen("#3B82F6", width=1.5))
        self._plot_gyro._base_title = "GYRO (dps)"
        self._plot_gyro.addLegend(offset=(60, 10))
        imu_layout.addWidget(self._plot_gyro)

        layout.addWidget(imu_widget, 2)

        # ── 运动心率专项布局容器（默认隐藏；与标准模式共用核心 PlotWidget） ──
        self._sport_hero_widget = QWidget()
        hero_layout = QHBoxLayout(self._sport_hero_widget)
        hero_layout.setContentsMargins(0, 0, 0, 0)
        hero_layout.setSpacing(8)
        self._sport_hero_left = QVBoxLayout()
        self._sport_hero_left.setContentsMargins(0, 0, 0, 0)
        self._sport_hero_left.setSpacing(0)
        self._sport_hero_right = QVBoxLayout()
        self._sport_hero_right.setContentsMargins(0, 0, 0, 0)
        self._sport_hero_right.setSpacing(6)
        hero_layout.addLayout(self._sport_hero_left, 1)
        hero_layout.addLayout(self._sport_hero_right, 1)
        self._sport_hero_widget.hide()
        layout.addWidget(self._sport_hero_widget, 0)

        self._sport_aux_header = QWidget()
        aux_hdr = QHBoxLayout(self._sport_aux_header)
        aux_hdr.setContentsMargins(2, 0, 2, 0)
        aux_hdr.setSpacing(6)
        self._btn_toggle_aux = QPushButton("▾ 辅助通道（CTD 温度比值 Ut/(Ut-Uc) · ACC · GYRO）")
        self._btn_toggle_aux.setObjectName("btnToggleAux")
        self._btn_toggle_aux.setFixedHeight(22)
        self._btn_toggle_aux.setCursor(Qt.PointingHandCursor)
        self._btn_toggle_aux.setStyleSheet(
            f"QPushButton#btnToggleAux {{ background: transparent; color: {COLOR_TEXT_DIM}; "
            f"border: none; padding: 0 4px; font-size: 8.5pt; font-weight: 500; text-align: left; }}"
            f"QPushButton#btnToggleAux:hover {{ color: #7DD3FC; }}"
        )
        self._btn_toggle_aux.clicked.connect(self._toggle_aux_row)
        aux_hdr.addWidget(self._btn_toggle_aux)
        aux_hdr.addStretch(1)
        self._sport_aux_header.hide()
        layout.addWidget(self._sport_aux_header, 0)

        self._sport_aux_widget = QWidget()
        self._sport_aux_layout = QHBoxLayout(self._sport_aux_widget)
        self._sport_aux_layout.setContentsMargins(0, 0, 0, 0)
        self._sport_aux_layout.setSpacing(6)
        self._sport_ctd_widget = QWidget()
        ctd_stack = QVBoxLayout(self._sport_ctd_widget)
        ctd_stack.setContentsMargins(0, 0, 0, 0)
        ctd_stack.setSpacing(4)
        self._plot_ctd_ref1, self._curve_ctd_ref1 = self._make_plot(
            "CTD1 Ut1/(Ut1-Uc1)", COLOR_RED
        )
        self._plot_ctd_ref1._base_title = "CTD1 Ut1/(Ut1-Uc1)"
        self._plot_ctd_ref2, self._curve_ctd_ref2 = self._make_plot(
            "CTD2 Ut2/(Ut2-Uc2)", "#3B82F6"
        )
        self._plot_ctd_ref2._base_title = "CTD2 Ut2/(Ut2-Uc2)"
        ctd_stack.addWidget(self._plot_ctd_ref1, 1)
        ctd_stack.addWidget(self._plot_ctd_ref2, 1)
        self._sport_aux_layout.addWidget(self._sport_ctd_widget, 1)
        self._sport_aux_widget.hide()
        layout.addWidget(self._sport_aux_widget, 0)
        self.set_theme(self._theme.name)

    def set_theme(self, theme_name: str) -> None:
        self._theme = get_theme(theme_name)
        th = self._theme

        # Telemetry card & labels
        self._sensor_card.setStyleSheet(f"""
            QFrame#telemetryCard {{
                background: {th.card};
                border: 1px solid {th.border};
                border-radius: 10px;
            }}
            QFrame#telemetryCard QLabel {{
                background: transparent;
                font-size: 10pt;
                font-weight: 400;
            }}
        """)
        self._lbl_mode.setStyleSheet(f"color: {th.primary}; font-size: 9pt; font-weight: 600; background: transparent;")
        self._lbl_rate.setStyleSheet(f"color: {th.text}; font-size: 9pt; background: transparent;")
        self._lbl_loss.setStyleSheet(f"color: {th.text}; font-size: 9pt; background: transparent;")
        self._lbl_count.setStyleSheet(f"color: {th.text_dim}; font-size: 9pt; background: transparent;")
        self._apply_realtime_hr_style()
        self._apply_diag_style()
        self._apply_calib_style()
        self._update_mimu_status()

        # Aux toggle button
        self._btn_toggle_aux.setStyleSheet(
            f"QPushButton#btnToggleAux {{ background: transparent; color: {th.text_dim}; "
            f"border: none; padding: 0 4px; font-size: 8.5pt; font-weight: 500; text-align: left; }}"
            f"QPushButton#btnToggleAux:hover {{ color: {th.accent_light}; }}"
        )

        # Polar card
        self._lbl_polar_tag.setStyleSheet(
            f"color: {th.text_dim}; font-size: 7.5pt; font-weight: 700; "
            f"letter-spacing: 0.8px; background: transparent;"
        )
        self._refresh_polar_visuals()

        # All PyQtGraph plots & curves
        self._apply_plots_theme()

    def _apply_realtime_hr_style(self) -> None:
        th = self._theme
        if self._hr_state == "green":
            self._lbl_realtime_hr.setStyleSheet(
                f"color: {th.green}; font-size: 10pt; font-weight: 600; background: transparent;"
            )
        elif self._hr_state == "orange":
            self._lbl_realtime_hr.setStyleSheet(
                f"color: {th.orange}; font-size: 10pt; font-weight: 500; background: transparent;"
            )
        else:
            self._lbl_realtime_hr.setStyleSheet(
                f"color: {th.text_dim}; font-size: 10pt; font-weight: 500; background: transparent;"
            )

    def _apply_diag_style(self) -> None:
        th = self._theme
        color = th.orange if self._diag_warn else th.text_dim
        self._lbl_diag.setStyleSheet(f"color: {color}; font-size: 10pt; background: transparent;")

    def _apply_calib_style(self) -> None:
        th = self._theme
        color = {"green": th.green, "red": th.red, "orange": th.orange}.get(self._calib_state, th.orange)
        self._lbl_calib.setStyleSheet(f"color: {color}; font-size: 12px; font-weight: bold; background: transparent;")

    def _apply_plots_theme(self) -> None:
        th = self._theme
        w = th.plot_pen_width
        all_plots = (
            self._plot_ppg_g, self._plot_ppg_r, self._plot_ppg_ir,
            self._plot_Ut1, self._plot_Ut2,
            self._plot_Uc1, self._plot_Uc2,
            self._plot_ctd_ref1, self._plot_ctd_ref2,
            self._plot_acc, self._plot_gyro,
        )
        for pw in all_plots:
            pw.setStyleSheet(
                f"background-color: {th.plot_bg}; "
                f"border: 1px solid {th.plot_border}; border-radius: 8px;"
            )
            pw.setBackground(th.plot_bg)
            pw.showGrid(x=True, y=True, alpha=th.plot_grid_alpha)
            for axis in ("left", "bottom"):
                ax = pw.getAxis(axis)
                ax.setPen(pg.mkPen(th.plot_axis))
                ax.setTextPen(pg.mkPen(th.plot_tick))
            legend = pw.getPlotItem().legend
            if legend is not None:
                legend.opts["labelTextColor"] = th.plot_tick
                for _sample, label in legend.items:
                    label.setText(label.text, color=th.plot_tick)

        curve_colors = (
            (self._curve_ppg_g, th.pen_ppg_green),
            (self._curve_ppg_r, th.pen_ppg_red),
            (self._curve_ppg_ir, th.pen_ppg_ir),
            (self._curve_Ut1, th.pen_ut1),
            (self._curve_Ut2, th.pen_ut2),
            (self._curve_Uc1, th.pen_uc1),
            (self._curve_Uc2, th.pen_uc2),
            (self._curve_ctd_ref1, th.pen_uc1),
            (self._curve_ctd_ref2, th.pen_uc2),
            (self._curve_accx, th.pen_x),
            (self._curve_accy, th.pen_y),
            (self._curve_accz, th.pen_z),
            (self._curve_gyrox, th.pen_x),
            (self._curve_gyroy, th.pen_y),
            (self._curve_gyroz, th.pen_z),
        )
        for curve, color in curve_colors:
            curve.setPen(pg.mkPen(color, width=w))

        if len(self._data_Uc1) > 0:
            self._refresh_avg_titles()
        else:
            for pw in all_plots:
                pw.setTitle(getattr(pw, "_base_title", ""), color=th.plot_title, size="10pt")

    @property
    def display_mode(self) -> str:
        return self._display_mode

    def set_display_mode(self, mode: str) -> None:
        """Switch between 'standard' (3-LED + 4 rows) and 'sport_hr' (Green | Ut1/Ut2 hero + 3-col aux)."""
        if mode not in ("standard", "sport_hr") or mode == self._display_mode:
            return
        self._display_mode = mode
        if mode == "sport_hr":
            self._ppg_layout.removeWidget(self._plot_ppg_g)
            self._ut_layout.removeWidget(self._plot_Ut1)
            self._ut_layout.removeWidget(self._plot_Ut2)
            self._imu_layout.removeWidget(self._plot_acc)
            self._imu_layout.removeWidget(self._plot_gyro)

            self._sport_hero_left.addWidget(self._plot_ppg_g, 1)
            self._sport_hero_right.addWidget(self._plot_Ut1, 1)
            self._sport_hero_right.addWidget(self._plot_Ut2, 1)
            self._sport_aux_layout.addWidget(self._plot_acc, 1)
            self._sport_aux_layout.addWidget(self._plot_gyro, 1)

            for w in (self._ppg_widget, self._ut_widget, self._uc_widget, self._imu_widget):
                w.hide()
                self._main_layout.setStretchFactor(w, 0)
            self._sport_hero_widget.show()
            self._sport_aux_header.show()
            self._sport_aux_widget.setVisible(self._aux_expanded)
            self._main_layout.setStretchFactor(self._sport_hero_widget, 3)
            self._main_layout.setStretchFactor(self._sport_aux_widget, 2 if self._aux_expanded else 0)
        else:
            self._sport_hero_left.removeWidget(self._plot_ppg_g)
            self._sport_hero_right.removeWidget(self._plot_Ut1)
            self._sport_hero_right.removeWidget(self._plot_Ut2)
            self._sport_aux_layout.removeWidget(self._plot_acc)
            self._sport_aux_layout.removeWidget(self._plot_gyro)

            self._ppg_layout.insertWidget(0, self._plot_ppg_g, 1)
            self._ut_layout.addWidget(self._plot_Ut1)
            self._ut_layout.addWidget(self._plot_Ut2)
            self._imu_layout.addWidget(self._plot_acc)
            self._imu_layout.addWidget(self._plot_gyro)

            for w in (self._sport_hero_widget, self._sport_aux_header, self._sport_aux_widget):
                w.hide()
                self._main_layout.setStretchFactor(w, 0)
            self._ppg_widget.show()
            self._ut_widget.show()
            self._uc_widget.show()
            self._imu_widget.show()
            self._main_layout.setStretchFactor(self._ppg_widget, 3)
            self._main_layout.setStretchFactor(self._ut_widget, 3)
            self._main_layout.setStretchFactor(self._uc_widget, 2)
            self._main_layout.setStretchFactor(self._imu_widget, 2)
        if self._last_pkt is not None:
            self._update_info_bar(self._last_pkt)
        self._update_plots()

    def _toggle_aux_row(self) -> None:
        self._aux_expanded = not self._aux_expanded
        self._sport_aux_widget.setVisible(self._aux_expanded)
        self._main_layout.setStretchFactor(self._sport_aux_widget, 2 if self._aux_expanded else 0)
        self._btn_toggle_aux.setText(
            "▾ 辅助通道（CTD 温度比值 Ut/(Ut-Uc) · ACC · GYRO）"
            if self._aux_expanded
            else "▸ 展开辅助通道（CTD 温度比值 Ut/(Ut-Uc) · ACC · GYRO）"
        )
        if self._aux_expanded:
            self._update_plots()

    def _build_info_bar(self) -> QWidget:
        deck = QWidget()
        deck_layout = QHBoxLayout(deck)
        deck_layout.setContentsMargins(0, 0, 0, 0)
        deck_layout.setSpacing(8)

        # 左侧：主传感器遥测 + PPG 实时心率卡片
        sensor_card = QFrame()
        sensor_card.setObjectName("telemetryCard")
        self._sensor_card = sensor_card
        layout = QVBoxLayout(sensor_card)
        layout.setContentsMargins(12, 6, 12, 6)
        layout.setSpacing(3)

        rows = [QHBoxLayout(), QHBoxLayout()]
        for row in rows:
            row.setSpacing(8)
            layout.addLayout(row)

        fields = (
            ("_lbl_mode", "模式: --", COLOR_PRIMARY, 0),
            ("_lbl_rate", "采样率: 接收 0 Hz | 设备 0 Hz", COLOR_TEXT, 0),
            ("_lbl_loss", "丢包率: 0.00% (0/0)", COLOR_TEXT, 0),
            ("_lbl_count", "数据包: 0", COLOR_TEXT_DIM, 0),
            ("_lbl_calib", "", COLOR_GREEN, 0),
            ("_lbl_realtime_hr", "实时心率: -- | SNR: --", COLOR_TEXT_DIM, 1),
            ("_lbl_diag", "诊断: --", COLOR_TEXT_DIM, 1),
        )
        for name, text, color, row in fields:
            elide = name in ("_lbl_diag", "_lbl_calib")
            label = _ElidedInfoLabel(text) if elide else QLabel(text)
            font_size = 9 if row == 0 else 10
            label.setFont(ui_font(font_size))
            label.setStyleSheet(f"color: {color}; font-size: {font_size}pt; background: transparent;")
            label.setWordWrap(False)
            setattr(self, name, label)
            rows[row].addWidget(label, 1 if elide else 0)
        self._lbl_calib.hide()
        rows[0].addStretch()

        self._lbl_mimu = QLabel("MIMU：未连接")
        self._lbl_mimu.setFont(ui_font(9))
        self._lbl_mimu.setWordWrap(False)
        self._lbl_mimu.setStyleSheet(f"color: {COLOR_TEXT_DIM}; background: transparent; font-size: 9pt;")
        layout.addWidget(self._lbl_mimu)

        deck_layout.addWidget(sensor_card, 14)
        deck_layout.addWidget(self._build_polar_card(), 9)
        return deck

    def _build_polar_card(self) -> QFrame:
        t = TRANSLATIONS[self._lang]
        card = QFrame()
        card.setObjectName("polarCard")
        self._polar_card = card
        root = QHBoxLayout(card)
        root.setContentsMargins(10, 6, 10, 6)
        root.setSpacing(10)

        # 左半：开关、扫描/设备选择、连接与状态徽章
        left = QVBoxLayout()
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(4)

        ctrl_row = QHBoxLayout()
        ctrl_row.setContentsMargins(0, 0, 0, 0)
        ctrl_row.setSpacing(6)

        self._chk_polar_sync = QCheckBox(t["polar_sync"])
        self._chk_polar_sync.setToolTip(t["polar_sync_tip"])
        self._chk_polar_sync.setCursor(Qt.PointingHandCursor)
        self._chk_polar_sync.toggled.connect(self._on_polar_sync_toggled)
        ctrl_row.addWidget(self._chk_polar_sync)

        self._combo_polar_device = QComboBox()
        self._combo_polar_device.setObjectName("polarDeviceCombo")
        self._combo_polar_device.setView(QListView(self._combo_polar_device))
        self._combo_polar_device.setFixedHeight(26)
        self._combo_polar_device.setMinimumWidth(120)
        self._combo_polar_device.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self._combo_polar_device.addItem(t["polar_no_device"], None)
        ctrl_row.addWidget(self._combo_polar_device, 1)

        self._btn_polar_scan = QPushButton(t["polar_scan"])
        self._btn_polar_scan.setProperty("secondary", True)
        self._btn_polar_scan.setFixedHeight(26)
        self._btn_polar_scan.setCursor(Qt.PointingHandCursor)
        self._btn_polar_scan.clicked.connect(self.polar_scan_requested.emit)
        ctrl_row.addWidget(self._btn_polar_scan)

        self._btn_polar_connect = QPushButton(t["polar_connect"])
        self._btn_polar_connect.setObjectName("btn_polar_connect")
        self._btn_polar_connect.setFixedHeight(26)
        self._btn_polar_connect.setCursor(Qt.PointingHandCursor)
        self._btn_polar_connect.clicked.connect(self._on_polar_connect_clicked)
        ctrl_row.addWidget(self._btn_polar_connect)
        left.addLayout(ctrl_row)

        status_row = QHBoxLayout()
        status_row.setContentsMargins(0, 0, 0, 0)
        status_row.setSpacing(6)

        self._polar_dot = QLabel()
        self._polar_dot.setFixedSize(9, 9)
        status_row.addWidget(self._polar_dot)

        self._lbl_polar_status = _ElidedInfoLabel(t["polar_disconnected"])
        self._lbl_polar_status.setFont(ui_font(9))
        status_row.addWidget(self._lbl_polar_status, 1)

        self._lbl_polar_contact = QLabel("")
        self._lbl_polar_contact.setFont(ui_font(9))
        self._lbl_polar_contact.hide()
        status_row.addWidget(self._lbl_polar_contact)

        self._lbl_polar_battery = QLabel("")
        self._lbl_polar_battery.setFont(ui_font(9))
        self._lbl_polar_battery.hide()
        status_row.addWidget(self._lbl_polar_battery)
        left.addLayout(status_row)

        root.addLayout(left, 1)

        # 右半：醒目 Polar H10 实时心率读数盒
        bpm_box = QFrame()
        bpm_box.setObjectName("polarBpmBox")
        bpm_box.setMinimumWidth(98)
        bpm_layout = QVBoxLayout(bpm_box)
        bpm_layout.setContentsMargins(10, 2, 10, 2)
        bpm_layout.setSpacing(0)
        bpm_layout.setAlignment(Qt.AlignCenter)

        self._lbl_polar_tag = QLabel("POLAR H10")
        self._lbl_polar_tag.setAlignment(Qt.AlignCenter)
        self._lbl_polar_tag.setStyleSheet(
            f"color: {COLOR_TEXT_DIM}; font-size: 7.5pt; font-weight: 700; "
            f"letter-spacing: 0.8px; background: transparent;"
        )
        bpm_layout.addWidget(self._lbl_polar_tag)

        val_row = QHBoxLayout()
        val_row.setContentsMargins(0, 0, 0, 0)
        val_row.setSpacing(3)
        val_row.setAlignment(Qt.AlignBaseline | Qt.AlignHCenter)

        self._lbl_polar_bpm = QLabel("--")
        self._lbl_polar_bpm.setStyleSheet(
            f"color: {COLOR_TEXT_DIM}; font-size: 20pt; font-weight: 700; background: transparent;"
        )
        val_row.addWidget(self._lbl_polar_bpm)

        self._lbl_polar_unit = QLabel("BPM")
        self._lbl_polar_unit.setStyleSheet(
            f"color: {COLOR_TEXT_DIM}; font-size: 8.5pt; font-weight: 600; background: transparent;"
        )
        val_row.addWidget(self._lbl_polar_unit)
        bpm_layout.addLayout(val_row)

        self._lbl_polar_rr = QLabel("RR --")
        self._lbl_polar_rr.setAlignment(Qt.AlignCenter)
        self._lbl_polar_rr.setStyleSheet(
            f"color: {COLOR_TEXT_DIM}; font-size: 8pt; background: transparent;"
        )
        bpm_layout.addWidget(self._lbl_polar_rr)

        root.addWidget(bpm_box)
        self._refresh_polar_visuals()
        return card

    def _on_polar_sync_toggled(self, checked: bool) -> None:
        self._refresh_polar_visuals()
        self.polar_sync_toggled.emit(checked)

    def _on_polar_connect_clicked(self) -> None:
        if self._polar_state in ("connecting", "connected", "reconnecting"):
            self.polar_disconnect_requested.emit()
            return
        device = self._combo_polar_device.currentData()
        if isinstance(device, PolarDeviceInfo):
            self.polar_connect_requested.emit(device)
        else:
            self.polar_scan_requested.emit()

    @property
    def polar_sync_enabled(self) -> bool:
        return self._chk_polar_sync.isChecked()

    def set_polar_sync_enabled(self, enabled: bool) -> None:
        self._chk_polar_sync.setChecked(enabled)

    def set_polar_scanning(self, scanning: bool) -> None:
        self._polar_scanning = scanning
        t = TRANSLATIONS[self._lang]
        self._btn_polar_scan.setEnabled(
            not scanning and self._polar_state == "disconnected"
        )
        self._btn_polar_scan.setText(t["polar_scanning"] if scanning else t["polar_scan"])

    def set_polar_devices(self, devices: list[PolarDeviceInfo]) -> None:
        current = self._combo_polar_device.currentData()
        current_addr = current.address.lower() if isinstance(current, PolarDeviceInfo) else None
        self._polar_devices = list(devices)
        self._combo_polar_device.blockSignals(True)
        self._combo_polar_device.clear()
        if not devices:
            self._combo_polar_device.addItem(TRANSLATIONS[self._lang]["polar_no_device"], None)
        else:
            selected_idx = 0
            for idx, dev in enumerate(devices):
                self._combo_polar_device.addItem(dev.display_label(self._lang), dev)
                if current_addr and dev.address.lower() == current_addr:
                    selected_idx = idx
            self._combo_polar_device.setCurrentIndex(selected_idx)
        self._combo_polar_device.blockSignals(False)
        self._refresh_polar_visuals()

    def set_polar_state(self, state: str, detail: str = "", ready: Optional[bool] = None) -> None:
        self._polar_state = state
        self._polar_detail = detail
        if ready is not None:
            self._polar_ready = ready
        elif state in ("disconnected", "connecting", "reconnecting"):
            self._polar_ready = False
        if state in ("connected", "simulated") and self._polar_ready:
            self._polar_alert = False
        if state == "disconnected":
            self._polar_last_hr = None
            self._polar_battery = None
            self._polar_alert = False
        self._refresh_polar_visuals()

    def set_polar_readiness(self, ready: bool) -> None:
        self._polar_ready = ready
        if ready:
            self._polar_alert = False
        self._refresh_polar_visuals()

    def set_polar_battery(self, level: Optional[int]) -> None:
        self._polar_battery = level
        self._refresh_polar_visuals()

    def set_polar_alert(self, active: bool, detail: str = "") -> None:
        self._polar_alert = active
        if detail:
            self._polar_detail = detail
        self._refresh_polar_visuals()

    def handle_polar_hr(self, pkt: PolarHRPacket) -> None:
        self._polar_last_hr = pkt
        recorder = getattr(self, "_polar_recorder", None)
        if self._is_recording and recorder is not None:
            sample_idx = (
                max(self._quality.expected_count - 1, 0)
                if self._quality.expected_count > 0
                else None
            )
            recorder.write_hr(pkt, sample_idx)
        self._refresh_polar_visuals()

    def handle_polar_ecg(self, frame: PolarECGFrame) -> None:
        recorder = getattr(self, "_polar_recorder", None)
        if self._is_recording and recorder is not None:
            sample_idx = (
                max(self._quality.expected_count - 1, 0)
                if self._quality.expected_count > 0
                else None
            )
            recorder.write_ecg(frame, sample_idx)

    def handle_polar_disconnect(self, reason: str = "") -> None:
        recorder = getattr(self, "_polar_recorder", None)
        if self._is_recording and recorder is not None:
            recorder.record_disconnect(reason)
            self._polar_alert = True
        self._refresh_polar_visuals()

    def handle_polar_reconnect(self) -> None:
        recorder = getattr(self, "_polar_recorder", None)
        if self._is_recording and recorder is not None:
            recorder.record_reconnect()
        self._polar_alert = False
        self._refresh_polar_visuals()

    def _refresh_polar_visuals(self) -> None:
        t = TRANSLATIONS[self._lang]
        th = self._theme
        active_ble = self._polar_state in ("connecting", "connected", "reconnecting")
        connected = self._polar_state in ("connected", "simulated")
        self._combo_polar_device.setEnabled(not active_ble)
        self._btn_polar_scan.setEnabled(not active_ble and not self._polar_scanning)
        self._btn_polar_connect.setEnabled(self._polar_state != "simulated")
        self._btn_polar_connect.setText(
            t["polar_disconnect"] if active_ble else t["polar_connect"]
        )

        # Card border & accent state
        if self._polar_alert:
            card_bg, card_border = th.polar_alert_bg, th.red
            dot_color, status_color = th.red, th.polar_alert_text
            status_text = (
                t["polar_disconnect_recording"]
                if self._is_recording
                else t["polar_reconnecting"]
            )
        elif self._polar_state == "simulated" and self._polar_ready:
            card_bg, card_border = th.polar_sim_bg, th.polar_sim_border
            dot_color, status_color = th.green, th.green
            status_text = t["polar_sim_ready"]
        elif self._polar_state == "connected" and self._polar_ready:
            card_bg, card_border = th.polar_ready_bg, th.polar_ready_border
            dot_color, status_color = th.green, th.green
            status_text = t["polar_ready"]
        elif self._polar_state == "connected":
            card_bg, card_border = th.card, th.polar_wait_border
            dot_color, status_color = th.orange, th.orange
            status_text = t["polar_waiting_streams"]
        elif self._polar_state == "connecting":
            card_bg, card_border = th.card, th.primary
            dot_color, status_color = th.orange, th.orange
            status_text = t["polar_connecting"]
        elif self._polar_state == "reconnecting":
            card_bg, card_border = th.polar_alert_bg, th.red
            dot_color, status_color = th.red, th.polar_alert_text
            status_text = t["polar_reconnecting"]
        else:
            card_bg = th.card
            card_border = th.polar_armed_border if self._chk_polar_sync.isChecked() else th.border
            dot_color, status_color = th.polar_dot_idle, th.text_dim
            status_text = (
                t["polar_sync_armed"]
                if self._chk_polar_sync.isChecked()
                else t["polar_disconnected"]
            )

        check_icon = (Path(__file__).resolve().parent / "assets" / "check_white.svg").as_posix()
        self._polar_card.setStyleSheet(f"""
            QFrame#polarCard {{
                background: {card_bg};
                border: 1px solid {card_border};
                border-radius: 10px;
            }}
            QFrame#polarBpmBox {{
                background: {th.polar_box_bg};
                border: 1px solid {th.polar_box_alert_border if self._polar_alert else th.polar_box_border};
                border-radius: 8px;
            }}
            QCheckBox {{
                background: transparent;
                color: {th.text};
                font-size: 9.5pt;
                font-weight: 500;
                spacing: 6px;
            }}
            QCheckBox::indicator {{
                width: 15px;
                height: 15px;
                border-radius: 4px;
                border: 1px solid {th.border_strong};
                background: {th.input_bg};
            }}
            QCheckBox::indicator:checked {{
                background: {th.primary};
                border: 1px solid {th.accent_light};
                image: url({check_icon});
            }}
            QComboBox#polarDeviceCombo {{
                background: {th.input_bg};
                color: {th.text};
                border: 1px solid {th.sec_border};
                border-radius: 6px;
                padding: 0 8px;
                font-size: 9pt;
            }}
            QPushButton {{
                font-size: 9pt;
                padding: 0 10px;
                border-radius: 6px;
            }}
            QPushButton[secondary="true"] {{
                background: {th.sec_bg};
                color: {th.text};
                border: 1px solid {th.sec_border};
            }}
            QPushButton[secondary="true"]:hover {{
                background: {th.sec_hover};
            }}
            QPushButton#btn_polar_connect {{
                background: {"#B91C1C" if active_ble else th.primary};
                color: white;
                border: none;
            }}
            QPushButton#btn_polar_connect:hover {{
                background: {th.red_hover if active_ble else th.primary_hover};
            }}
            QPushButton#btn_polar_connect:disabled, QPushButton:disabled {{
                background: {th.disabled_bg};
                color: {th.disabled_text};
                border: 1px solid {th.disabled_border};
            }}
        """ + combo_popup_qss(th))

        self._polar_dot.setStyleSheet(
            f"background: {dot_color}; border-radius: 4px;"
        )
        self._lbl_polar_status.setText(status_text)
        self._lbl_polar_status.setStyleSheet(
            f"color: {status_color}; background: transparent; font-size: 9pt; font-weight: 500;"
        )

        # Battery pill
        if connected and not self._polar_alert and self._polar_battery is not None:
            bat_color = th.red if self._polar_battery < 20 else th.text
            self._lbl_polar_battery.setText(f"{self._polar_battery}%")
            self._lbl_polar_battery.setStyleSheet(
                f"color: {bat_color}; background: {th.sec_bg}; border: 1px solid {th.sec_border}; "
                f"border-radius: 4px; padding: 1px 6px; font-size: 8.5pt;"
            )
            self._lbl_polar_battery.show()
        else:
            self._lbl_polar_battery.hide()

        # Skin contact pill
        pkt = self._polar_last_hr
        if connected and not self._polar_alert and pkt is not None and pkt.contact_supported and pkt.contact_detected is not None:
            if pkt.contact_detected:
                self._lbl_polar_contact.setText(t["polar_contact_ok"])
                self._lbl_polar_contact.setStyleSheet(
                    f"color: {th.green}; background: {th.green_bg}; border: 1px solid {th.green_border}; "
                    f"border-radius: 4px; padding: 1px 6px; font-size: 8.5pt;"
                )
            else:
                self._lbl_polar_contact.setText(t["polar_contact_poor"])
                self._lbl_polar_contact.setStyleSheet(
                    f"color: {th.orange}; background: {th.orange_bg}; border: 1px solid {th.orange_border}; "
                    f"border-radius: 4px; padding: 1px 6px; font-size: 8.5pt; font-weight: 600;"
                )
            self._lbl_polar_contact.show()
        else:
            self._lbl_polar_contact.hide()

        # Live BPM readout
        if connected and not self._polar_alert and pkt is not None and pkt.bpm > 0:
            self._lbl_polar_bpm.setText(f"{pkt.bpm}")
            self._lbl_polar_bpm.setStyleSheet(
                f"color: {th.polar}; font-size: 20pt; font-weight: 700; background: transparent;"
            )
            self._lbl_polar_unit.setStyleSheet(
                f"color: {th.polar_unit_active}; font-size: 8.5pt; font-weight: 600; background: transparent;"
            )
            if pkt.rr_ms:
                self._lbl_polar_rr.setText(f"RR {pkt.rr_ms[-1]:.0f} ms")
                self._lbl_polar_rr.setStyleSheet(
                    f"color: {th.polar_rr_active}; font-size: 8pt; background: transparent;"
                )
            else:
                self._lbl_polar_rr.setText("130 Hz ECG" if self._polar_ready else "HR")
                self._lbl_polar_rr.setStyleSheet(
                    f"color: {th.text_dim}; font-size: 8pt; background: transparent;"
                )
        else:
            self._lbl_polar_bpm.setText("--")
            bpm_dim = th.polar_alert_text if self._polar_alert else th.text_dim
            self._lbl_polar_bpm.setStyleSheet(
                f"color: {bpm_dim}; font-size: 20pt; font-weight: 700; background: transparent;"
            )
            self._lbl_polar_unit.setStyleSheet(
                f"color: {th.text_dim}; font-size: 8.5pt; font-weight: 600; background: transparent;"
            )
            self._lbl_polar_rr.setText("LINK LOST" if self._polar_alert else "RR --")
            self._lbl_polar_rr.setStyleSheet(
                f"color: {bpm_dim}; font-size: 8pt; background: transparent;"
            )

    def _make_plot(self, title: str, color: str) -> tuple[pg.PlotWidget, pg.PlotDataItem]:
        """创建一个暗色风格的 pyqtgraph 绘图组件"""
        pw = pg.PlotWidget()
        pw.setFrameStyle(QFrame.StyledPanel | QFrame.Plain)
        pw.setStyleSheet(
            f"background-color: {COLOR_PLOT_BG}; "
            f"border: 1px solid {COLOR_CARD_BORDER}; border-radius: 8px;"
        )
        pw.setTitle(title, color=COLOR_TEXT_DIM, size="10pt")
        pw.getPlotItem().titleLabel.item.setFont(ui_font(10))
        for axis in ("left", "bottom"):
            pw.getAxis(axis).setStyle(tickFont=ui_font(8))
        pw.getAxis("left").setStyle(maxTextLevel=0, hideOverlappingLabels=True)
        pw.showGrid(x=True, y=True, alpha=0.10)
        pw.getAxis("left").setPen(pg.mkPen("#364B63"))
        pw.getAxis("bottom").setPen(pg.mkPen("#364B63"))
        pw.getAxis("left").setTextPen(pg.mkPen("#8CA1B8"))
        pw.getAxis("bottom").setTextPen(pg.mkPen("#8CA1B8"))
        pw.setBackground(COLOR_PLOT_BG)
        curve = pw.plot(pen=pg.mkPen(color, width=1.6))
        return pw, curve

    # ── 数据处理 ─────────────────────────────────────────

    def _reset_quality_stats(self):
        self._quality.reset()
        self._last_missing_before = 0
        self._last_rx_hz = 0
        self._last_device_hz = 0
        self._last_expected_count = 0
        self._sample_count = 0

    def handle_raw_data(self, pkt: RawDataPacket):
        """接收并缓存一个多光谱原始数据包"""
        self._sample_count += 1
        self._packet_count += 1
        missing_before = self._quality.observe(pkt.sequence)
        if not self._quality.latest_sequence_observation.accepted:
            return
        self._last_missing_before = missing_before

        # 追加数据缓冲区
        self._data_Uc1.append(pkt.Uc1)
        self._data_Uc2.append(pkt.Uc2)
        self._data_Ut1.append(pkt.Ut1)
        self._data_Ut2.append(pkt.Ut2)
        self._data_Accx.append(pkt.acc_x)
        self._data_Accy.append(pkt.acc_y)
        self._data_Accz.append(pkt.acc_z)
        self._data_Gyrox.append(pkt.gyro_x)
        self._data_Gyroy.append(pkt.gyro_y)
        self._data_Gyroz.append(pkt.gyro_z)
        self._data_ppg_g.append(pkt.ppg_green)
        self._data_ppg_r.append(pkt.ppg_red)
        self._data_ppg_ir.append(pkt.ppg_ir)

        # CSV 实时写入
        if self._is_recording and self._csv_writer:
            if not getattr(self, "_raw_first_packet_anchored", True):
                self._raw_first_packet_anchored = True
                polar_rec = getattr(self, "_polar_recorder", None)
                if polar_rec is not None:
                    polar_rec.anchor_raw_start(time.monotonic())
            sample_index = max(self._quality.expected_count - 1, 0)
            rows = timeline_packet_to_csv_rows(pkt, sample_index, missing_before)
            self._csv_writer.writerows(rows)
            self._recorded_sample_count += 1
            self._flush_counter += 1
            if self._flush_counter >= 100:
                self._csv_file.flush()
                self._flush_counter = 0

        # 缓存最新包, 信息条由 _update_plots 按帧率更新
        self._last_pkt = pkt

    def _update_info_bar(self, pkt: RawDataPacket):
        t = TRANSLATIONS[self._lang]
        status = self._last_status
        if status and status.ppg_channel == 0:
            mode = "PPG 关闭" if self._lang == "zh" else "PPG off"
        elif self._display_mode == "sport_hr" and (pkt.ppg_red or pkt.ppg_ir):
            mode = "光路不符" if self._lang == "zh" else "Mismatch"
        elif status and status.work_mode is not None:
            mode = {0: "G+R+IR", 1: "R+IR", 2: "Green"}.get(status.work_mode, "--")
        elif self._mimu_simulating:
            mode = "Green" if self._display_mode == "sport_hr" else "G+R+IR"
        else:
            mode = "待确认" if self._lang == "zh" else "Unknown"
        self._lbl_mode.setText(f"{t.get('mode', 'Mode')}: {mode}")
        self._lbl_mode.setToolTip(mode)
        self._lbl_loss.setText(
            f"{t.get('packet_loss', 'Loss')}: {self._quality.loss_rate * 100:.2f}% "
            f"({self._quality.missing_count}/{self._quality.expected_count})"
        )
        self._lbl_count.setText(
            f"{t.get('pkt_count', 'Packets')}: {self._quality.received_count}"
        )

    def handle_calib_status(self, text: str):
        """处理固件发送的标定状态文本"""
        # 诊断详情仍在接收日志中，不覆盖标定进度或独立的MIMU状态。
        if text.startswith(("DEBUG:", "DBG:", "[DEBUG-", "[SYSTEM]", "[ADC]", "[PPG]", "[MIMU]")):
            return
        self._lbl_calib.setVisible(True)
        self._lbl_calib.setText(text)
        # 根据内容切换颜色
        if "OK" in text or "saved" in text:
            self._calib_state = "green"
        elif "REJECTED" in text:
            self._calib_state = "red"
        else:
            self._calib_state = "orange"
        self._apply_calib_style()

    def handle_rf_event(self, event, marker="live"):
        self._rf_last = event
        self.handle_calib_status(event.summary)
        if self._is_recording:
            if self._rf_csv_file is None:
                self._rf_csv_file = self._rf_path.open("w", newline="", encoding="utf-8-sig")
                self._rf_csv_writer = csv.writer(self._rf_csv_file)
                self._rf_csv_writer.writerow(RF_CSV_HEADER)
            elapsed = time.monotonic() - self._recording_start_time
            self._rf_csv_writer.writerow(event_row(event, elapsed, self._quality.expected_count-1, marker))
            self._rf_csv_file.flush()

    def handle_status_data(self, status: StatusPacket):
        """处理固件 1Hz Raw 链路诊断状态帧。"""
        snapshot = self._quality.observe_status(status)
        self._last_status = status
        self._mimu_status_time = time.monotonic()
        self._mimu_connected = True
        self._update_mimu_status()
        self._lbl_diag.setText(status_packet_to_summary(status, snapshot, self._lang))
        self._diag_warn = bool(snapshot.adc_error_delta)
        self._apply_diag_style()
        if self._is_recording and self._status_csv_writer:
            start = self._recording_start_time or time.monotonic()
            elapsed = time.monotonic() - start
            self._status_csv_writer.writerow(status_packet_to_csv_row(status, snapshot, elapsed))
            self._status_csv_file.flush()

    def handle_connection_changed(self, connected: bool):
        if connected:
            if self.is_recording:
                self._quality.rebase()
            else:
                self._quality.reset()
        self._mimu_connected = connected
        self._last_status = None
        self._mimu_status_time = None
        self._update_mimu_status()

    def _update_mimu_status(self):
        zh = self._lang == "zh"
        th = self._theme
        color = th.text_dim
        if self._mimu_simulating:
            text = "MIMU：模拟数据" if zh else "MIMU: Simulated data"
        elif not self._mimu_connected:
            text = "MIMU：未连接" if zh else "MIMU: Disconnected"
        elif self._last_status is None:
            text = "MIMU：等待设备状态" if zh else "MIMU: Waiting for device status"
        else:
            text = mimu_status_text(self._last_status, self._lang)
            state = self._last_status.mimu_state
            color = {1: th.green, 2: th.orange, 3: th.green, 4: th.red}.get(state, th.text_dim)
            if self._mimu_status_time is not None and time.monotonic() - self._mimu_status_time > 3.5:
                text = ("状态已过期，上次 " if zh else "Stale status, last ") + text
                color = th.orange
        self._lbl_mimu.setText(text)
        self._lbl_mimu.setStyleSheet(f"color: {color}; background: transparent; font-size: 9pt;")
        self._lbl_mimu.setToolTip(text + ("\n这是初始化结果，不代表本次标定成功或持续通信健康；后台恢复使用历史零偏。"
                                         if zh else "\nInitialization result, not calibration success or continuous link health; recovery uses saved offsets."))

    def handle_raw_parse_stats(self, raw_total: int, raw_invalid: int):
        """Record PC-side Raw parser counters for the next STATUS snapshot."""
        self._quality.observe_parser_stats(raw_total, raw_invalid)

    def _update_plots(self):
        """33ms 定时刷新波形, 仅绘制最近 VISIBLE_POINTS 个点"""
        if len(self._data_Uc1) == 0:
            return

        # PPG 波形 (ADU→nA 转换后显示, 裁剪至可见窗口)
        self._curve_ppg_g.setData([v * PPG_ADU_TO_NA for v in list(self._data_ppg_g)[-VISIBLE_POINTS:]])
        if self._display_mode == "standard":
            self._curve_ppg_r.setData([v * PPG_ADU_TO_NA for v in list(self._data_ppg_r)[-VISIBLE_POINTS:]])
            self._curve_ppg_ir.setData([v * PPG_ADU_TO_NA for v in list(self._data_ppg_ir)[-VISIBLE_POINTS:]])

        # 桥顶电压波形
        self._curve_Ut1.setData(list(self._data_Ut1)[-VISIBLE_POINTS:])
        self._curve_Ut2.setData(list(self._data_Ut2)[-VISIBLE_POINTS:])

        if self._display_mode == "standard":
            self._curve_Uc1.setData(list(self._data_Uc1)[-VISIBLE_POINTS:])
            self._curve_Uc2.setData(list(self._data_Uc2)[-VISIBLE_POINTS:])
            self._curve_accx.setData(list(self._data_Accx)[-VISIBLE_POINTS:])
            self._curve_accy.setData(list(self._data_Accy)[-VISIBLE_POINTS:])
            self._curve_accz.setData(list(self._data_Accz)[-VISIBLE_POINTS:])
            self._curve_gyrox.setData(list(self._data_Gyrox)[-VISIBLE_POINTS:])
            self._curve_gyroy.setData(list(self._data_Gyroy)[-VISIBLE_POINTS:])
            self._curve_gyroz.setData(list(self._data_Gyroz)[-VISIBLE_POINTS:])
        elif self._aux_expanded:
            ut1_win = list(self._data_Ut1)[-VISIBLE_POINTS:]
            uc1_win = list(self._data_Uc1)[-VISIBLE_POINTS:]
            ut2_win = list(self._data_Ut2)[-VISIBLE_POINTS:]
            uc2_win = list(self._data_Uc2)[-VISIBLE_POINTS:]
            self._curve_ctd_ref1.setData(
                [compute_ctd_temp_ratio(ut, uc) for ut, uc in zip(ut1_win, uc1_win)],
                connect="finite",
            )
            self._curve_ctd_ref2.setData(
                [compute_ctd_temp_ratio(ut, uc) for ut, uc in zip(ut2_win, uc2_win)],
                connect="finite",
            )
            self._curve_accx.setData(list(self._data_Accx)[-VISIBLE_POINTS:])
            self._curve_accy.setData(list(self._data_Accy)[-VISIBLE_POINTS:])
            self._curve_accz.setData(list(self._data_Accz)[-VISIBLE_POINTS:])
            self._curve_gyrox.setData(list(self._data_Gyrox)[-VISIBLE_POINTS:])
            self._curve_gyroy.setData(list(self._data_Gyroy)[-VISIBLE_POINTS:])
            self._curve_gyroz.setData(list(self._data_Gyroz)[-VISIBLE_POINTS:])

        # 刷新各曲线标题的最近10点平均值
        self._refresh_avg_titles()

        # 信息条按帧率更新
        if self._last_pkt is not None:
            self._update_info_bar(self._last_pkt)

    @staticmethod
    def _last_n_avg(deq, n=10):
        if not deq:
            return 0.0
        window = list(deq)[-n:]
        return sum(window) / len(window)

    def _refresh_avg_titles(self):
        """更新各 plot 标题, 在曲线名称后追加最近10点平均值"""
        title_col = self._theme.plot_title
        dim = self._theme.text_dim
        # 单通道曲线: 标题格式 "名称  avg:值"
        for plot, deq in (
            (self._plot_ppg_g, self._data_ppg_g),
            (self._plot_ppg_r, self._data_ppg_r),
            (self._plot_ppg_ir, self._data_ppg_ir),
            (self._plot_Ut1, self._data_Ut1),
            (self._plot_Ut2, self._data_Ut2),
            (self._plot_Uc1, self._data_Uc1),
            (self._plot_Uc2, self._data_Uc2),
        ):
            avg = self._last_n_avg(deq)
            # PPG 通道显示 nA, 其他通道保持不变
            if plot in (self._plot_ppg_g, self._plot_ppg_r, self._plot_ppg_ir):
                avg_na = avg * PPG_ADU_TO_NA
                title = (
                    f"{plot._base_title}"
                    f"<span style='color:{dim};font-size:9pt'>  avg:{avg_na:.1f} nA</span>"
                )
            else:
                title = (
                    f"{plot._base_title}"
                    f"<span style='color:{dim};font-size:9pt'>  avg:{avg:.1f}</span>"
                )
            plot.setTitle(title, color=title_col, size="10pt")

        # ACC 三轴: 标题格式 "ACC (g)  X:值 Y:值 Z:值"
        ax = self._last_n_avg(self._data_Accx)
        ay = self._last_n_avg(self._data_Accy)
        az = self._last_n_avg(self._data_Accz)
        self._plot_acc.setTitle(
            f"{self._plot_acc._base_title}"
            f"<span style='color:{dim};font-size:9pt'>  X:{ax:.3f} Y:{ay:.3f} Z:{az:.3f}</span>",
            color=title_col, size="10pt",
        )

        # GYRO 三轴: 标题格式 "GYRO (dps)  X:值 Y:值 Z:值"
        gx = self._last_n_avg(self._data_Gyrox)
        gy = self._last_n_avg(self._data_Gyroy)
        gz = self._last_n_avg(self._data_Gyroz)
        self._plot_gyro.setTitle(
            f"{self._plot_gyro._base_title}"
            f"<span style='color:{dim};font-size:9pt'>  X:{gx:.1f} Y:{gy:.1f} Z:{gz:.1f}</span>",
            color=title_col, size="10pt",
        )

        if self._display_mode == "sport_hr":
            for plot, ut_deq, uc_deq in (
                (self._plot_ctd_ref1, self._data_Ut1, self._data_Uc1),
                (self._plot_ctd_ref2, self._data_Ut2, self._data_Uc2),
            ):
                ratios = [
                    compute_ctd_temp_ratio(ut, uc)
                    for ut, uc in zip(list(ut_deq)[-10:], list(uc_deq)[-10:])
                ]
                finite = [v for v in ratios if math.isfinite(v)]
                avg_txt = f"{(sum(finite) / len(finite)):.4f}" if finite else "--"
                plot.setTitle(
                    f"{plot._base_title}"
                    f"<span style='color:{dim};font-size:9pt'>  avg:{avg_txt}</span>",
                    color=title_col, size="10pt",
                )

    def _update_sample_rate(self):
        """1秒定时器: 刷新采样率"""
        self._update_mimu_status()
        t = TRANSLATIONS[self._lang]
        current_expected = self._quality.expected_count
        self._last_rx_hz = self._sample_count
        self._last_device_hz = max(0, current_expected - self._last_expected_count)
        self._last_expected_count = current_expected
        self._lbl_rate.setText(
            f"{t.get('sample_rate', 'Rate')}: "
            f"{t.get('rx_rate', 'RX')} {self._last_rx_hz} Hz | "
            f"{t.get('dev_rate', 'DEV')} {self._last_device_hz} Hz"
        )
        self._sample_count = 0

    # ── 录制 ─────────────────────────────────────────────

    def _update_realtime_hr(self):
        """每秒从绿光 PPG 估计一次心率，不触碰 IO 路径。"""
        t = TRANSLATIONS[self._lang]
        estimate = timed_estimate_green_fft_hr(list(self._data_ppg_g))
        self._last_hr_calc_ms = estimate.elapsed_ms
        calc_text = f"{t.get('hr_calc', 'Calc')} {estimate.elapsed_ms:.3f} ms"
        snr_text = (
            f"SNR {estimate.snr_db:.1f} dB"
            if estimate.snr_db is not None
            else "SNR --"
        )
        if estimate.ready and estimate.bpm is not None:
            self._lbl_realtime_hr.setText(
                f"{t.get('realtime_hr', 'Realtime HR')}: {estimate.bpm:.1f} BPM | "
                f"{snr_text} | {estimate.window_seconds:.0f}s | {calc_text}"
            )
            self._hr_state = "green"
            self._apply_realtime_hr_style()
            return

        if estimate.status == "filling":
            status = f"{t.get('hr_filling', 'Filling')} {estimate.window_seconds:.0f}s"
            self._hr_state = "dim"
        else:
            status = t.get("hr_weak", "Weak signal")
            self._hr_state = "orange"
        self._lbl_realtime_hr.setText(
            f"{t.get('realtime_hr', 'Realtime HR')}: -- ({status}) | "
            f"{snr_text} | {calc_text}"
        )
        self._apply_realtime_hr_style()

    def _toggle_record(
        self,
        raw_path: Path,
        *,
        polar_recorder: Optional[PolarSyncRecorder] = None,
        extra_processing_meta: Optional[dict[str, object]] = None,
        diagnostics: Optional[dict[str, object]] = None,
    ) -> bool:
        """
        切换录制状态.
        Returns: True=正在录制, False=停止录制
        """
        if not self._is_recording:
            raw_path = Path(raw_path)
            raw_path.parent.mkdir(parents=True, exist_ok=True)
            raw_path, status_path, marker_path = recording_output_paths(raw_path)
            self._csv_file = open(raw_path, "x", newline="", encoding="utf-8-sig")
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_writer.writerow(RAW_CSV_HEADER)
            processing_meta: dict[str, object] = {
                "schema_version": 2, "sample_rate_hz": RAW_RECORD_SAMPLE_RATE_HZ,
                "raw_columns_unchanged": True, "channels": list(HF_NAMES),
                "filter": "none",
                "time_alignment": "SampleIndex / sample_rate_hz",
                "gap_policy": "missing samples saved as NaN; ValidFlag=0",
                "adc_quality": "STATUS AdcErrorCounter/AdcErrorDelta report interval-level degradation/errors; "
                               "Raw ValidFlag does not certify fresh Ut or 10-sample averaging",
                "device_adc_mode": ("unknown" if not getattr(self, "_last_status", None)
                                    or self._last_status.fast_average is None
                                    else "fast-average" if self._last_status.fast_average else "single-shot"),
                "elapsed_clock": "monotonic",
            }
            if diagnostics:
                processing_meta["diagnostics"] = diagnostics
            if extra_processing_meta:
                processing_meta["sport_hr"] = dict(extra_processing_meta)
            if polar_recorder is not None:
                processing_meta["polar_sync"] = polar_recorder.metadata_summary()
            processing_path = raw_path.with_name(raw_path.stem + "_processing.json")
            processing_path.write_text(
                json.dumps(processing_meta, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
            self._processing_json_path = processing_path
            self._processing_meta = processing_meta
            self._polar_recorder = polar_recorder
            self._raw_first_packet_anchored = False
            self._status_csv_file = open(status_path, "w", newline="", encoding="utf-8-sig")
            self._status_csv_writer = csv.writer(self._status_csv_file)
            self._status_csv_writer.writerow(STATUS_CSV_HEADER)
            self._marker_path = marker_path
            self._marker_count = 0
            self._rf_path = raw_path.with_name(raw_path.stem + "_rf_events.csv")
            self._recording_start_time = time.monotonic()
            self._recorded_sample_count = 0
            self._reset_quality_stats()
            self._is_recording = True
            if self._rf_last is not None:
                self.handle_rf_event(self._rf_last, "recording_start_snapshot")
            self._flush_counter = 0
            return True
        else:
            self._stop_recording()
            return False

    def update_sport_hr_processing_meta(self, meta: dict[str, object]) -> None:
        """Persist updated non-PII Sport-HR metadata (e.g., trial remark) into _processing.json."""
        processing_path = getattr(self, "_processing_json_path", None)
        processing_meta = getattr(self, "_processing_meta", None)
        if processing_path is not None and isinstance(processing_meta, dict):
            processing_meta["sport_hr"] = dict(meta)
            try:
                processing_path.write_text(
                    json.dumps(processing_meta, ensure_ascii=False, indent=2),
                    encoding="utf-8",
                )
            except OSError:
                pass

    def _stop_recording(self):
        """停止录制并关闭文件"""
        self._is_recording = False
        polar_recorder = getattr(self, "_polar_recorder", None)
        if polar_recorder is not None:
            summary = polar_recorder.close()
            self._polar_recorder = None
            processing_path = getattr(self, "_processing_json_path", None)
            processing_meta = getattr(self, "_processing_meta", None)
            if processing_path is not None and isinstance(processing_meta, dict):
                processing_meta["polar_sync"] = summary
                try:
                    processing_path.write_text(
                        json.dumps(processing_meta, ensure_ascii=False, indent=2),
                        encoding="utf-8",
                    )
                except OSError:
                    pass
        self._processing_json_path = None
        self._processing_meta = None
        self._raw_first_packet_anchored = False
        if getattr(self, "_polar_alert", False):
            self._polar_alert = False
            if hasattr(self, "_refresh_polar_visuals"):
                self._refresh_polar_visuals()
        if self._csv_file:
            self._csv_file.flush()
            self._csv_file.close()
            self._csv_file = None
            self._csv_writer = None
        if self._status_csv_file:
            self._status_csv_file.flush()
            self._status_csv_file.close()
            self._status_csv_file = None
            self._status_csv_writer = None
        if self._marker_csv_file:
            self._marker_csv_file.flush()
            self._marker_csv_file.close()
            self._marker_csv_file = None
            self._marker_csv_writer = None
        self._marker_path = None
        self._marker_count = 0
        if self._rf_csv_file:
            self._rf_csv_file.flush()
            self._rf_csv_file.close()
            self._rf_csv_file = None
            self._rf_csv_writer = None
        self._rf_path = None
        self._recording_start_time = None
        self._recorded_sample_count = 0

    def add_marker(self, note: str = ""):
        """录制时记录一个 marker 标记点, 与原始数据时间轴同步"""
        if not self._is_recording:
            return
        if self._marker_csv_writer is None:
            if self._marker_path is None:
                return
            self._marker_csv_file = open(
                self._marker_path, "w", newline="", encoding="utf-8-sig"
            )
            self._marker_csv_writer = csv.writer(self._marker_csv_file)
            self._marker_csv_writer.writerow(["Elapsed(s)", "SampleIndex", "MarkerNo", "Note"])
        self._marker_count += 1
        elapsed = time.monotonic() - (self._recording_start_time or time.monotonic())
        sample_index = max(self._quality.expected_count - 1, 0)
        self._marker_csv_writer.writerow([
            f"{elapsed:.3f}", sample_index,
            self._marker_count, note,
        ])
        self._marker_csv_file.flush()

    @property
    def marker_count(self) -> int:
        return self._marker_count

    @property
    def is_recording(self) -> bool:
        return self._is_recording

    # ── 清屏 ─────────────────────────────────────────────

    def _clear_screen(self):
        """清除所有显示数据和曲线"""
        for d in (
            self._data_Uc1, self._data_Uc2, self._data_Ut1, self._data_Ut2,
            self._data_Accx, self._data_Accy, self._data_Accz,
            self._data_Gyrox, self._data_Gyroy, self._data_Gyroz,
            self._data_ppg_g, self._data_ppg_r, self._data_ppg_ir,
        ):
            d.clear()

        self._packet_count = 0
        self._start_time = time.monotonic()
        self._reset_quality_stats()
        self._last_status = None
        self._mimu_status_time = None
        self._update_mimu_status()

        # 停止录制
        if self._is_recording:
            self._stop_recording()

        # 清空曲线
        for curve in (
            self._curve_ppg_g, self._curve_ppg_r, self._curve_ppg_ir,
            self._curve_Ut1, self._curve_Ut2,
            self._curve_Uc1, self._curve_Uc2,
            self._curve_ctd_ref1, self._curve_ctd_ref2,
            self._curve_accx, self._curve_accy, self._curve_accz,
            self._curve_gyrox, self._curve_gyroy, self._curve_gyroz,
        ):
            curve.setData([])

        # 重置信息条 (含标定标签)
        t = TRANSLATIONS[self._lang]
        self._lbl_mode.setText(f"{t.get('mode', 'Mode')}: --")
        self._lbl_rate.setText(
            f"{t.get('sample_rate', 'Rate')}: "
            f"{t.get('rx_rate', 'RX')} 0 Hz | {t.get('dev_rate', 'DEV')} 0 Hz"
        )
        self._lbl_loss.setText(f"{t.get('packet_loss', 'Loss')}: 0.00% (0/0)")
        self._lbl_realtime_hr.setText(f"{t.get('realtime_hr', 'Realtime HR')}: --")
        self._hr_state = "dim"
        self._apply_realtime_hr_style()
        self._lbl_count.setText(f"{t.get('pkt_count', 'Packets')}: 0")
        self._lbl_diag.setText(f"{t.get('diag', 'Diag')}: --")
        self._diag_warn = False
        self._apply_diag_style()
        self._lbl_calib.setVisible(False)

    # ── 语言切换 ─────────────────────────────────────────

    def _apply_language(self, lang: str):
        """应用语言到所有 UI 元素"""
        self._lang = lang
        self._update_mimu_status()
        t = TRANSLATIONS[lang]
        self._lbl_mode.setText(f"{t.get('mode', 'Mode')}: --")
        self._lbl_rate.setText(
            f"{t.get('sample_rate', 'Rate')}: "
            f"{t.get('rx_rate', 'RX')} {self._last_rx_hz} Hz | "
            f"{t.get('dev_rate', 'DEV')} {self._last_device_hz} Hz"
        )
        self._lbl_loss.setText(
            f"{t.get('packet_loss', 'Loss')}: {self._quality.loss_rate * 100:.2f}% "
            f"({self._quality.missing_count}/{self._quality.expected_count})"
        )
        self._lbl_realtime_hr.setText(f"{t.get('realtime_hr', 'Realtime HR')}: --")
        self._lbl_count.setText(f"{t.get('pkt_count', 'Packets')}: 0")
        if self._last_status is None:
            self._lbl_diag.setText(f"{t.get('diag', 'Diag')}: --")

        # 更新 Polar 控件翻译
        self._chk_polar_sync.setText(t["polar_sync"])
        self._chk_polar_sync.setToolTip(t["polar_sync_tip"])
        self.set_polar_scanning(self._polar_scanning)
        self.set_polar_devices(self._polar_devices)
        self._refresh_polar_visuals()

        # 更新图表标题
        self._plot_ppg_g._base_title = t.get("ppg_green", "PPG Green") + " (nA)"
        self._plot_ppg_r._base_title = t.get("ppg_red", "PPG Red") + " (nA)"
        self._plot_ppg_ir._base_title = t.get("ppg_ir", "PPG IR") + " (nA)"
        self._plot_Ut1._base_title = t.get("bridge_top", "Ut1 (mV)")
        self._plot_Ut2._base_title = t.get("bridge_top", "Ut2 (mV)")
        self._plot_Uc1._base_title = t.get("bridge_mid", "Uc1 (mV)")
        self._plot_Uc2._base_title = t.get("bridge_mid", "Uc2 (mV)")
        self._plot_acc._base_title = t.get("acceleration", "ACC (g)")
        self._plot_gyro._base_title = "GYRO (dps)"
        self._refresh_avg_titles()

    # ── 模拟模式 ─────────────────────────────────────────

    def start_simulation(self):
        """启动 100Hz 模拟数据"""
        self._sim_step = 0
        self._mimu_simulating = True
        self._last_status = None
        self._mimu_status_time = None
        self._update_mimu_status()
        self._sim_timer.start(10)  # 100Hz

    def stop_simulation(self):
        """停止模拟"""
        self._sim_timer.stop()
        self._mimu_simulating = False
        self._update_mimu_status()

    def _sim_tick(self):
        """生成一个模拟多光谱原始数据包"""
        self._sim_step += 1
        t = self._sim_step / 100.0

        # 合成 PPG 信号 (~1.2Hz 心率, 17-bit 量级)
        base = 50000
        pulse = 8000 * math.sin(2 * math.pi * 1.2 * t)
        noise = (hash(int(t * 1000)) % 1000 - 500)

        pkt = RawDataPacket(
            Ut2=1200.0 + 5 * math.sin(0.1 * t),
            Ut1=1198.0 + 5 * math.sin(0.1 * t + 0.5),
            Uc2=600.0 + 2 * math.sin(0.2 * t),
            Uc1=601.0 + 2 * math.cos(0.15 * t),
            acc_x=0.01 * math.sin(2 * t),
            acc_y=0.01 * math.cos(3 * t),
            acc_z=1.0 + 0.005 * math.sin(t),
            gyro_x=2.0 * math.sin(0.5 * t),
            gyro_y=-1.5 * math.cos(0.7 * t),
            gyro_z=0.8 * math.sin(0.3 * t + 1.0),
            ppg_green=int(base + pulse + noise) & 0x01FFFF,
            ppg_red=0.0 if self._display_mode == "sport_hr" else (int(base * 0.8 + pulse * 0.6 + noise * 0.8) & 0x01FFFF),
            ppg_ir=0.0 if self._display_mode == "sport_hr" else (int(base * 0.7 + pulse * 0.5 + noise * 0.7) & 0x01FFFF),
            sequence=self._sim_step & 0xFFFF,
        )
        self.handle_raw_data(pkt)
