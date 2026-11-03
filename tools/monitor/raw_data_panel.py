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

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QFrame, QSizePolicy,
)
import pyqtgraph as pg

from protocol import RawDataPacket, StatusPacket
from rf_events import RF_CSV_HEADER, event_row
from raw_quality import DiagnosticSnapshot, RawQualityStats
from realtime_hr import timed_estimate_green_fft_hr

# 复用 dashboard 的配色常量
from dashboard import (
    COLOR_BG, COLOR_CARD, COLOR_CARD_BORDER,
    COLOR_PRIMARY, COLOR_TEXT, COLOR_TEXT_DIM,
    COLOR_GREEN, COLOR_ORANGE, COLOR_RED,
    TRANSLATIONS, ui_font,
)

# 数据缓冲区大小 (存储量, 大于可见窗口以平滑过渡)
PLOT_BUFFER = 2000
# 可见窗口大小 (实际绘制点数)
VISIBLE_POINTS = 800
RAW_RECORD_SAMPLE_RATE_HZ = 100.0

# MAX30101 ADU → nA 转换系数
# 18-bit/16384nA: 16384/262143 ≈ 0.0625 nA/ADU
# 17-bit/8192nA:   8192/131071 ≈ 0.0625 nA/ADU
PPG_ADU_TO_NA = 1.0 / 16.0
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
    """原始传感器数据可视化面板"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._lang = "zh"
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

        # 顶部信息条
        layout.addWidget(self._build_info_bar())

        # PPG 三通道波形区: 左=Green, 右上=Red, 右下=IR
        ppg_widget = QWidget()
        ppg_layout = QHBoxLayout(ppg_widget)
        ppg_layout.setContentsMargins(0, 0, 0, 0)
        ppg_layout.setSpacing(6)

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

    def _build_info_bar(self) -> QFrame:
        frame = QFrame()
        frame.setObjectName("card")
        frame.setStyleSheet("QLabel { background: transparent; font-size: 11pt; font-weight: 400; }")
        layout = QVBoxLayout(frame)
        layout.setContentsMargins(10, 4, 10, 4)
        layout.setSpacing(2)
        rows = [QHBoxLayout(), QHBoxLayout()]
        for row in rows:
            row.setSpacing(20)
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
            label.setFont(ui_font(11))
            label.setStyleSheet(f"color: {color}; background: transparent;")
            label.setWordWrap(False)
            setattr(self, name, label)
            rows[row].addWidget(label, 1 if elide else 0)
        self._lbl_calib.hide()
        rows[0].addStretch()
        self._lbl_mimu = QLabel("MIMU：未连接")
        self._lbl_mimu.setWordWrap(True)
        self._lbl_mimu.setStyleSheet(f"color: {COLOR_TEXT_DIM}; background: transparent;")
        layout.addWidget(self._lbl_mimu)
        return frame

    def _make_plot(self, title: str, color: str) -> tuple[pg.PlotWidget, pg.PlotDataItem]:
        """创建一个暗色风格的 pyqtgraph 绘图组件"""
        pw = pg.PlotWidget()
        pw.setTitle(title, color=COLOR_TEXT_DIM, size="10pt")
        pw.getPlotItem().titleLabel.item.setFont(ui_font(10))
        for axis in ("left", "bottom"):
            pw.getAxis(axis).setStyle(tickFont=ui_font(9))
        pw.getAxis("left").setStyle(maxTextLevel=0, hideOverlappingLabels=True)
        pw.showGrid(x=True, y=True, alpha=0.12)
        pw.getAxis("left").setPen(pg.mkPen(COLOR_TEXT_DIM))
        pw.getAxis("bottom").setPen(pg.mkPen(COLOR_TEXT_DIM))
        pw.setBackground(COLOR_CARD)
        curve = pw.plot(pen=pg.mkPen(color, width=1.5))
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
        self._lbl_mode.setText(
            f"{t.get('mode', 'Mode')}: Multi-LED (G+R+IR)"
        )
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
            self._lbl_calib.setStyleSheet(
                f"color: {COLOR_GREEN}; font-size: 12px; font-weight: bold;"
            )
        elif "REJECTED" in text:
            self._lbl_calib.setStyleSheet(
                f"color: {COLOR_RED}; font-size: 12px; font-weight: bold;"
            )
        else:
            self._lbl_calib.setStyleSheet(
                f"color: {COLOR_ORANGE}; font-size: 12px; font-weight: bold;"
            )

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
        self._lbl_diag.setStyleSheet(f"color: {COLOR_ORANGE if snapshot.adc_error_delta else COLOR_TEXT_DIM};")
        if self._is_recording and self._status_csv_writer:
            start = self._recording_start_time or time.monotonic()
            elapsed = time.monotonic() - start
            self._status_csv_writer.writerow(status_packet_to_csv_row(status, snapshot, elapsed))
            self._status_csv_file.flush()

    def handle_connection_changed(self, connected: bool):
        self._mimu_connected = connected
        self._last_status = None
        self._mimu_status_time = None
        self._update_mimu_status()

    def _update_mimu_status(self):
        zh = self._lang == "zh"
        color = COLOR_TEXT_DIM
        if self._mimu_simulating:
            text = "MIMU：模拟数据" if zh else "MIMU: Simulated data"
        elif not self._mimu_connected:
            text = "MIMU：未连接" if zh else "MIMU: Disconnected"
        elif self._last_status is None:
            text = "MIMU：等待设备状态" if zh else "MIMU: Waiting for device status"
        else:
            text = mimu_status_text(self._last_status, self._lang)
            state = self._last_status.mimu_state
            color = {1: COLOR_GREEN, 2: COLOR_ORANGE, 3: COLOR_GREEN, 4: COLOR_RED}.get(state, COLOR_TEXT_DIM)
            if self._mimu_status_time is not None and time.monotonic() - self._mimu_status_time > 3.5:
                text = ("状态已过期，上次 " if zh else "Stale status, last ") + text
                color = COLOR_ORANGE
        self._lbl_mimu.setText(text)
        self._lbl_mimu.setStyleSheet(f"color: {color}; background: transparent;")
        self._lbl_mimu.setToolTip(text + ("\n这是初始化结果，不代表本次标定成功或持续通信健康；后台恢复使用历史零偏。"
                                         if zh else "\nInitialization result, not calibration success or continuous link health; recovery uses saved offsets."))

    def handle_raw_parse_stats(self, raw_total: int, raw_invalid: int):
        """Record PC-side Raw parser counters for the next STATUS snapshot."""
        self._quality.observe_parser_stats(raw_total, raw_invalid)

    def _update_plots(self):
        """33ms 定时刷新波形, 仅绘制最近 VISIBLE_POINTS 个点"""
        if len(self._data_Uc1) == 0:
            return

        # PPG 三通道波形 (ADU→nA 转换后显示, 裁剪至可见窗口)
        self._curve_ppg_g.setData([v * PPG_ADU_TO_NA for v in list(self._data_ppg_g)[-VISIBLE_POINTS:]])
        self._curve_ppg_r.setData([v * PPG_ADU_TO_NA for v in list(self._data_ppg_r)[-VISIBLE_POINTS:]])
        self._curve_ppg_ir.setData([v * PPG_ADU_TO_NA for v in list(self._data_ppg_ir)[-VISIBLE_POINTS:]])

        # 桥压波形
        self._curve_Ut1.setData(list(self._data_Ut1)[-VISIBLE_POINTS:])
        self._curve_Ut2.setData(list(self._data_Ut2)[-VISIBLE_POINTS:])
        self._curve_Uc1.setData(list(self._data_Uc1)[-VISIBLE_POINTS:])
        self._curve_Uc2.setData(list(self._data_Uc2)[-VISIBLE_POINTS:])

        # 加速度计波形
        self._curve_accx.setData(list(self._data_Accx)[-VISIBLE_POINTS:])
        self._curve_accy.setData(list(self._data_Accy)[-VISIBLE_POINTS:])
        self._curve_accz.setData(list(self._data_Accz)[-VISIBLE_POINTS:])

        # 陀螺仪波形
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
        dim = COLOR_TEXT_DIM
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
            plot.setTitle(title, color=dim, size="10pt")

        # ACC 三轴: 标题格式 "ACC (g)  X:值 Y:值 Z:值"
        ax = self._last_n_avg(self._data_Accx)
        ay = self._last_n_avg(self._data_Accy)
        az = self._last_n_avg(self._data_Accz)
        self._plot_acc.setTitle(
            f"{self._plot_acc._base_title}"
            f"<span style='color:{dim};font-size:9pt'>  X:{ax:.3f} Y:{ay:.3f} Z:{az:.3f}</span>",
            color=dim, size="10pt",
        )

        # GYRO 三轴: 标题格式 "GYRO (dps)  X:值 Y:值 Z:值"
        gx = self._last_n_avg(self._data_Gyrox)
        gy = self._last_n_avg(self._data_Gyroy)
        gz = self._last_n_avg(self._data_Gyroz)
        self._plot_gyro.setTitle(
            f"{self._plot_gyro._base_title}"
            f"<span style='color:{dim};font-size:9pt'>  X:{gx:.1f} Y:{gy:.1f} Z:{gz:.1f}</span>",
            color=dim, size="10pt",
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
            self._lbl_realtime_hr.setStyleSheet(
                f"color: {COLOR_GREEN}; font-size: 11pt; font-weight: 500; background: transparent;"
            )
            return

        if estimate.status == "filling":
            status = f"{t.get('hr_filling', 'Filling')} {estimate.window_seconds:.0f}s"
            color = COLOR_TEXT_DIM
        else:
            status = t.get("hr_weak", "Weak signal")
            color = COLOR_ORANGE
        self._lbl_realtime_hr.setText(
            f"{t.get('realtime_hr', 'Realtime HR')}: -- ({status}) | "
            f"{snr_text} | {calc_text}"
        )
        self._lbl_realtime_hr.setStyleSheet(
            f"color: {color}; font-size: 11pt; font-weight: 500; background: transparent;"
        )

    def _toggle_record(self, raw_path: Path) -> bool:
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
            raw_path.with_name(raw_path.stem + "_processing.json").write_text(json.dumps({
                "schema_version": 2, "sample_rate_hz": RAW_RECORD_SAMPLE_RATE_HZ,
                "raw_columns_unchanged": True, "channels": list(HF_NAMES),
                "filter": "none",
                "time_alignment": "SampleIndex / sample_rate_hz",
                "gap_policy": "missing samples saved as NaN; ValidFlag=0",
                "adc_quality": "STATUS AdcErrorCounter/AdcErrorDelta report interval-level degradation/errors; "
                               "Raw ValidFlag does not certify fresh Ut or 10-sample averaging",
                "device_adc_mode": "not encoded in Raw/STATUS; verify device startup log and firmware build manifest",
                "elapsed_clock": "monotonic"
            }, ensure_ascii=False, indent=2), encoding="utf-8")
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

    def _stop_recording(self):
        """停止录制并关闭文件"""
        self._is_recording = False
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
        self._lbl_realtime_hr.setStyleSheet(
            f"color: {COLOR_TEXT_DIM}; font-size: 11pt; font-weight: 500; background: transparent;"
        )
        self._lbl_count.setText(f"{t.get('pkt_count', 'Packets')}: 0")
        self._lbl_diag.setText(f"{t.get('diag', 'Diag')}: --")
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
            ppg_red=int(base * 0.8 + pulse * 0.6 + noise * 0.8) & 0x01FFFF,
            ppg_ir=int(base * 0.7 + pulse * 0.5 + noise * 0.7) & 0x01FFFF,
            sequence=self._sim_step & 0xFFFF,
        )
        self.handle_raw_data(pkt)
