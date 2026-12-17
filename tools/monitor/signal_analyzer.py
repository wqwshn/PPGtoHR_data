"""Standalone PPG signal analyzer. Run with --simulate for the 100 Hz demo."""
import argparse
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QHBoxLayout, QLabel, QListView, QMainWindow,
    QPushButton, QSplitter, QVBoxLayout, QWidget,
)
import pyqtgraph as pg

from analysis_dsp import SAMPLE_RATE, WINDOW, analyze_window
from analysis_plots import ACC, HF, LIGHTS, SpectrumCard, WaveCard
from analysis_stream import AnalysisStream, simulation_packet
from analysis_replay import REPLAYS, Recording
from dashboard import DARK_QSS
from port_selector import SerialPortComboBox
from serial_reader import SerialReader


class AnalyzerWindow(QMainWindow):
    def __init__(self, simulate=False, replay=None):
        super().__init__()
        self.setWindowTitle("PPG 实时频谱分析")
        self.resize(1380, 850)
        self.setMinimumSize(970, 650)
        self.setFont(QFont("Microsoft YaHei UI", 10))
        self.setStyleSheet(DARK_QSS + """
            QFrame#chart {background:#162331; border:1px solid #2a4052; border-radius:9px;}
            QLabel {background:transparent;}
            QLabel#title {font-size:22px; font-weight:600; color:#e9f3f8;}
            QLabel#section {font-size:17px; font-weight:600;}
            QLabel#chartTitle {font-size:14px; font-weight:600;}
            QLabel#status,QLabel#peak {color:#a8bac9; font-size:12px;}
            QComboBox {min-width:38px; padding:5px 10px;}
            QSplitter::handle {background:#233747;}
            QCheckBox {spacing:6px;}
        """)
        self.reader = None
        self.sim_origin = None
        self.sim_count = 0
        self.recording = None
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="ppg-analysis")
        self.future = None
        self.pending_window = None
        self.spectra = None
        self.previous = (None, None)
        self.end_index = None
        self.stream = AnalysisStream()
        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        layout.setContentsMargins(18, 12, 18, 10)
        layout.setSpacing(8)
        head = QHBoxLayout()
        title = QLabel("PPG 实时频谱分析")
        title.setObjectName("title")
        head.addWidget(title)
        head.addStretch()
        self.link = QLabel("未连接")
        head.addWidget(self.link)
        layout.addLayout(head)

        bar = QHBoxLayout()
        self.source = QComboBox()
        self.source.setView(QListView())
        for label, key in (("有线串口", "wired"), ("HJ-380 蓝牙", "ble"), ("模拟信号", "sim")):
            self.source.addItem(label, key)
        for key, label in REPLAYS.items():
            self.source.addItem("实测回放 · " + label, key)
        bar.addWidget(self.source)
        self.ports = SerialPortComboBox()
        self.ports.setMinimumWidth(120)
        self.ports.refresh_ports()
        bar.addWidget(self.ports)
        self.refresh = QPushButton("刷新")
        self.refresh.clicked.connect(lambda: self.ports.refresh_ports())
        bar.addWidget(self.refresh)
        self.connect_button = QPushButton("连接")
        self.connect_button.clicked.connect(self.toggle_source)
        bar.addWidget(self.connect_button)
        bar.addSpacing(20)
        bar.addWidget(QLabel("PPG 光路"))
        self.light = QComboBox()
        self.light.setView(QListView())
        for label, key in (("绿光", "green"), ("红光", "red"), ("红外", "ir")):
            self.light.addItem(label, key)
        bar.addWidget(self.light)
        bar.addStretch()
        self.penalty = QCheckBox("频谱惩罚")
        bar.addWidget(self.penalty)
        layout.addLayout(bar)
        split = QSplitter(Qt.Horizontal)
        split.setChildrenCollapsible(False)
        split.setHandleWidth(5)
        layout.addWidget(split, 1)
        left = self._column(split, "传感器波形")
        self.wave_mode = QComboBox()
        self.wave_mode.setView(QListView())
        self.wave_mode.addItems(["带通后", "原始"])
        left.itemAt(0).layout().addWidget(self.wave_mode)
        self.waves = [
            WaveCard("PPG 光电信号", "nA", ("绿光",), (LIGHTS["green"],)),
            WaveCard("HF 界面传感器信号", "mV", ("通道 1 · Ut1", "通道 2 · Ut2"), HF),
            WaveCard("ACC 加速度计信号", "g", ("X 轴", "Y 轴", "Z 轴"), ACC),
        ]
        for i, wave in enumerate(self.waves):
            left.addWidget(wave, 1)
            if i:
                wave.plot.setXLink(self.waves[0].plot)
        self.waves[-1].plot.setLabel("bottom", "设备时间 (s)")
        right = self._column(split, "自适应滤波对比")
        self.spectrum_key = QLabel("滤后幅度谱")
        self.spectrum_key.setObjectName("status")
        right.itemAt(0).layout().addWidget(self.spectrum_key)
        self.cards = [SpectrumCard("HF 参考 · 滤后 PPG", HF[0]), SpectrumCard("ACC 参考 · 滤后 PPG", ACC[0])]
        for card in self.cards:
            right.addWidget(card, 1)
        split.setSizes([740, 610])
        self.status = QLabel()
        self.status.setObjectName("status")
        layout.addWidget(self.status)
        self.source.currentIndexChanged.connect(self._source_controls)
        self.light.currentIndexChanged.connect(self._change_light)
        self.penalty.toggled.connect(self._draw_spectra)
        self.wave_mode.currentIndexChanged.connect(self._draw_waves)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self._tick)
        self.timer.start(33)
        self._source_controls()
        self._clear_spectra()
        if simulate or replay:
            self.source.setCurrentIndex(self.source.findData(replay or "sim"))
            self.toggle_source()

    def _column(self, splitter, name):
        panel = QWidget()
        box = QVBoxLayout(panel)
        box.setContentsMargins(3, 6, 3, 0)
        box.setSpacing(6)
        header = QHBoxLayout()
        header.setContentsMargins(0, 0, 0, 0)
        title = QLabel(name)
        title.setObjectName("section")
        title.setMinimumHeight(34)
        header.addWidget(title)
        header.addStretch()
        box.addLayout(header)
        splitter.addWidget(panel)
        return box

    def _source_controls(self):
        active = self.sim_origin is not None or self.reader is not None
        replay = self.source.currentData() in REPLAYS
        sim = self.source.currentData() == "sim" or replay
        self.source.setEnabled(not active)
        self.ports.setVisible(not sim)
        self.refresh.setVisible(not sim)
        self.ports.setEnabled(not active)
        self.refresh.setEnabled(not active)
        self.connect_button.setText(("停止模拟" if sim else "断开") if active else
                                    ("开始模拟" if sim else "连接"))
        if replay:
            self.connect_button.setText("停止回放" if active else "开始回放")

    def toggle_source(self):
        if self.reader is not None or self.sim_origin is not None:
            self._stop_source()
            return
        self._reset()
        mode = self.source.currentData()
        self.recording = Recording(mode) if mode in REPLAYS else None
        if mode == "sim" or self.recording is not None:
            self.sim_origin = time.perf_counter()
            self.sim_count = 0
            self.link.setText(("实测回放 · " + REPLAYS[mode] if self.recording else "模拟中") + "  ·  100 Hz")
        elif self.ports.currentData():
            self.reader = SerialReader(self.ports.currentData(), bind_mac=mode == "ble", parent=self)
            self.reader.raw_packet_received.connect(self._receive)
            self.reader.error_occurred.connect(self._reader_error)
            self.reader.connection_changed.connect(self._connection)
            self.reader.finished.connect(self._reader_finished)
            self.reader.finished.connect(self.reader.deleteLater)
            self.link.setText("正在连接")
            self.reader.start()
        else:
            self.link.setText("请选择可用串口")
        self._source_controls()

    def _receive(self, packet):
        if self.sender() is self.reader:
            self.stream.append(packet)

    def _reader_error(self, message):
        if self.sender() is self.reader:
            self.link.setText(message)

    def _connection(self, connected):
        if self.sender() is self.reader and connected:
            self.link.setText(f"{self.ports.currentData()}  ·  已连接")

    def _reader_finished(self):
        if self.sender() is self.reader:
            self.reader = None
            if self.link.text().endswith("已连接"):
                self.link.setText("已断开")
            self._reset()
            self._source_controls()

    def _stop_source(self):
        reader, self.reader = self.reader, None
        if reader is not None:
            reader.stop()
        self.sim_origin = None
        self.link.setText("未连接")
        self._reset()
        self._source_controls()

    def _change_light(self):
        color = LIGHTS[self.light.currentData()]
        self.waves[0].curves[0].setPen(pg.mkPen(color, width=1.4))
        self.waves[0].channels((self.light.currentText(),), (color,))
        # Keep the device time origin when the selected PPG input changes.
        self.stream.channel = self.light.currentData()
        self.stream.restart_segment()
        self.stream.display.clear()
        self._clear_spectra()
        self._draw_waves()

    def _reset(self):
        self.stream = AnalysisStream(self.light.currentData())
        self._clear_spectra()
        self._draw_waves()

    def _clear_spectra(self):
        self.spectra = None
        self.end_index = None
        self.previous = (None, None)
        self.pending_window = None
        self.segment = (self.stream, self.stream.generation)
        for card in self.cards:
            card.clear()
        self._draw_spectra()
        self.status.setText("等待 8 秒连续样本")

    def _tick(self):
        if self.sim_origin is not None:
            target = int((time.perf_counter() - self.sim_origin) * SAMPLE_RATE)
            if self.recording:
                target = min(target, len(self.recording.samples))
            while self.sim_count < target:
                packet = self.recording.packet(self.sim_count) if self.recording else simulation_packet(self.sim_count)
                self.stream.append(packet)
                self.sim_count += 1
            if self.recording and target == len(self.recording.samples):
                self.sim_origin = None
                self.link.setText("回放结束 · " + REPLAYS[self.source.currentData()])
                self._source_controls()
        if self.segment != (self.stream, self.stream.generation):
            self._clear_spectra()
        if self.stream.pending:
            new_window = self.stream.flush()
            if new_window is not None:
                self.pending_window = new_window
            self._draw_waves()
            if self.spectra is None:
                seconds = min(WINDOW, self.stream.contiguous) / SAMPLE_RATE
                self.status.setText(f"频谱攒窗　{seconds:.1f} / 8.0 s")
        if self.future is not None and self.future.done():
            completed, self.future = self.future, None
            if self.job_segment == self.segment:
                try:
                    self.spectra = completed.result()
                except Exception as exc:
                    self.status.setText(f"频谱计算失败：{exc}")
                else:
                    self.end_index = self.job_end
                    self.previous = tuple(path.prediction for path in self.spectra)
                    self._draw_spectra()
        if self.future is None and self.pending_window is not None:
            self.job_end, samples = self.pending_window
            self.pending_window = None
            self.job_segment = self.segment
            self.future = self.executor.submit(analyze_window, samples, self.previous)

    def _draw_waves(self):
        if not self.stream.display:
            for wave in self.waves:
                for curve in wave.curves:
                    curve.clear()
            self.waves[0].plot.setXRange(0, 8, padding=0)
            return
        rows = np.asarray(self.stream.display)
        x = rows[:, 0]
        col = 1 if self.wave_mode.currentIndex() == 1 else 7
        for wave in self.waves:
            for curve in wave.curves:
                curve.setData(x, rows[:, col], connect="finite")
                col += 1
        end = max(8, x[-1])
        self.waves[0].plot.setXRange(end - 8, end, padding=0)

    def _draw_spectra(self):
        enabled = self.penalty.isChecked()
        self.spectrum_key.setText("实线  评分谱　·　点线  惩罚前" if enabled else "滤后幅度谱")
        if self.spectra is not None:
            maximum = max(float(p.amplitudes.max()) for p in self.spectra)
            bpm = self.recording.reference(self.end_index) if self.recording else None
            if bpm is not None and np.isfinite(bpm):
                self.spectrum_key.setText(self.spectrum_key.text() + f'　<span style="color:#e5ef8d">┊ 参考心率 {bpm:.0f} BPM</span>')
            for card, path in zip(self.cards, self.spectra):
                card.draw(path, enabled, maximum * 1.12 if maximum else 1, bpm)
            end = (self.end_index + 1) / SAMPLE_RATE
            self.status.setText(f"频谱窗口　{end - 8:.2f} – {end:.2f} s　　·　　每秒更新"
                                f"　　·　　缺样 {self.stream.quality.missing_count}")

    def closeEvent(self, event):
        self.timer.stop()
        self._stop_source()
        self.executor.shutdown(wait=True, cancel_futures=True)
        event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--simulate", action="store_true")
    source.add_argument("--replay", choices=REPLAYS)
    args = parser.parse_args()
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    app = QApplication(sys.argv[:1])
    win = AnalyzerWindow(simulate=args.simulate, replay=args.replay)
    win.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
