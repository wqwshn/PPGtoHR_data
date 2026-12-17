"""Linked sensor plots and paired spectrum cards."""
import numpy as np
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout
import pyqtgraph as pg

from analysis_dsp import FREQUENCIES
from analysis_replay import band_contrast

SURFACE = "#162331"
LIGHTS = {"green": "#58dfaa", "red": "#ff8594", "ir": "#c09aff"}
HF = ("#f3b568", "#e78079")
ACC = ("#74baff", "#838ff3", "#76d6d2")
SYMBOLS = ("d", "o", "t")


class PlotCard(QFrame):
    def __init__(self, title, unit):
        super().__init__()
        self.setObjectName("chart")
        self.box = QVBoxLayout(self)
        self.box.setContentsMargins(12, 9, 12, 6)
        self.box.setSpacing(3)
        header = QHBoxLayout()
        name = QLabel(title)
        name.setObjectName("chartTitle")
        header.addWidget(name)
        header.addStretch()
        self.legend = QLabel()
        header.addWidget(self.legend)
        self.box.addLayout(header)
        self.plot = pg.PlotWidget(background=SURFACE)
        self.plot.setMinimumSize(110, 52)
        self.plot.setMenuEnabled(False)
        self.plot.hideButtons()
        self.plot.setMouseEnabled(x=False, y=False)
        self.plot.showGrid(x=True, y=True, alpha=0.13)
        for side in ("bottom", "left"):
            axis = self.plot.getAxis(side)
            axis.setPen(pg.mkPen("#435769"))
            axis.setTextPen(pg.mkPen("#adc1ce"))
            axis.enableAutoSIPrefix(False)
        self.plot.getAxis("left").setWidth(63)
        self.plot.setLabel("left", unit)
        self.box.addWidget(self.plot, 1)

    def channels(self, names, colors):
        self.legend.setText("　".join(
            f'<span style="color:{color}">● {name}</span>' for name, color in zip(names, colors)
        ))


class WaveCard(PlotCard):
    def __init__(self, title, unit, names, colors):
        super().__init__(title, unit)
        self.channels(names, colors)
        self.curves = [self.plot.plot(pen=pg.mkPen(color, width=1.4), connect="finite")
                       for color in colors]
        self.plot.setXRange(0, 8, padding=0)
        self.plot.enableAutoRange(axis="y")


class SpectrumCard(PlotCard):
    def __init__(self, title, color):
        super().__init__(title, "幅度 (a.u.)")
        self.color = color
        self.plot.setLabel("bottom", "频率 (Hz)")
        self.plot.setXRange(0.7, 4, padding=0)
        self.plot.setYRange(0, 1, padding=0)
        self.before = self.plot.plot(pen=pg.mkPen("#8496a8", width=1, style=Qt.DotLine))
        self.line = self.plot.plot(pen=pg.mkPen(color, width=2))
        self.truth = pg.InfiniteLine(angle=90, pen=pg.mkPen("#e5ef8d", width=2, style=Qt.DotLine))
        self.plot.addItem(self.truth, ignoreBounds=True)
        self.markers = [self.plot.plot(pen=None, symbol=s, symbolSize=8,
                                       symbolBrush=color, symbolPen=SURFACE) for s in SYMBOLS]
        self.references = []
        for _ in range(2):
            marker = pg.InfiniteLine(angle=90, pen=pg.mkPen("#bdcbd4", style=Qt.DashLine))
            self.plot.addItem(marker, ignoreBounds=True)
            marker.hide()
            self.references.append(marker)
        self.regions = []
        self.peak_labels = []
        labels = QHBoxLayout()
        labels.setSpacing(14)
        for _ in SYMBOLS:
            label = QLabel()
            label.setObjectName("peak")
            labels.addWidget(label)
            self.peak_labels.append(label)
        labels.addStretch()
        self.contrast = QLabel()
        self.contrast.setStyleSheet(f"color:{color};font-size:16px;font-weight:600")
        self.contrast.setToolTip("参考心率 ±10 BPM 内最大幅度 / 区外最大幅度，使用惩罚前幅度谱。")
        labels.addWidget(self.contrast)
        self.box.addLayout(labels)
        self.clear()

    def clear(self):
        self.before.clear()
        self.line.clear()
        self.truth.hide()
        for marker in self.markers:
            marker.clear()
        for item in self.references + self.regions:
            item.hide()
        for label in self.peak_labels:
            label.clear()
        self.legend.clear()
        self.contrast.clear()

    def draw(self, path, penalty, maximum, bpm=None):
        self.clear()
        amp = path.amplitudes
        data = amp * path.weights if penalty else amp
        self.line.setData(FREQUENCIES, data)
        if penalty:
            self.before.setData(FREQUENCIES, amp)
            active = path.weights < 1 - 1e-12
            edges = np.flatnonzero(np.diff(np.r_[False, active, False]))
            for index, (start, end) in enumerate(edges.reshape(-1, 2)):
                if index == len(self.regions):
                    region = pg.LinearRegionItem(movable=False, brush=(201, 144, 92, 38),
                                                 pen=pg.mkPen(None))
                    region.setZValue(-5)
                    self.plot.addItem(region, ignoreBounds=True)
                    self.regions.append(region)
                self.regions[index].setRegion((FREQUENCIES[start], FREQUENCIES[end - 1]))
                self.regions[index].show()
        notes = []
        for tag, marker, center in zip(("f", "2f"), self.references, path.centers):
            marker.setPos(center)
            marker.show()
            notes.append(f"{tag} {center:.2f}")
        self.legend.setText(f"{path.reference}　" + " · ".join(notes) + " Hz" if notes else "无参考峰")
        if bpm is not None and np.isfinite(bpm):
            self.truth.setPos(bpm / 60)
            self.truth.show()
            contrast = band_contrast(amp, bpm)
            if np.isfinite(contrast):
                self.contrast.setText(f"峰比 {contrast:+.1f} dB")
        self.plot.setYRange(0, maximum, padding=0)
        peaks = path.scored_peaks if penalty else path.raw_peaks
        for i, idx in enumerate(peaks):
            frequency = FREQUENCIES[idx]
            self.markers[i].setData([frequency], [data[idx]])
            glyph = ("◆", "●", "▼")[i]
            rank = ("主峰", "次峰", "次峰")[i]
            self.peak_labels[i].setText(
                f'<span style="color:{self.color}">{glyph} {rank}</span>　{frequency:.2f} Hz'
                f'<br><span style="color:#a8bac9">{frequency * 60:.1f} BPM</span>')
