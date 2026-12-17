"""
多模态生理与运动信号实时监测上位机 (项目汇报展示版 · 方案 B 暖玉康养)

面向项目方汇报与大屏实时演示的轻量化上位机：
  - 低饱和「暖玉康养」生命健康浅色风格，左侧体征总览栏 + 右侧非对称双栏多模态画幅：
      * 左栏 (100% 高度)：多光谱 PPG 光学信号 (绿光 / 红光 / 红外光三路独立画幅，自适应纵轴)
      * 右栏上 (60% 高度)：双路界面热式传感器 (HF1 远手端 上 / HF2 近手侧 下，保留真实电压 mV，
        10 Hz 后台实时去噪，独立自适应纵轴且最小跨度支持 10 / 15 / 20 mV 可选)
      * 右栏下 (40% 高度)：MIMU 惯性传感器 · ACC (三轴加速度，严格固定纵轴量程)
  - 光学 / 热式界面 / MIMU 惯性三组信号标题旁均配备专属矢量功能标识，直观体现传感机理
  - 中文统一宋体 (SimSun)，英文、数字与单位统一 Arial；字号与窗口按当前屏幕尺寸自适应
  - 有机融入清华大学 MEMS LAB 课题组视觉标识
  - 默认进入「实时采集」页面：支持蓝牙 HJ-380 / 有线串口实时接收与标准 20 列 CSV 录制；
    亦可一键切至「数据回放」模式，自动挂载刚录制的 CSV 或历史实测数据回放
  - 60 FPS 精准定时器 + 零拷贝 NumPy 视窗切片 + 5 Hz 指标解耦刷新，保证实时曲线丝滑流畅

用法:
  python presentation_monitor.py                  # 默认进入实时采集模式
  python presentation_monitor.py --mode replay    # 启动直接进入数据回放模式
  python presentation_monitor.py --npz wanju1     # 回放内置三波长 PPG 实测数据
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Optional

import numpy as np
from PyQt5.QtCore import Qt, QTimer, QRectF, QPointF
from PyQt5.QtGui import QColor, QFont, QKeySequence, QPainter, QPainterPath, QPen, QPixmap
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QComboBox, QFileDialog, QFrame,
    QHBoxLayout, QLabel, QListView, QMainWindow, QPushButton, QShortcut,
    QSlider, QStackedWidget, QVBoxLayout, QWidget,
)
import pyqtgraph as pg

from analysis_replay import REPLAYS as NPZ_REPLAYS, Recording as NpzRecording
from port_selector import SerialPortComboBox
from protocol import RawDataPacket
from raw_data_panel import PPG_ADU_TO_NA, TIMELINE_CSV_HEADER
from realtime_hr import estimate_green_fft_hr
from serial_reader import SerialReader


# ── 低饱和生命健康配色常量 (方案 B · 暖玉康养) ──────────────────
BG_CANVAS = "#F2EFE9"
BG_SIDEBAR = "#F9F7F2"
BG_SURFACE = "#FCFBF8"
BG_PLOT = "#F8F6F1"
BG_CONTROL = "#F5F2EC"
BG_CONTROL_HOVER = "#EAE5DC"

BORDER_SUBTLE = "#DFDBD2"
BORDER_CONTROL = "#CEC8BC"
BORDER_PLOT = "#E5E0D7"

TEXT_PRIMARY = "#2B2A27"
TEXT_SECONDARY = "#5E5B53"
TEXT_MUTED = "#827D73"

ACCENT_PRIMARY = "#5A7860"        # 橄榄苔绿
ACCENT_PRIMARY_HOVER = "#4A654F"
ACCENT_SOFT_BG = "#EDF3EE"
ACCENT_SOFT_BORDER = "#C1D1C3"
ACCENT_SOFT_TEXT = "#45614B"

ACCENT_DANGER = "#A65B5B"         # 低饱和陶土红
ACCENT_DANGER_HOVER = "#8F4B4B"

STATE_REST_BG = "#EDF3EE"
STATE_REST_BORDER = "#B5CAB8"
STATE_REST_TEXT = "#415D47"
STATE_REST_DOT = "#5A7860"

STATE_MOTION_BG = "#FBF0EC"
STATE_MOTION_BORDER = "#DFB6AA"
STATE_MOTION_TEXT = "#965143"
STATE_MOTION_DOT = "#B06252"

# 低饱和生命健康曲线色板
COLOR_PPG_GREEN = "#507858"                        # 绿光 PPG: 苔藓绿
COLOR_PPG_RED = "#B0605E"                          # 红光 PPG: 枯玫瑰红
COLOR_PPG_IR = "#7D5D7E"                           # 红外 PPG: 烟霞深紫
COLOR_UT1 = "#B3704D"                              # HF1 远手端: 赤陶棕
COLOR_UT2 = "#9B6673"                              # HF2 近手侧: 灰玫瑰
COLOR_ACC = ("#56798A", "#826E84", "#578474")      # ACC X/Y/Z: 青石蓝 / 烟紫 / 松石绿

AXIS_PEN_COLOR = "#ADA69A"
AXIS_TEXT_COLOR = "#47443E"
ZERO_LINE_COLOR = "#B0A99D"

SAMPLE_RATE_HZ = 100.0
WINDOW_SECONDS = 6.0        # 聚焦 6 秒视窗，放大纵向幅值变化表现力
BUFFER_CAPACITY = 1200      # 12 秒 NumPy 滚动缓冲
VISIBLE_SLICE_SAMPLES = int(WINDOW_SECONDS * SAMPLE_RATE_HZ) + 20
BASELINE_LOCK_SAMPLES = 25  # 锁定初始 PPG 直流参考点所需有效样本数 (0.25 s)
RENDER_INTERVAL_MS = 16     # ~62.5 FPS 精准渲染周期

PROJECT_ROOT = Path(__file__).resolve().parents[2]
LOGO_ASSET_PATH = Path(__file__).resolve().parent / "assets" / "tsinghua_mems_lab_logo.png"
RECORDINGS_DIR = PROJECT_ROOT / "recordings" / "presentation"
DEFAULT_CSV_PATH = (
    PROJECT_ROOT
    / "recordings"
    / "20261120-模式识别实验"
    / "pattern_recognition"
    / "1120-LYX"
    / "HG3_LYX_1120.csv"
)
SIBLING_DEMOS = (
    ("HG3_LYX_1120.csv", "实测回放 · 握力 HG3"),
    ("RST1_LYX_1120.csv", "实测回放 · 静息对照 RST1"),
    ("RUN1_LYX_1120.csv", "实测回放 · 跑步对照 RUN1"),
)

# 双路界面传感器自适应纵轴可选最小跨度 (mV)
HF_MIN_SPANS: tuple[float, ...] = (10.0, 15.0, 20.0)

# MIMU ACC 固定纵轴量程预设 (y_min, y_max) —— 严格禁用 Y 轴自适应缩放
ACC_SCALES: tuple[tuple[float, float], ...] = (
    (-2.5, 2.5),
    (-4.0, 4.0),
)


def install_typography() -> None:
    """注册全局字体回退：英文/数字优先 Arial，中文统一回退宋体 (SimSun)。"""
    QFont.insertSubstitutions("Arial", ["SimSun", "宋体"])


def compute_ui_scale() -> float:
    """根据当前主屏幕可用高度返回排版缩放系数，基准为 1080p (可用高度 1032px)。"""
    screen = QApplication.primaryScreen()
    if screen is None:
        return 1.0
    avail_h = screen.availableGeometry().height()
    if avail_h <= 0:
        return 1.0
    return max(0.84, min(1.22, avail_h / 1032.0))


def mix_font(size_pt: float, weight: int = QFont.Normal, scale: float = 1.0) -> QFont:
    """中文字体为宋体，英文字体与数字为 Arial。"""
    pt = max(9.5, round(size_pt * scale * 2.0) / 2.0)
    font = QFont("Arial")
    font.setPointSizeF(pt)
    font.setWeight(weight)
    font.setFamilies(["Arial", "SimSun", "宋体"])
    font.setStyleStrategy(QFont.PreferAntialias)
    return font


def _fmt_num(val: float) -> str:
    return f"{val:.1f}" if val % 1 else f"{int(val)}"


def format_scale_label(y_min: float, y_max: float, unit: str) -> str:
    if math.isclose(-y_min, y_max, rel_tol=1e-6, abs_tol=1e-6):
        return f"±{_fmt_num(y_max)} {unit}"
    hi = f"+{_fmt_num(y_max)}" if y_max > 0 else _fmt_num(y_max)
    return f"{_fmt_num(y_min)} ~ {hi} {unit}"


def _parse_float(value: Optional[str]) -> float:
    if value is None:
        return math.nan
    s = value.strip()
    if not s or s.lower() == "nan":
        return math.nan
    try:
        return float(s)
    except ValueError:
        return math.nan


class RealtimeInterfaceDenoiser:
    """
    面向双路界面传感器 (HF1 远手端 / HF2 近手侧) 的因果实时后台去噪滤波器：
      1. 因果滑窗中值滤波 (默认 5 点 = 50 ms @ 100Hz)：抑制 1–2 点宽脉冲尖峰，无振铃且不拉偏直流电压
      2. 二阶 Butterworth 低通 IIR (fc = 10.0 Hz @ 100Hz)：平滑高频底噪，保留真实运动响应细节
      3. 首样本稳态初始化：直接锁定到实际工作电压 (如 1458 mV / 2400 mV)，零启动瞬态冲击
    """

    def __init__(self, fs: float = SAMPLE_RATE_HZ, cutoff_hz: float = 10.0, median_window: int = 5) -> None:
        self._fs = fs
        self._cutoff_hz = cutoff_hz
        self._median_window = max(1, int(median_window))
        self._med_buf: deque[float] = deque(maxlen=self._median_window)

        k = math.tan(math.pi * cutoff_hz / fs)
        k2 = k * k
        sqrt2_k = math.sqrt(2.0) * k
        norm = 1.0 / (1.0 + sqrt2_k + k2)
        self._b0 = k2 * norm
        self._b1 = 2.0 * self._b0
        self._b2 = self._b0
        self._a1 = 2.0 * (k2 - 1.0) * norm
        self._a2 = (1.0 - sqrt2_k + k2) * norm

        self._z1 = 0.0
        self._z2 = 0.0
        self._initialized = False

    def reset(self) -> None:
        self._med_buf.clear()
        self._z1 = 0.0
        self._z2 = 0.0
        self._initialized = False

    def process(self, sample: float) -> float:
        if not math.isfinite(sample):
            self.reset()
            return math.nan

        self._med_buf.append(sample)
        ordered = sorted(self._med_buf)
        n = len(ordered)
        mid = ordered[n // 2] if (n % 2 == 1) else 0.5 * (ordered[n // 2 - 1] + ordered[n // 2])

        if not self._initialized:
            self._z1 = mid * (1.0 - self._b0)
            self._z2 = mid * (self._b2 - self._a2)
            self._initialized = True
            return mid

        y = self._b0 * mid + self._z1
        self._z1 = self._b1 * mid - self._a1 * y + self._z2
        self._z2 = self._b2 * mid - self._a2 * y
        return y


class FastSignalBuffers:
    """预分配 NumPy 滑动缓冲区，60 FPS 渲染时零 Python 循环、零拷贝视窗切片。"""

    def __init__(self, capacity: int = BUFFER_CAPACITY) -> None:
        self.capacity = capacity
        self.size = 0
        self.t = np.empty(capacity, dtype=np.float64)
        self.ppg_g_raw = np.empty(capacity, dtype=np.float64)
        self.ppg_g_na = np.empty(capacity, dtype=np.float64)
        self.ppg_r_na = np.empty(capacity, dtype=np.float64)
        self.ppg_ir_na = np.empty(capacity, dtype=np.float64)
        self.ut1_filt = np.empty(capacity, dtype=np.float64)
        self.ut2_filt = np.empty(capacity, dtype=np.float64)
        self.acc_x = np.empty(capacity, dtype=np.float64)
        self.acc_y = np.empty(capacity, dtype=np.float64)
        self.acc_z = np.empty(capacity, dtype=np.float64)
        self._all = (
            self.t, self.ppg_g_raw, self.ppg_g_na, self.ppg_r_na, self.ppg_ir_na,
            self.ut1_filt, self.ut2_filt,
            self.acc_x, self.acc_y, self.acc_z,
        )

    def clear(self) -> None:
        self.size = 0

    def append(
        self,
        t: float,
        ppg_g_raw: float,
        ppg_g_na: float,
        ppg_r_na: float,
        ppg_ir_na: float,
        ut1_f: float,
        ut2_f: float,
        ax: float,
        ay: float,
        az: float,
    ) -> None:
        if self.size < self.capacity:
            idx = self.size
            self.size += 1
        else:
            for arr in self._all:
                arr[:-1] = arr[1:]
            idx = self.capacity - 1
        self.t[idx] = t
        self.ppg_g_raw[idx] = ppg_g_raw
        self.ppg_g_na[idx] = ppg_g_na
        self.ppg_r_na[idx] = ppg_r_na
        self.ppg_ir_na[idx] = ppg_ir_na
        self.ut1_filt[idx] = ut1_f
        self.ut2_filt[idx] = ut2_f
        self.acc_x[idx] = ax
        self.acc_y[idx] = ay
        self.acc_z[idx] = az

    def tail_slice(self, count: int) -> slice:
        start = max(0, self.size - count)
        return slice(start, self.size)


class CsvLiveRecorder:
    """标准 20 列原始 CSV 录制器，直接写入原始传感器值以便后续回放与离线分析。"""

    def __init__(self, output_dir: Path = RECORDINGS_DIR) -> None:
        self._output_dir = Path(output_dir)
        self._file = None
        self._writer = None
        self._path: Optional[Path] = None
        self._sample_index = 0

    @property
    def is_recording(self) -> bool:
        return self._file is not None

    @property
    def current_path(self) -> Optional[Path]:
        return self._path

    @property
    def sample_count(self) -> int:
        return self._sample_index

    @property
    def elapsed_s(self) -> float:
        return self._sample_index / SAMPLE_RATE_HZ

    def start(self, path: Optional[Path] = None) -> Path:
        if self._file is not None:
            return self._path  # type: ignore[return-value]
        if path is None:
            self._output_dir.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            path = self._output_dir / f"demo_{stamp}.csv"
            suffix = 1
            while path.exists():
                path = self._output_dir / f"demo_{stamp}_{suffix}.csv"
                suffix += 1
        else:
            path = Path(path)
            path.parent.mkdir(parents=True, exist_ok=True)

        self._file = path.open("w", newline="", encoding="utf-8-sig")
        self._writer = csv.writer(self._file)
        self._writer.writerow(TIMELINE_CSV_HEADER)
        self._path = path
        self._sample_index = 0
        return path

    def write_packet(self, pkt: RawDataPacket) -> None:
        if self._writer is None:
            return
        t_s = round(self._sample_index / SAMPLE_RATE_HZ, 3)
        self._writer.writerow([
            t_s,
            self._sample_index,
            pkt.sequence,
            1, 0, 0, 0,
            round(pkt.Uc1, 5),
            round(pkt.Uc2, 5),
            round(pkt.Ut1, 5),
            round(pkt.Ut2, 5),
            round(pkt.acc_x, 5),
            round(pkt.acc_y, 5),
            round(pkt.acc_z, 5),
            round(pkt.gyro_x, 3),
            round(pkt.gyro_y, 3),
            round(pkt.gyro_z, 3),
            pkt.ppg_green,
            pkt.ppg_red,
            pkt.ppg_ir,
        ])
        self._sample_index += 1
        if self._sample_index % 100 == 0 and self._file is not None:
            self._file.flush()

    def stop(self) -> Optional[Path]:
        if self._file is None:
            return None
        saved = self._path
        try:
            self._file.flush()
            self._file.close()
        finally:
            self._file = None
            self._writer = None
            self._path = None
        return saved


@dataclass(frozen=True)
class ReplayFrame:
    """单帧多模态传感器数据，保留 NaN 缺样断点。"""
    t: float
    ut1: float
    ut2: float
    acc_x: float
    acc_y: float
    acc_z: float
    ppg_green: float
    ppg_red: float = 0.0
    ppg_ir: float = 0.0


class CsvReplaySource:
    """读取项目标准原始采集 CSV，支持 100Hz 精确时间轴回放与定位。"""

    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self.name = self.path.name
        self.frames: list[ReplayFrame] = []
        self._load()

    def _load(self) -> None:
        with self.path.open("r", encoding="utf-8-sig", newline="") as f:
            reader = csv.DictReader(f)
            if not reader.fieldnames:
                raise ValueError(f"CSV 文件为空或缺少表头: {self.path}")
            for idx, row in enumerate(reader):
                t = _parse_float(row.get("Time(s)"))
                if not math.isfinite(t):
                    t = idx / SAMPLE_RATE_HZ
                self.frames.append(
                    ReplayFrame(
                        t=t,
                        ut1=_parse_float(row.get("Ut1(mV)")),
                        ut2=_parse_float(row.get("Ut2(mV)")),
                        acc_x=_parse_float(row.get("AccX(g)")),
                        acc_y=_parse_float(row.get("AccY(g)")),
                        acc_z=_parse_float(row.get("AccZ(g)")),
                        ppg_green=_parse_float(row.get("PPG_Green")),
                        ppg_red=_parse_float(row.get("PPG_Red")),
                        ppg_ir=_parse_float(row.get("PPG_IR")),
                    )
                )
        if not self.frames:
            raise ValueError(f"CSV 文件没有有效数据行: {self.path}")

    @property
    def total_samples(self) -> int:
        return len(self.frames)

    @property
    def duration_s(self) -> float:
        return max(self.frames[-1].t - self.frames[0].t, (len(self.frames) - 1) / SAMPLE_RATE_HZ)

    @property
    def has_ppg(self) -> bool:
        return any(
            (math.isfinite(fr.ppg_green) and fr.ppg_green != 0.0)
            or (math.isfinite(fr.ppg_red) and fr.ppg_red != 0.0)
            or (math.isfinite(fr.ppg_ir) and fr.ppg_ir != 0.0)
            for fr in self.frames
        )

    def frame(self, index: int) -> ReplayFrame:
        return self.frames[index]


class NpzReplaySource:
    """适配内置 demo_data/*.npz 三波长 PPG + 双路界面 + ACC 实测回放数据。"""

    def __init__(self, key: str, label: str) -> None:
        rec = NpzRecording(key)
        self.name = f"{label}.npz"
        samples = rec.samples
        self.frames = [
            ReplayFrame(
                t=i / SAMPLE_RATE_HZ,
                ut1=float(samples[i, 0]),
                ut2=float(samples[i, 1]),
                acc_x=float(samples[i, 2]),
                acc_y=float(samples[i, 3]),
                acc_z=float(samples[i, 4]),
                ppg_green=float(samples[i, 5]),
                ppg_red=float(samples[i, 6]),
                ppg_ir=float(samples[i, 7]),
            )
            for i in range(len(samples))
        ]

    @property
    def total_samples(self) -> int:
        return len(self.frames)

    @property
    def duration_s(self) -> float:
        return (len(self.frames) - 1) / SAMPLE_RATE_HZ

    @property
    def has_ppg(self) -> bool:
        return True

    def frame(self, index: int) -> ReplayFrame:
        return self.frames[index]


class SensorIconWidget(QWidget):
    """
    传感器功能矢量小图标：
      - "optical"：三波长 LED 光束 + 脉搏波形 (光学 PPG 传感器)
      - "thermal"：皮肤界面基板 + 上升热流波纹 (界面热式传感器)
      - "mimu"：三维 X/Y/Z 惯性坐标轴 + 姿态弧线 (MIMU 惯性传感器)
    """

    def __init__(self, kind: str, scale: float = 1.0, parent=None) -> None:
        super().__init__(parent)
        self._kind = kind
        sz = int(round(44 * scale))
        self.setFixedSize(sz, sz)
        self.setStyleSheet("background: transparent; border: none;")

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w = float(self.width())
        h = float(self.height())
        s = min(w, h) / 30.0  # 以 30×30 逻辑坐标系精确绘制

        if self._kind == "optical":
            bg, border = QColor("#EDF3EE"), QColor("#BFD1C2")
        elif self._kind == "thermal":
            bg, border = QColor("#FBF1EA"), QColor("#DFC1AE")
        else:
            bg, border = QColor("#EDF3F6"), QColor("#BCCFD9")

        p.setPen(QPen(border, 1.15 * s))
        p.setBrush(bg)
        p.drawRoundedRect(QRectF(1.0 * s, 1.0 * s, 28.0 * s, 28.0 * s), 7.5 * s, 7.5 * s)

        if self._kind == "optical":
            self._paint_optical(p, s)
        elif self._kind == "thermal":
            self._paint_thermal(p, s)
        else:
            self._paint_mimu(p, s)

    @staticmethod
    def _paint_optical(p: QPainter, s: float) -> None:
        # 顶部三波长 LED 发光点 (绿 / 红 / 红外)
        dots = (
            (10.0, 7.5, COLOR_PPG_GREEN),
            (15.0, 6.2, COLOR_PPG_RED),
            (20.0, 7.5, COLOR_PPG_IR),
        )
        p.setPen(Qt.NoPen)
        for cx, cy, col in dots:
            p.setBrush(QColor(col))
            p.drawEllipse(QPointF(cx * s, cy * s), 1.9 * s, 1.9 * s)

        # 向下照射的柔和光束射线
        ray_pen = QPen(QColor("#6E9476"), 1.15 * s, Qt.SolidLine, Qt.RoundCap)
        p.setPen(ray_pen)
        p.drawLine(QPointF(10.0 * s, 10.6 * s), QPointF(8.8 * s, 13.4 * s))
        p.drawLine(QPointF(15.0 * s, 9.6 * s), QPointF(15.0 * s, 12.8 * s))
        p.drawLine(QPointF(20.0 * s, 10.6 * s), QPointF(21.2 * s, 13.4 * s))

        # 底部脉搏 PPG 波形
        pulse = QPainterPath()
        pts = [
            (4.5, 20.8), (8.6, 20.8), (11.2, 15.2), (13.9, 24.4),
            (16.7, 17.6), (19.2, 20.8), (25.5, 20.8),
        ]
        pulse.moveTo(pts[0][0] * s, pts[0][1] * s)
        for x, y in pts[1:]:
            pulse.lineTo(x * s, y * s)
        p.setPen(QPen(QColor(COLOR_PPG_GREEN), 2.05 * s, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.setBrush(Qt.NoBrush)
        p.drawPath(pulse)

    @staticmethod
    def _paint_thermal(p: QPainter, s: float) -> None:
        # 上方三条上升热流正弦波纹
        wave_pen = QPen(QColor(COLOR_UT1), 1.85 * s, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        p.setPen(wave_pen)
        p.setBrush(Qt.NoBrush)
        for bx in (9.5, 15.0, 20.5):
            path = QPainterPath()
            path.moveTo(bx * s, 18.6 * s)
            path.cubicTo(
                (bx - 2.3) * s, 15.2 * s,
                (bx + 2.3) * s, 12.2 * s,
                bx * s, 8.6 * s,
            )
            p.drawPath(path)

        # 底部柔性皮肤界面感知贴片层
        p.setPen(QPen(QColor("#995C3C"), 2.2 * s, Qt.SolidLine, Qt.RoundCap))
        p.drawLine(QPointF(5.5 * s, 22.4 * s), QPointF(24.5 * s, 22.4 * s))

        # 贴片下方微弱双点热敏触点 (象征 HF1 / HF2 双通道)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(COLOR_UT1))
        p.drawEllipse(QPointF(11.0 * s, 25.0 * s), 1.5 * s, 1.5 * s)
        p.setBrush(QColor(COLOR_UT2))
        p.drawEllipse(QPointF(19.0 * s, 25.0 * s), 1.5 * s, 1.5 * s)

    @staticmethod
    def _paint_mimu(p: QPainter, s: float) -> None:
        ox, oy = 15.0, 16.0

        # 柔和惯性旋转轨道虚弧
        arc_pen = QPen(QColor("#9AB3C0"), 1.2 * s, Qt.DashLine, Qt.RoundCap)
        p.setPen(arc_pen)
        p.setBrush(Qt.NoBrush)
        p.drawArc(QRectF(5.8 * s, 10.8 * s, 18.4 * s, 10.4 * s), 20 * 16, 140 * 16)

        # Z 轴 (向上)
        z_pen = QPen(QColor(COLOR_ACC[2]), 1.95 * s, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        p.setPen(z_pen)
        p.drawLine(QPointF(ox * s, oy * s), QPointF(15.0 * s, 5.8 * s))
        p.drawLine(QPointF(15.0 * s, 5.8 * s), QPointF(12.6 * s, 8.4 * s))
        p.drawLine(QPointF(15.0 * s, 5.8 * s), QPointF(17.4 * s, 8.4 * s))

        # X 轴 (左下)
        x_pen = QPen(QColor(COLOR_ACC[0]), 1.95 * s, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        p.setPen(x_pen)
        p.drawLine(QPointF(ox * s, oy * s), QPointF(6.8 * s, 21.6 * s))
        p.drawLine(QPointF(6.8 * s, 21.6 * s), QPointF(9.9 * s, 21.8 * s))
        p.drawLine(QPointF(6.8 * s, 21.6 * s), QPointF(8.0 * s, 18.8 * s))

        # Y 轴 (右下)
        y_pen = QPen(QColor(COLOR_ACC[1]), 1.95 * s, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        p.setPen(y_pen)
        p.drawLine(QPointF(ox * s, oy * s), QPointF(23.2 * s, 21.6 * s))
        p.drawLine(QPointF(23.2 * s, 21.6 * s), QPointF(20.1 * s, 21.8 * s))
        p.drawLine(QPointF(23.2 * s, 21.6 * s), QPointF(22.0 * s, 18.8 * s))

        # 中心质点
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#3E5B6B"))
        p.drawEllipse(QPointF(ox * s, oy * s), 2.1 * s, 2.1 * s)


class LabBrandHeader(QFrame):
    """左侧栏顶部品牌区：有机融入清华大学 MEMS LAB 透明课题组标识与系统主标题。"""

    def __init__(self, scale: float = 1.0, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("brandHeader")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 2, 4, 6)
        layout.setSpacing(8)

        self._logo_lbl = QLabel()
        self._logo_lbl.setAlignment(Qt.AlignCenter)
        self._logo_lbl.setStyleSheet("background: transparent; border: none;")
        if LOGO_ASSET_PATH.exists():
            pm = QPixmap(str(LOGO_ASSET_PATH))
            if not pm.isNull():
                target_w = int(round(256 * scale))
                scaled = pm.scaledToWidth(target_w, Qt.SmoothTransformation)
                self._logo_lbl.setPixmap(scaled)
                layout.addWidget(self._logo_lbl)

        sep = QFrame()
        sep.setFixedHeight(1)
        sep.setStyleSheet(f"background: {BORDER_SUBTLE}; border: none;")
        layout.addWidget(sep)

        title = QLabel("多模态生理与运动\n实时信号监测")
        title.setFont(mix_font(15, QFont.Bold, scale))
        title.setAlignment(Qt.AlignCenter)
        title.setStyleSheet(f"color: {TEXT_PRIMARY}; background: transparent; border: none;")
        layout.addWidget(title)


class MotionStateBadge(QFrame):
    """左侧栏实时运动状态指示卡片 (静息状态 / 运动响应 / 待机)。"""

    def __init__(self, scale: float = 1.0, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("motionBadge")
        self._state = ""
        layout = QHBoxLayout(self)
        layout.setContentsMargins(14, 9, 14, 9)
        layout.setSpacing(9)

        self._dot = QLabel()
        self._dot.setFixedSize(10, 10)
        layout.addWidget(self._dot)

        self._label = QLabel("待机")
        self._label.setFont(mix_font(14, QFont.Bold, scale))
        layout.addWidget(self._label)
        layout.addStretch(1)

        self.set_state("idle")

    def set_state(self, state: str) -> None:
        if state == self._state:
            return
        self._state = state
        if state == "motion":
            bg, border, text, dot, label = (
                STATE_MOTION_BG, STATE_MOTION_BORDER, STATE_MOTION_TEXT, STATE_MOTION_DOT, "运动响应"
            )
        elif state == "rest":
            bg, border, text, dot, label = (
                STATE_REST_BG, STATE_REST_BORDER, STATE_REST_TEXT, STATE_REST_DOT, "静息状态"
            )
        else:
            bg, border, text, dot, label = (
                BG_CONTROL, BORDER_CONTROL, TEXT_SECONDARY, "#A6A096", "待机"
            )
        self.setStyleSheet(
            f"QFrame#motionBadge {{ background: {bg}; border: 1px solid {border}; border-radius: 10px; }}"
        )
        self._dot.setStyleSheet(f"background: {dot}; border-radius: 5px; border: none;")
        self._label.setText(label)
        self._label.setStyleSheet(f"color: {text}; background: transparent; border: none;")


class SideMetricCard(QFrame):
    """左侧体征总览大字指标卡。"""

    def __init__(self, label: str, unit: str, accent_color: str, scale: float = 1.0, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("sideMetricCard")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(13, 9, 13, 9)
        layout.setSpacing(3)

        top = QHBoxLayout()
        top.setSpacing(7)
        bar = QFrame()
        bar.setFixedSize(4, 15)
        bar.setStyleSheet(f"background: {accent_color}; border-radius: 2px; border: none;")
        top.addWidget(bar)

        lbl = QLabel(label)
        lbl.setFont(mix_font(11.5, QFont.Bold, scale))
        lbl.setStyleSheet(f"color: {TEXT_SECONDARY}; background: transparent; border: none;")
        top.addWidget(lbl)
        top.addStretch(1)

        self._extra_lbl = QLabel("")
        self._extra_lbl.setFont(mix_font(10.5, QFont.Normal, scale))
        self._extra_lbl.setStyleSheet(f"color: {ACCENT_SOFT_TEXT}; background: transparent; border: none;")
        top.addWidget(self._extra_lbl)
        layout.addLayout(top)

        val_row = QHBoxLayout()
        val_row.setSpacing(6)
        self._val_lbl = QLabel("--")
        self._val_lbl.setFont(mix_font(20.5, QFont.Bold, scale))
        self._val_lbl.setStyleSheet(f"color: {TEXT_PRIMARY}; background: transparent; border: none;")
        val_row.addWidget(self._val_lbl)

        self._unit_lbl = QLabel(unit)
        self._unit_lbl.setFont(mix_font(11.5, QFont.Normal, scale))
        self._unit_lbl.setStyleSheet(f"color: {TEXT_MUTED}; background: transparent; border: none;")
        self._unit_lbl.setAlignment(Qt.AlignBottom)
        val_row.addWidget(self._unit_lbl)
        val_row.addStretch(1)
        layout.addLayout(val_row)

    def set_value(self, value_text: str, extra_text: str = "") -> None:
        if self._val_lbl.text() != value_text:
            self._val_lbl.setText(value_text)
        if self._extra_lbl.text() != extra_text:
            self._extra_lbl.setText(extra_text)


def _configure_plot_widget(
    plot: pg.PlotWidget,
    left_label: str,
    left_width: int,
    show_x_axis: bool,
    scale: float,
) -> None:
    plot.setMenuEnabled(False)
    plot.hideButtons()
    plot.setMouseEnabled(x=False, y=False)
    plot.showGrid(x=True, y=True, alpha=0.28)

    pi = plot.getPlotItem()
    pi.setContentsMargins(4, 6, 12, 3)
    vb = pi.getViewBox()
    vb.enableAutoRange(axis=pg.ViewBox.XAxis, enable=False)
    vb.enableAutoRange(axis=pg.ViewBox.YAxis, enable=False)
    vb.setBorder(pg.mkPen(BORDER_PLOT, width=1.1))

    axis_pt = f"{max(12.0, round(14.0 * scale * 2.0) / 2.0)}pt"
    left_axis = plot.getAxis("left")
    left_axis.setWidth(left_width)
    left_axis.setPen(pg.mkPen(AXIS_PEN_COLOR))
    left_axis.setTextPen(pg.mkPen(AXIS_TEXT_COLOR))
    left_axis.setStyle(tickFont=mix_font(13, QFont.Normal, scale), tickTextOffset=7)
    left_axis.enableAutoSIPrefix(False)
    plot.setLabel("left", left_label, color=TEXT_SECONDARY, **{"font-size": axis_pt, "font-family": "Arial"})

    bottom_axis = plot.getAxis("bottom")
    bottom_axis.setPen(pg.mkPen(AXIS_PEN_COLOR))
    bottom_axis.setTextPen(pg.mkPen(AXIS_TEXT_COLOR))
    bottom_axis.setStyle(
        tickFont=mix_font(13, QFont.Normal, scale),
        showValues=show_x_axis,
        tickLength=-4 if not show_x_axis else -6,
    )
    bottom_axis.enableAutoSIPrefix(False)
    if show_x_axis:
        plot.setLabel("bottom", "时间 (s)", color=TEXT_SECONDARY, **{"font-size": axis_pt, "font-family": "Arial"})
    else:
        bottom_axis.setHeight(8)


def _fit_auto_y(
    plot: pg.PlotWidget,
    x: np.ndarray,
    y: np.ndarray,
    x_min: float,
    x_max: float,
    min_span: float,
    pad_ratio: float = 0.16,
    min_pad: float = 0.5,
) -> None:
    mask = (x >= x_min) & (x <= x_max)
    vis = y[mask]
    finite = vis[np.isfinite(vis)]
    if finite.size == 0:
        return
    v_min = float(np.min(finite))
    v_max = float(np.max(finite))
    span = v_max - v_min
    if span < min_span:
        mid = 0.5 * (v_min + v_max)
        half = 0.5 * min_span
        plot.setYRange(mid - half, mid + half, padding=0.0)
    else:
        pad = max(span * pad_ratio, min_pad)
        plot.setYRange(v_min - pad, v_max + pad, padding=0.0)


class MultiSpectralPPGCard(QFrame):
    """
    左栏三波长光学 PPG 卡片 (绿光 / 红光 / 红外光 上中下三独立画幅)：
      - 每路启用基于当前 6 秒可见视窗的独立自适应纵轴
      - 配备光学传感器功能矢量小图标
    """

    MIN_AUTO_SPAN_NA = 4.0

    def __init__(self, left_axis_width: int = 86, scale: float = 1.0, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("signalCard")

        root = QVBoxLayout(self)
        root.setContentsMargins(16, 11, 16, 9)
        root.setSpacing(6)

        # 顶部标题栏：光学传感器图标 + 标题 + 自适应纵轴标识 + 状态提示 + 右侧图例
        top = QHBoxLayout()
        top.setSpacing(9)

        self.icon_widget = SensorIconWidget("optical", scale=scale)
        top.addWidget(self.icon_widget)

        title_lbl = QLabel("多光谱 PPG 光学信号")
        title_lbl.setFont(mix_font(17.5, QFont.Bold, scale))
        title_lbl.setStyleSheet(f"color: {TEXT_PRIMARY}; background: transparent; border: none;")
        top.addWidget(title_lbl)

        self._scale_btn = QPushButton("自适应纵轴")
        self._scale_btn.setObjectName("scalePill")
        self._scale_btn.setFont(mix_font(13, QFont.Normal, scale))
        self._scale_btn.setEnabled(False)
        self._scale_btn.setToolTip("绿光 / 红光 / 红外光各自按当前 6 秒可见视窗自适应调整纵轴")
        top.addWidget(self._scale_btn)

        self._status_lbl = QLabel("")
        self._status_lbl.setFont(mix_font(12.5, QFont.Normal, scale))
        self._status_lbl.setStyleSheet(f"color: {TEXT_MUTED}; background: transparent; border: none;")
        self._status_lbl.hide()
        top.addWidget(self._status_lbl)

        top.addStretch(1)

        leg_pt = max(11.5, round(13.5 * scale * 2.0) / 2.0)
        dot_pt = leg_pt + 1.5
        legend_html = "&nbsp;&nbsp;&nbsp;".join(
            f'<span style="color:{c}; font-family:Arial; font-size:{dot_pt}pt;">●</span>'
            f'<span style="color:{TEXT_SECONDARY}; font-family:Arial; font-size:{leg_pt}pt;"> {name}</span>'
            for name, c in (
                ("绿光", COLOR_PPG_GREEN),
                ("红光", COLOR_PPG_RED),
                ("红外", COLOR_PPG_IR),
            )
        )
        legend_lbl = QLabel(legend_html)
        legend_lbl.setStyleSheet("background: transparent; border: none;")
        top.addWidget(legend_lbl)
        root.addLayout(top)

        axis_w = int(round(left_axis_width * scale))
        specs = (
            ("绿光 (ΔnA)", COLOR_PPG_GREEN, False),
            ("红光 (ΔnA)", COLOR_PPG_RED, False),
            ("红外 (ΔnA)", COLOR_PPG_IR, True),
        )
        self.plots: list[pg.PlotWidget] = []
        self.curves: list[pg.PlotDataItem] = []

        for label, color, show_x in specs:
            pw = pg.PlotWidget(background=BG_PLOT)
            pw.setMinimumHeight(130)
            _configure_plot_widget(pw, label, axis_w, show_x_axis=show_x, scale=scale)

            zero_line = pg.InfiniteLine(
                pos=0.0, angle=0,
                pen=pg.mkPen(ZERO_LINE_COLOR, width=1.0, style=Qt.DashLine),
            )
            zero_line.setZValue(-10)
            pw.addItem(zero_line, ignoreBounds=True)

            fill_c = QColor(color)
            fill_c.setAlpha(24)
            curve = pw.plot(
                pen=pg.mkPen(color, width=2.2),
                connect="finite",
                fillLevel=0.0,
                brush=pg.mkBrush(fill_c),
            )
            curve.setClipToView(True)
            self.plots.append(pw)
            self.curves.append(curve)
            root.addWidget(pw, 1)

        self.plot_green, self.plot_red, self.plot_ir = self.plots
        self.plot = self.plot_green
        self.clear_curves()

    @property
    def is_auto_y(self) -> bool:
        return True

    def set_status_hint(self, text: str) -> None:
        if text:
            self._status_lbl.setText(text)
            self._status_lbl.show()
        else:
            self._status_lbl.hide()

    def update_series(
        self,
        x: np.ndarray,
        ys: list[np.ndarray],
        x_min: float,
        x_max: float,
    ) -> None:
        for pw, curve, y in zip(self.plots, self.curves, ys):
            pw.setXRange(x_min, x_max, padding=0.0)
            curve.setData(x, y)
            _fit_auto_y(pw, x, y, x_min, x_max, min_span=self.MIN_AUTO_SPAN_NA)

    def clear_curves(self) -> None:
        for pw, curve in zip(self.plots, self.curves):
            curve.setData([], [])
            pw.setXRange(0.0, WINDOW_SECONDS, padding=0.0)
            pw.setYRange(-5.0, 5.0, padding=0.0)


class SplitInterfaceSignalCard(QFrame):
    """
    右栏上方双路界面热式传感器上下分块波形卡片 (HF1 远手端 上 / HF2 近手侧 下)：
      - 直接展示后台 10 Hz 去噪后的真实电压值 (mV)，不去除直流基线
      - 两路独立启用基于当前 6 秒可见视窗的自适应纵轴缩放，最小跨度支持 10 / 15 / 20 mV 可选
      - 配备界面热式传感器功能矢量小图标
    """

    def __init__(
        self,
        min_spans: tuple[float, ...] = HF_MIN_SPANS,
        default_min_span_idx: int = 0,
        left_axis_width: int = 92,
        scale: float = 1.0,
        parent=None,
    ) -> None:
        super().__init__(parent)
        self.setObjectName("signalCard")
        self._min_spans = min_spans
        self._min_span_idx = default_min_span_idx
        self._last_data: Optional[tuple[np.ndarray, np.ndarray, np.ndarray, float, float]] = None

        root = QVBoxLayout(self)
        root.setContentsMargins(16, 11, 16, 9)
        root.setSpacing(6)

        # 顶部单行标题：热式传感器图标 + 标题 + 自适应最小跨度切换胶囊 + 右侧图例
        top = QHBoxLayout()
        top.setSpacing(9)

        self.icon_widget = SensorIconWidget("thermal", scale=scale)
        top.addWidget(self.icon_widget)

        title_lbl = QLabel("双路界面传感器")
        title_lbl.setFont(mix_font(17.5, QFont.Bold, scale))
        title_lbl.setStyleSheet(f"color: {TEXT_PRIMARY}; background: transparent; border: none;")
        top.addWidget(title_lbl)

        self._scale_btn = QPushButton()
        self._scale_btn.setObjectName("scalePill")
        self._scale_btn.setFont(mix_font(13, QFont.Normal, scale))
        self._scale_btn.setCursor(Qt.PointingHandCursor)
        self._scale_btn.setToolTip("点击切换自适应纵轴最小跨度（10 / 15 / 20 mV）")
        self._scale_btn.clicked.connect(self._cycle_min_span)
        top.addWidget(self._scale_btn)

        top.addStretch(1)

        leg_pt = max(11.5, round(13.5 * scale * 2.0) / 2.0)
        dot_pt = leg_pt + 1.5
        legend_html = (
            f'<span style="color:{COLOR_UT1}; font-family:Arial; font-size:{dot_pt}pt;">●</span>'
            f'<span style="color:{TEXT_SECONDARY}; font-family:Arial; font-size:{leg_pt}pt;"> HF1 · 远手端 (上)</span>'
            f'&nbsp;&nbsp;&nbsp;'
            f'<span style="color:{COLOR_UT2}; font-family:Arial; font-size:{dot_pt}pt;">●</span>'
            f'<span style="color:{TEXT_SECONDARY}; font-family:Arial; font-size:{leg_pt}pt;"> HF2 · 近手侧 (下)</span>'
        )
        legend_lbl = QLabel(legend_html)
        legend_lbl.setStyleSheet("background: transparent; border: none;")
        top.addWidget(legend_lbl)
        root.addLayout(top)

        axis_w = int(round(left_axis_width * scale))

        # 上子画幅：HF1 远手端 (绝对电压 mV)
        self.plot_ut1 = pg.PlotWidget(background=BG_PLOT)
        self.plot_ut1.setMinimumHeight(110)
        _configure_plot_widget(self.plot_ut1, "HF1 远手端 (mV)", axis_w, show_x_axis=False, scale=scale)
        self.curve_ut1 = self.plot_ut1.plot(pen=pg.mkPen(COLOR_UT1, width=2.3), connect="finite")
        self.curve_ut1.setClipToView(True)
        root.addWidget(self.plot_ut1, 1)

        # 下子画幅：HF2 近手侧 (绝对电压 mV)
        self.plot_ut2 = pg.PlotWidget(background=BG_PLOT)
        self.plot_ut2.setMinimumHeight(110)
        _configure_plot_widget(self.plot_ut2, "HF2 近手侧 (mV)", axis_w, show_x_axis=False, scale=scale)
        self.curve_ut2 = self.plot_ut2.plot(pen=pg.mkPen(COLOR_UT2, width=2.3), connect="finite")
        self.curve_ut2.setClipToView(True)
        root.addWidget(self.plot_ut2, 1)

        self.plot = self.plot_ut1
        self._update_min_span_label()
        self.clear_curves()

    @property
    def is_auto_y(self) -> bool:
        return True

    @property
    def current_min_span_mv(self) -> float:
        return self._min_spans[self._min_span_idx]

    def set_min_span_mv(self, min_span_mv: float) -> None:
        val = float(min_span_mv)
        if val not in self._min_spans:
            raise ValueError(f"Unsupported min span: {min_span_mv}")
        self._min_span_idx = self._min_spans.index(val)
        self._update_min_span_label()
        self._refit_last()

    def _cycle_min_span(self) -> None:
        self._min_span_idx = (self._min_span_idx + 1) % len(self._min_spans)
        self._update_min_span_label()
        self._refit_last()

    def _update_min_span_label(self) -> None:
        self._scale_btn.setText("自适应纵轴")
        self._scale_btn.setToolTip(
            f"当前最小跨度 {_fmt_num(self.current_min_span_mv)} mV（点击循环切换 10 / 15 / 20 mV）"
        )

    def _refit_last(self) -> None:
        if self._last_data is not None:
            x, ut1, ut2, x_min, x_max = self._last_data
            span = self.current_min_span_mv
            _fit_auto_y(self.plot_ut1, x, ut1, x_min, x_max, min_span=span, min_pad=1.0)
            _fit_auto_y(self.plot_ut2, x, ut2, x_min, x_max, min_span=span, min_pad=1.0)
        else:
            half = 0.5 * self.current_min_span_mv
            self.plot_ut1.setYRange(1460.0 - half, 1460.0 + half, padding=0.0)
            self.plot_ut2.setYRange(1460.0 - half, 1460.0 + half, padding=0.0)

    def update_series(self, x: np.ndarray, ut1: np.ndarray, ut2: np.ndarray, x_min: float, x_max: float) -> None:
        self._last_data = (x, ut1, ut2, x_min, x_max)
        self.plot_ut1.setXRange(x_min, x_max, padding=0.0)
        self.plot_ut2.setXRange(x_min, x_max, padding=0.0)
        self.curve_ut1.setData(x, ut1)
        self.curve_ut2.setData(x, ut2)
        span = self.current_min_span_mv
        _fit_auto_y(self.plot_ut1, x, ut1, x_min, x_max, min_span=span, min_pad=1.0)
        _fit_auto_y(self.plot_ut2, x, ut2, x_min, x_max, min_span=span, min_pad=1.0)

    def clear_curves(self) -> None:
        self._last_data = None
        self.curve_ut1.setData([], [])
        self.curve_ut2.setData([], [])
        self.plot_ut1.setXRange(0.0, WINDOW_SECONDS, padding=0.0)
        self.plot_ut2.setXRange(0.0, WINDOW_SECONDS, padding=0.0)
        self._refit_last()


class FixedScaleSignalCard(QFrame):
    """固定纵轴量程的单画幅纯净波形卡片 (用于 MIMU ACC，配备惯性传感器矢量小图标)。"""

    def __init__(
        self,
        title: str,
        unit: str,
        icon_kind: str,
        series_spec: list[tuple[str, str]],
        scales: tuple[tuple[float, float], ...],
        default_scale_idx: int = 0,
        show_x_axis: bool = True,
        left_axis_width: int = 92,
        scale: float = 1.0,
        parent=None,
    ) -> None:
        super().__init__(parent)
        self.setObjectName("signalCard")
        self._unit = unit
        self._scales = scales
        self._scale_idx = default_scale_idx

        root = QVBoxLayout(self)
        root.setContentsMargins(16, 11, 16, 9)
        root.setSpacing(6)

        top = QHBoxLayout()
        top.setSpacing(9)

        self.icon_widget = SensorIconWidget(icon_kind, scale=scale)
        top.addWidget(self.icon_widget)

        title_lbl = QLabel(title)
        title_lbl.setFont(mix_font(17.5, QFont.Bold, scale))
        title_lbl.setStyleSheet(f"color: {TEXT_PRIMARY}; background: transparent; border: none;")
        top.addWidget(title_lbl)

        self._scale_btn = QPushButton()
        self._scale_btn.setObjectName("scalePill")
        self._scale_btn.setFont(mix_font(13, QFont.Normal, scale))
        self._scale_btn.setCursor(Qt.PointingHandCursor)
        self._scale_btn.setToolTip("点击切换固定纵轴量程（禁用自适应缩放）")
        self._scale_btn.clicked.connect(self._cycle_scale)
        top.addWidget(self._scale_btn)

        top.addStretch(1)

        leg_pt = max(11.5, round(13.5 * scale * 2.0) / 2.0)
        dot_pt = leg_pt + 1.5
        legend_html = "&nbsp;&nbsp;&nbsp;".join(
            f'<span style="color:{color}; font-family:Arial; font-size:{dot_pt}pt;">●</span>'
            f'<span style="color:{TEXT_SECONDARY}; font-family:Arial; font-size:{leg_pt}pt;"> {name}</span>'
            for name, color in series_spec
        )
        legend_lbl = QLabel(legend_html)
        legend_lbl.setStyleSheet("background: transparent; border: none;")
        top.addWidget(legend_lbl)
        root.addLayout(top)

        self.plot = pg.PlotWidget(background=BG_PLOT)
        self.plot.setMinimumHeight(140)
        _configure_plot_widget(self.plot, unit, int(round(left_axis_width * scale)), show_x_axis, scale)

        zero_line = pg.InfiniteLine(
            pos=0.0, angle=0,
            pen=pg.mkPen(ZERO_LINE_COLOR, width=1.1, style=Qt.DashLine),
        )
        zero_line.setZValue(-10)
        self.plot.addItem(zero_line, ignoreBounds=True)

        self.curves: list[pg.PlotDataItem] = []
        for _name, color in series_spec:
            curve = self.plot.plot(pen=pg.mkPen(color, width=2.0), connect="finite")
            curve.setClipToView(True)
            self.curves.append(curve)

        self.plot.setXRange(0.0, WINDOW_SECONDS, padding=0.0)
        self._apply_fixed_scale()
        root.addWidget(self.plot, 1)

    @property
    def is_auto_y(self) -> bool:
        return False

    @property
    def current_y_range(self) -> tuple[float, float]:
        return self._scales[self._scale_idx]

    def _cycle_scale(self) -> None:
        self._scale_idx = (self._scale_idx + 1) % len(self._scales)
        self._apply_fixed_scale()

    def _apply_fixed_scale(self) -> None:
        y_min, y_max = self._scales[self._scale_idx]
        self.plot.setYRange(y_min, y_max, padding=0.0)
        self._scale_btn.setText(format_scale_label(y_min, y_max, self._unit))

    def update_series(self, x: np.ndarray, ys: list[np.ndarray], x_min: float, x_max: float) -> None:
        self.plot.setXRange(x_min, x_max, padding=0.0)
        for curve, y in zip(self.curves, ys):
            curve.setData(x, y)

    def clear_curves(self) -> None:
        for curve in self.curves:
            curve.setData([], [])
        self.plot.setXRange(0.0, WINDOW_SECONDS, padding=0.0)


def _finite_ptp(values: np.ndarray) -> float:
    finite = values[np.isfinite(values)]
    if finite.size < 2:
        return 0.0
    return float(np.max(finite) - np.min(finite))


def _latest_finite(values: np.ndarray) -> Optional[float]:
    finite = values[np.isfinite(values)]
    if finite.size == 0:
        return None
    return float(finite[-1])


def detect_motion_state(
    acc_x: np.ndarray,
    acc_y: np.ndarray,
    acc_z: np.ndarray,
    gyro_x: Optional[np.ndarray] = None,
    gyro_y: Optional[np.ndarray] = None,
    gyro_z: Optional[np.ndarray] = None,
) -> str:
    """根据最近 1 秒 MIMU 加速度动态标准差 (及可选角速度) 判断静息/运动响应。"""
    n = min(len(acc_x), 100)
    if n < 20:
        return "idle"
    ax, ay, az = acc_x[-n:], acc_y[-n:], acc_z[-n:]
    acc_mag = np.sqrt(ax * ax + ay * ay + az * az)
    valid_acc = acc_mag[np.isfinite(acc_mag)]
    acc_std = float(np.std(valid_acc)) if valid_acc.size >= 10 else 0.0

    gyro_p90 = 0.0
    if gyro_x is not None and gyro_y is not None and gyro_z is not None and len(gyro_x) >= n:
        gx, gy, gz = gyro_x[-n:], gyro_y[-n:], gyro_z[-n:]
        gyro_mag = np.sqrt(gx * gx + gy * gy + gz * gz)
        valid_gyro = gyro_mag[np.isfinite(gyro_mag)]
        gyro_p90 = float(np.percentile(valid_gyro, 90)) if valid_gyro.size >= 10 else 0.0

    if acc_std >= 0.035 or gyro_p90 >= 15.0:
        return "motion"
    return "rest"


class PresentationMonitorWindow(QMainWindow):
    """面向项目汇报的多模态实时信号监测上位机 (方案 B · 暖玉康养三模态版)。"""

    def __init__(
        self,
        initial_csv: Optional[Path] = None,
        auto_play: bool = True,
        initial_mode: str = "live",
    ) -> None:
        super().__init__()
        install_typography()
        self._ui_scale = compute_ui_scale()
        self.setWindowTitle("多模态生理与运动信号实时监测 · 清华大学 MEMS LAB")
        self._apply_screen_geometry()
        self.setFont(mix_font(12, QFont.Normal, self._ui_scale))

        # ── 预分配 NumPy 高速滚动缓冲区 & 后台双路 10 Hz 去噪器 ──
        self._buf = FastSignalBuffers(BUFFER_CAPACITY)
        self._ut1_denoiser = RealtimeInterfaceDenoiser(fs=SAMPLE_RATE_HZ, cutoff_hz=10.0, median_window=5)
        self._ut2_denoiser = RealtimeInterfaceDenoiser(fs=SAMPLE_RATE_HZ, cutoff_hz=10.0, median_window=5)
        self._dirty = False

        # 三波长 PPG 初始直流基线 (仅用于去除大直流偏置以展示脉搏 ΔnA)
        self._ppg_g_base: Optional[float] = None
        self._ppg_r_base: Optional[float] = None
        self._ppg_ir_base: Optional[float] = None

        # 模式与数据源状态 ("live" | "replay")
        self._mode: str = "live"
        self._replay_source: Optional[CsvReplaySource | NpzReplaySource] = None
        self._replay_index = 0
        self._replay_playing = False
        self._replay_speed = 1.0
        self._replay_loop = True
        self._replay_last_wall = 0.0
        self._replay_accum = 0.0
        self._slider_dragging = False

        # 串口与实时录制状态
        self._reader: Optional[SerialReader] = None
        self._recorder = CsvLiveRecorder(RECORDINGS_DIR)
        self._live_connected = False
        self._live_sample_count = 0
        self._rate_counter = 0
        self._current_hz = 0
        self._last_hr_text = ""

        self._custom_csv_path: Optional[Path] = initial_csv

        self._apply_theme()
        self._build_ui()
        self._bind_shortcuts()

        # 60 FPS 精准主渲染定时器 (合并回放推进与曲线绘制)
        self._frame_timer = QTimer(self)
        self._frame_timer.setTimerType(Qt.PreciseTimer)
        self._frame_timer.timeout.connect(self._on_frame_tick)
        self._frame_timer.start(RENDER_INTERVAL_MS)

        # 5 Hz 侧栏数值指标与运动态刷新
        self._metrics_timer = QTimer(self)
        self._metrics_timer.timeout.connect(self._update_metrics_ui)
        self._metrics_timer.start(200)

        # 1 Hz 采样率与 FFT 心率轻量统计
        self._stats_timer = QTimer(self)
        self._stats_timer.timeout.connect(self._update_periodic_stats)
        self._stats_timer.start(1000)

        self.set_mode(initial_mode, auto_play=auto_play)

    def _apply_screen_geometry(self) -> None:
        screen = QApplication.primaryScreen()
        if screen is not None:
            avail = screen.availableGeometry()
            w = min(avail.width(), max(1280, int(avail.width() * 0.96)))
            h = min(avail.height(), max(760, int(avail.height() * 0.95)))
            self.resize(w, h)
            x = avail.x() + (avail.width() - w) // 2
            y = avail.y() + (avail.height() - h) // 2
            self.move(x, y)
        else:
            self.resize(1680, 960)
        self.setMinimumSize(1180, 740)

    # ── 低饱和暖玉康养样式表 ─────────────────────────────────

    def _apply_theme(self) -> None:
        s = self._ui_scale
        btn_pt = max(10.0, round(11.5 * s * 2.0) / 2.0)
        small_pt = max(9.5, round(11.0 * s * 2.0) / 2.0)
        pill_pt = max(11.0, round(13.0 * s * 2.0) / 2.0)
        btn_h = int(round(34 * s))
        compact_h = int(round(30 * s))

        self.setStyleSheet(f"""
            * {{
                font-family: "Arial";
            }}
            QMainWindow, QWidget {{
                background-color: {BG_CANVAS};
                color: {TEXT_PRIMARY};
            }}
            QFrame#sidePanel {{
                background-color: {BG_SIDEBAR};
                border: 1px solid {BORDER_SUBTLE};
                border-radius: 12px;
            }}
            QFrame#brandHeader {{
                background-color: transparent;
                border: none;
            }}
            QFrame#sideMetricCard {{
                background-color: {BG_SURFACE};
                border: 1px solid {BORDER_SUBTLE};
                border-radius: 9px;
            }}
            QFrame#modeSwitchFrame {{
                background-color: {BG_CONTROL};
                border: 1px solid {BORDER_CONTROL};
                border-radius: 8px;
            }}
            QFrame#signalCard, QFrame#replayBar {{
                background-color: {BG_SURFACE};
                border: 1px solid {BORDER_SUBTLE};
                border-radius: 11px;
            }}
            QStackedWidget {{
                background: transparent;
                border: none;
            }}
            QPushButton {{
                background-color: {BG_CONTROL};
                color: {TEXT_PRIMARY};
                border: 1px solid {BORDER_CONTROL};
                border-radius: 7px;
                padding: 0 11px;
                min-height: {btn_h}px;
                font-size: {btn_pt}pt;
            }}
            QPushButton:hover {{
                background-color: {BG_CONTROL_HOVER};
                border-color: #B5AEA0;
            }}
            QPushButton:disabled {{
                background-color: #EFECE5;
                color: #A6A096;
                border-color: #E2DDD4;
            }}
            QPushButton#modeTabBtn {{
                background-color: transparent;
                color: {TEXT_SECONDARY};
                border: none;
                border-radius: 6px;
                min-height: {compact_h}px;
                font-size: {btn_pt}pt;
                font-weight: normal;
            }}
            QPushButton#modeTabBtn:checked {{
                background-color: {ACCENT_PRIMARY};
                color: #FFFFFF;
                font-weight: bold;
            }}
            QPushButton#modeTabBtn:hover:!checked {{
                background-color: {BG_CONTROL_HOVER};
                color: {TEXT_PRIMARY};
            }}
            QPushButton#primaryBtn {{
                background-color: {ACCENT_PRIMARY};
                color: #FFFFFF;
                border: 1px solid {ACCENT_PRIMARY};
                font-weight: bold;
            }}
            QPushButton#primaryBtn:hover {{
                background-color: {ACCENT_PRIMARY_HOVER};
                border-color: {ACCENT_PRIMARY_HOVER};
            }}
            QPushButton#primaryBtn[danger="true"], QPushButton#recordBtn[recording="true"] {{
                background-color: {ACCENT_DANGER};
                color: #FFFFFF;
                border: 1px solid {ACCENT_DANGER};
                font-weight: bold;
            }}
            QPushButton#primaryBtn[danger="true"]:hover, QPushButton#recordBtn[recording="true"]:hover {{
                background-color: {ACCENT_DANGER_HOVER};
                border-color: {ACCENT_DANGER_HOVER};
            }}
            QPushButton#scalePill {{
                background-color: {ACCENT_SOFT_BG};
                color: {ACCENT_SOFT_TEXT};
                border: 1px solid {ACCENT_SOFT_BORDER};
                border-radius: 13px;
                padding: 2px 13px;
                min-height: 28px;
                max-height: 30px;
                font-size: {pill_pt}pt;
            }}
            QPushButton#scalePill:hover {{
                background-color: #DFECE1;
                border-color: {ACCENT_PRIMARY};
            }}
            QPushButton#scalePill:disabled {{
                background-color: {ACCENT_SOFT_BG};
                color: {ACCENT_SOFT_TEXT};
                border: 1px solid {ACCENT_SOFT_BORDER};
            }}
            QPushButton#compactBtn {{
                min-height: {compact_h}px;
                padding: 0 11px;
                border-radius: 6px;
                font-size: {small_pt}pt;
            }}
            QPushButton#loopBtn {{
                min-height: {compact_h}px;
                padding: 0 12px;
                border-radius: 6px;
                font-size: {small_pt}pt;
            }}
            QPushButton#loopBtn:checked {{
                background-color: {ACCENT_SOFT_BG};
                color: {ACCENT_SOFT_TEXT};
                border-color: {ACCENT_SOFT_BORDER};
                font-weight: bold;
            }}
            QComboBox {{
                background-color: {BG_SURFACE};
                color: {TEXT_PRIMARY};
                border: 1px solid {BORDER_CONTROL};
                border-radius: 7px;
                padding: 0 10px;
                min-height: {btn_h}px;
                font-size: {small_pt}pt;
            }}
            QComboBox:hover {{
                border-color: {ACCENT_PRIMARY};
            }}
            QComboBox:disabled {{
                background-color: #EFECE5;
                color: #9C968C;
            }}
            QComboBox#compactCombo {{
                min-height: {compact_h}px;
                padding: 0 8px;
                font-size: {small_pt}pt;
            }}
            QComboBox QAbstractItemView {{
                background-color: {BG_SURFACE};
                color: {TEXT_PRIMARY};
                border: 1px solid {BORDER_CONTROL};
                selection-background-color: {ACCENT_SOFT_BG};
                selection-color: {TEXT_PRIMARY};
                padding: 4px;
                outline: none;
                font-size: {small_pt}pt;
            }}
            QComboBox QAbstractItemView::item {{
                min-height: 28px;
                padding: 4px 10px;
            }}
            QSlider::groove:horizontal {{
                background: {BORDER_SUBTLE};
                height: 6px;
                border-radius: 3px;
            }}
            QSlider::sub-page:horizontal {{
                background: {ACCENT_PRIMARY};
                border-radius: 3px;
            }}
            QSlider::handle:horizontal {{
                background: {BG_SURFACE};
                border: 2px solid {ACCENT_PRIMARY};
                width: 14px;
                height: 14px;
                margin: -5px 0;
                border-radius: 8px;
            }}
            QSlider::handle:horizontal:hover {{
                background: {ACCENT_SOFT_BG};
            }}
        """)

    # ── UI 构建：左侧总览栏 + 右侧非对称双栏 (左: 三波长PPG | 右: 60%双路界面 + 40%ACC) ──

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        outer = QHBoxLayout(central)
        outer.setContentsMargins(15, 13, 15, 13)
        outer.setSpacing(13)

        outer.addWidget(self._build_sidebar())

        workspace = QVBoxLayout()
        workspace.setSpacing(11)

        columns = QHBoxLayout()
        columns.setSpacing(12)

        s = self._ui_scale
        # 左栏：三波长 PPG (绿光 / 红光 / 红外光，占满 100% 高度)
        self._card_ppg = MultiSpectralPPGCard(left_axis_width=102, scale=s)
        columns.addWidget(self._card_ppg, 1)

        # 右栏：上 60% 双路界面传感器 (HF1 远手端 / HF2 近手侧) + 下 40% MIMU ACC
        right_col = QVBoxLayout()
        right_col.setSpacing(11)

        self._card_hf = SplitInterfaceSignalCard(
            min_spans=HF_MIN_SPANS,
            default_min_span_idx=0,  # 默认最小跨度 10 mV，点击可切 10 / 15 / 20 mV
            left_axis_width=112,
            scale=s,
        )
        self._card_acc = FixedScaleSignalCard(
            title="MIMU 惯性传感器 · ACC",
            unit="g",
            icon_kind="mimu",
            series_spec=[("X", COLOR_ACC[0]), ("Y", COLOR_ACC[1]), ("Z", COLOR_ACC[2])],
            scales=ACC_SCALES,
            default_scale_idx=0,  # ±2.5 g
            show_x_axis=True,
            left_axis_width=112,
            scale=s,
        )

        right_col.addWidget(self._card_hf, 6)
        right_col.addWidget(self._card_acc, 4)
        self._right_col_layout = right_col
        columns.addLayout(right_col, 1)

        workspace.addLayout(columns, 1)

        self._replay_bar = self._build_replay_bar()
        workspace.addWidget(self._replay_bar)

        outer.addLayout(workspace, 1)

    def _build_sidebar(self) -> QFrame:
        s = self._ui_scale
        side = QFrame()
        side.setObjectName("sidePanel")
        side.setFixedWidth(int(round(318 * s)))

        layout = QVBoxLayout(side)
        layout.setContentsMargins(16, 13, 16, 13)
        layout.setSpacing(10)

        # 1. 清华大学 MEMS LAB 品牌标识 + 标题
        layout.addWidget(LabBrandHeader(scale=s))

        # 2. 实时运动状态徽章
        self._motion_badge = MotionStateBadge(scale=s)
        layout.addWidget(self._motion_badge)

        # 3. 三模态实时大字指标卡 (与右侧三组传感面板一一对应)
        self._metric_ppg = SideMetricCard("多光谱 PPG (绿光 Vpp)", "nA", COLOR_PPG_GREEN, scale=s)
        self._metric_hf = SideMetricCard("双路界面 (HF1远手 / HF2近手)", "mV", COLOR_UT1, scale=s)
        self._metric_acc = SideMetricCard("MIMU 加速度动态幅值", "g", COLOR_ACC[0], scale=s)
        layout.addWidget(self._metric_ppg)
        layout.addWidget(self._metric_hf)
        layout.addWidget(self._metric_acc)

        layout.addStretch(1)

        div = QFrame()
        div.setFixedHeight(1)
        div.setStyleSheet(f"background: {BORDER_SUBTLE}; border: none;")
        layout.addWidget(div)

        # 4. 双模式切换器：实时采集 (默认) | 数据回放
        mode_frame = QFrame()
        mode_frame.setObjectName("modeSwitchFrame")
        mf_lay = QHBoxLayout(mode_frame)
        mf_lay.setContentsMargins(3, 3, 3, 3)
        mf_lay.setSpacing(3)

        self._btn_mode_live = QPushButton("实时采集")
        self._btn_mode_live.setObjectName("modeTabBtn")
        self._btn_mode_live.setCheckable(True)
        self._btn_mode_live.setCursor(Qt.PointingHandCursor)

        self._btn_mode_replay = QPushButton("数据回放")
        self._btn_mode_replay.setObjectName("modeTabBtn")
        self._btn_mode_replay.setCheckable(True)
        self._btn_mode_replay.setCursor(Qt.PointingHandCursor)

        self._mode_group = QButtonGroup(self)
        self._mode_group.setExclusive(True)
        self._mode_group.addButton(self._btn_mode_live)
        self._mode_group.addButton(self._btn_mode_replay)
        self._btn_mode_live.clicked.connect(lambda: self.set_mode("live"))
        self._btn_mode_replay.clicked.connect(lambda: self.set_mode("replay"))

        mf_lay.addWidget(self._btn_mode_live, 1)
        mf_lay.addWidget(self._btn_mode_replay, 1)
        layout.addWidget(mode_frame)

        # 5. 双模式专属控制页
        self._mode_stack = QStackedWidget()
        self._mode_stack.addWidget(self._build_live_controls())    # index 0: 实时采集
        self._mode_stack.addWidget(self._build_replay_controls())  # index 1: 数据回放
        layout.addWidget(self._mode_stack)

        # 6. 底部状态提示行
        self._footer_status = QLabel("实时串口模式 · 请选择串口后连接")
        self._footer_status.setFont(mix_font(10.5, QFont.Normal, s))
        self._footer_status.setAlignment(Qt.AlignCenter)
        self._footer_status.setStyleSheet(f"color: {TEXT_MUTED}; background: transparent; border: none;")
        layout.addWidget(self._footer_status)

        return side

    def _build_live_controls(self) -> QWidget:
        page = QWidget()
        page.setObjectName("modePage")
        page.setStyleSheet("QWidget#modePage { background: transparent; }")
        lay = QVBoxLayout(page)
        lay.setContentsMargins(0, 2, 0, 0)
        lay.setSpacing(7)

        self._link_combo = QComboBox()
        self._link_combo.setView(QListView(self._link_combo))
        self._link_combo.addItem("蓝牙实时链路 (HJ-380)", "wireless")
        self._link_combo.addItem("有线串口直连 (USB-TTL)", "wired")
        lay.addWidget(self._link_combo)

        port_row = QHBoxLayout()
        port_row.setSpacing(7)
        self._port_combo = SerialPortComboBox()
        self._port_combo.refresh_ports("zh")
        port_row.addWidget(self._port_combo, 1)

        self._btn_refresh_ports = QPushButton("刷新")
        self._btn_refresh_ports.setCursor(Qt.PointingHandCursor)
        self._btn_refresh_ports.setFixedWidth(72)
        self._btn_refresh_ports.clicked.connect(lambda: self._port_combo.refresh_ports("zh"))
        port_row.addWidget(self._btn_refresh_ports)
        lay.addLayout(port_row)

        row1 = QHBoxLayout()
        row1.setSpacing(7)
        self._btn_connect = QPushButton("连接串口")
        self._btn_connect.setObjectName("primaryBtn")
        self._btn_connect.setCursor(Qt.PointingHandCursor)
        self._btn_connect.clicked.connect(self._on_connect_clicked)
        row1.addWidget(self._btn_connect, 1)

        self._btn_record = QPushButton("开始录制")
        self._btn_record.setObjectName("recordBtn")
        self._btn_record.setCursor(Qt.PointingHandCursor)
        self._btn_record.setToolTip("录制原始 100Hz CSV 数据到 recordings/presentation，结束后可直接回放")
        self._btn_record.clicked.connect(self._on_record_clicked)
        row1.addWidget(self._btn_record, 1)
        lay.addLayout(row1)

        btn_clear_live = QPushButton("清屏")
        btn_clear_live.setCursor(Qt.PointingHandCursor)
        btn_clear_live.clicked.connect(self.clear_buffers)
        lay.addWidget(btn_clear_live)

        return page

    def _build_replay_controls(self) -> QWidget:
        page = QWidget()
        page.setObjectName("modePage")
        page.setStyleSheet("QWidget#modePage { background: transparent; }")
        lay = QVBoxLayout(page)
        lay.setContentsMargins(0, 2, 0, 0)
        lay.setSpacing(7)

        self._source_combo = QComboBox()
        self._source_combo.setView(QListView(self._source_combo))
        self._populate_replay_sources()
        self._source_combo.currentIndexChanged.connect(self._on_replay_source_changed)
        lay.addWidget(self._source_combo)

        row1 = QHBoxLayout()
        row1.setSpacing(7)
        self._btn_play = QPushButton("暂停")
        self._btn_play.setObjectName("primaryBtn")
        self._btn_play.setCursor(Qt.PointingHandCursor)
        self._btn_play.clicked.connect(self._on_play_clicked)
        row1.addWidget(self._btn_play, 1)

        self._btn_open_csv = QPushButton("打开 CSV")
        self._btn_open_csv.setCursor(Qt.PointingHandCursor)
        self._btn_open_csv.clicked.connect(self._browse_csv)
        row1.addWidget(self._btn_open_csv, 1)
        lay.addLayout(row1)

        btn_clear = QPushButton("清屏")
        btn_clear.setCursor(Qt.PointingHandCursor)
        btn_clear.clicked.connect(self.clear_buffers)
        lay.addWidget(btn_clear)

        return page

    def _build_replay_bar(self) -> QFrame:
        s = self._ui_scale
        bar = QFrame()
        bar.setObjectName("replayBar")
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(16, 7, 16, 7)
        layout.setSpacing(12)

        self._timeline_slider = QSlider(Qt.Horizontal)
        self._timeline_slider.setRange(0, 1000)
        self._timeline_slider.setCursor(Qt.PointingHandCursor)
        self._timeline_slider.sliderPressed.connect(self._on_slider_pressed)
        self._timeline_slider.sliderReleased.connect(self._on_slider_released)
        self._timeline_slider.sliderMoved.connect(self._on_slider_moved)
        layout.addWidget(self._timeline_slider, 1)

        self._time_lbl = QLabel("00:00.0 / 00:00.0")
        self._time_lbl.setFont(mix_font(11, QFont.Normal, s))
        self._time_lbl.setMinimumWidth(int(round(132 * s)))
        self._time_lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self._time_lbl.setStyleSheet(f"color: {TEXT_SECONDARY}; background: transparent; border: none;")
        layout.addWidget(self._time_lbl)

        self._speed_combo = QComboBox()
        self._speed_combo.setObjectName("compactCombo")
        self._speed_combo.setView(QListView(self._speed_combo))
        self._speed_combo.setFixedWidth(int(round(74 * s)))
        for label, mult in (("0.5×", 0.5), ("1.0×", 1.0), ("2.0×", 2.0)):
            self._speed_combo.addItem(label, mult)
        self._speed_combo.setCurrentIndex(1)
        self._speed_combo.currentIndexChanged.connect(self._on_speed_changed)
        layout.addWidget(self._speed_combo)

        self._btn_loop = QPushButton("循环")
        self._btn_loop.setObjectName("loopBtn")
        self._btn_loop.setCheckable(True)
        self._btn_loop.setChecked(True)
        self._btn_loop.setCursor(Qt.PointingHandCursor)
        self._btn_loop.toggled.connect(lambda checked: setattr(self, "_replay_loop", checked))
        layout.addWidget(self._btn_loop)

        return bar

    def _populate_replay_sources(self) -> None:
        self._source_combo.blockSignals(True)
        self._source_combo.clear()

        if self._custom_csv_path is not None and self._custom_csv_path.exists():
            self._source_combo.addItem(
                f"实测回放 · {self._custom_csv_path.name}",
                ("csv", str(self._custom_csv_path)),
            )

        if RECORDINGS_DIR.exists():
            recent_recs = sorted(
                RECORDINGS_DIR.glob("*.csv"),
                key=lambda p: p.stat().st_mtime,
                reverse=True,
            )[:5]
            for p in recent_recs:
                if self._custom_csv_path is None or p.resolve() != self._custom_csv_path.resolve():
                    self._source_combo.addItem(f"录制回放 · {p.name}", ("csv", str(p)))

        demo_dir = Path(__file__).with_name("demo_data")
        for key, label in NPZ_REPLAYS.items():
            if (demo_dir / f"{key}.npz").exists():
                self._source_combo.addItem(f"实测回放 · {label} (三波长PPG)", ("npz", key))

        base_dir = DEFAULT_CSV_PATH.parent
        for filename, label in SIBLING_DEMOS:
            p = base_dir / filename
            if p.exists() and (self._custom_csv_path is None or p.resolve() != self._custom_csv_path.resolve()):
                self._source_combo.addItem(label, ("csv", str(p)))

        self._source_combo.blockSignals(False)

    def _register_recorded_csv_for_replay(self, csv_path: Path) -> None:
        self._source_combo.blockSignals(True)
        resolved = csv_path.resolve()
        found = -1
        for i in range(self._source_combo.count()):
            d = self._source_combo.itemData(i)
            if d and d[0] == "csv" and Path(d[1]).resolve() == resolved:
                found = i
                break
        if found >= 0:
            self._source_combo.setCurrentIndex(found)
        else:
            self._source_combo.insertItem(0, f"录制回放 · {csv_path.name}", ("csv", str(csv_path)))
            self._source_combo.setCurrentIndex(0)
        self._source_combo.blockSignals(False)

    def _bind_shortcuts(self) -> None:
        QShortcut(QKeySequence(Qt.Key_Space), self, self._on_space_shortcut)
        QShortcut(QKeySequence(Qt.Key_F11), self, self._toggle_fullscreen)

    def _on_space_shortcut(self) -> None:
        if self._mode == "replay":
            self._on_play_clicked()

    def _toggle_fullscreen(self) -> None:
        if self.isFullScreen():
            self.showNormal()
        else:
            self.showFullScreen()

    # ── 双模式切换 (实时采集 / 数据回放) ─────────────────────

    @property
    def current_mode(self) -> str:
        return self._mode

    def set_mode(self, mode: str, auto_play: bool = True) -> None:
        if mode not in ("live", "replay"):
            raise ValueError(f"Unsupported mode: {mode}")
        self._mode = mode

        self._btn_mode_live.blockSignals(True)
        self._btn_mode_replay.blockSignals(True)
        self._btn_mode_live.setChecked(mode == "live")
        self._btn_mode_replay.setChecked(mode == "replay")
        self._btn_mode_live.blockSignals(False)
        self._btn_mode_replay.blockSignals(False)

        if mode == "live":
            self._stop_replay()
            self._mode_stack.setCurrentIndex(0)
            self._replay_bar.setVisible(False)
            self._port_combo.refresh_ports("zh")
            self.clear_buffers()
            self._card_ppg.set_status_hint("")
            self._update_connect_button()
            self._update_record_button()
            self._footer_status.setText("实时串口模式 · 请选择串口后连接")
        else:
            self.stop_recording()
            self._stop_serial()
            self._mode_stack.setCurrentIndex(1)
            self._replay_bar.setVisible(True)
            self._load_selected_replay(auto_play=auto_play)

    # ── 数据回放控制 ─────────────────────────────────────────

    def _load_selected_replay(self, auto_play: bool) -> None:
        data = self._source_combo.currentData()
        if not data:
            self.clear_buffers()
            self._footer_status.setText("未找到默认回放文件，请点击打开 CSV")
            return
        kind, payload = data
        if kind == "csv":
            self.load_csv(Path(payload), auto_play=auto_play)
        elif kind == "npz":
            self._load_npz(payload, auto_play=auto_play)

    def _on_replay_source_changed(self) -> None:
        if self._mode != "replay":
            return
        self._load_selected_replay(auto_play=True)

    def _on_play_clicked(self) -> None:
        if self._replay_playing:
            self._pause_replay()
        else:
            self._start_replay()

    def _update_play_button(self) -> None:
        self._btn_play.setText("暂停" if self._replay_playing else "开始播放")

    def _browse_csv(self) -> None:
        start_dir = (
            str(self._replay_source.path.parent)
            if isinstance(self._replay_source, CsvReplaySource)
            else str(PROJECT_ROOT / "recordings")
        )
        path, _ = QFileDialog.getOpenFileName(
            self, "选择实测 CSV 数据文件", start_dir, "CSV 数据 (*.csv);;所有文件 (*.*)"
        )
        if not path:
            return
        csv_path = Path(path)
        self._register_recorded_csv_for_replay(csv_path)
        self.load_csv(csv_path, auto_play=True)

    def load_csv(self, path: Path, auto_play: bool = True) -> None:
        self._stop_serial()
        self._stop_replay()
        self._replay_source = CsvReplaySource(path)
        self._activate_replay_source(auto_play=auto_play)

    def _load_npz(self, key: str, auto_play: bool = True) -> None:
        self._stop_serial()
        self._stop_replay()
        self._replay_source = NpzReplaySource(key, NPZ_REPLAYS[key])
        self._activate_replay_source(auto_play=auto_play)

    def _activate_replay_source(self, auto_play: bool) -> None:
        src = self._replay_source
        if src is None:
            return
        self.clear_buffers()
        self._replay_index = 0
        self._timeline_slider.blockSignals(True)
        self._timeline_slider.setRange(0, max(src.total_samples - 1, 1))
        self._timeline_slider.setValue(0)
        self._timeline_slider.blockSignals(False)
        self._card_ppg.set_status_hint("" if src.has_ppg else "未采集 PPG")
        self._update_time_label(0.0, src.duration_s)
        self._footer_status.setText("采样率 100 Hz · 60 FPS 平滑渲染")
        if auto_play:
            self._start_replay()
        self._update_play_button()

    def _start_replay(self) -> None:
        if self._replay_source is None:
            return
        if self._replay_index >= self._replay_source.total_samples:
            self._replay_index = 0
            self._clear_wave_state_only()
        self._replay_playing = True
        self._replay_last_wall = time.monotonic()
        self._replay_accum = 0.0
        self._update_play_button()

    def _pause_replay(self) -> None:
        self._replay_playing = False
        self._update_play_button()

    def _stop_replay(self) -> None:
        self._replay_playing = False
        if hasattr(self, "_btn_play"):
            self._update_play_button()

    def _on_speed_changed(self) -> None:
        val = self._speed_combo.currentData()
        if val:
            self._replay_speed = float(val)

    def _on_slider_pressed(self) -> None:
        self._slider_dragging = True

    def _on_slider_moved(self, value: int) -> None:
        if self._replay_source is None:
            return
        fr = self._replay_source.frame(min(value, self._replay_source.total_samples - 1))
        self._update_time_label(fr.t, self._replay_source.duration_s)

    def _on_slider_released(self) -> None:
        self._slider_dragging = False
        self.seek_sample(self._timeline_slider.value())

    def seek_seconds(self, seconds: float) -> None:
        if self._replay_source is None:
            return
        idx = int(round(seconds * SAMPLE_RATE_HZ))
        idx = max(0, min(idx, self._replay_source.total_samples - 1))
        self.seek_sample(idx)

    def seek_sample(self, target_index: int) -> None:
        src = self._replay_source
        if src is None:
            return
        target_index = max(0, min(target_index, src.total_samples - 1))

        init_n = min(BASELINE_LOCK_SAMPLES * 4, src.total_samples)
        init_frames = src.frames[:init_n]
        self._clear_wave_state_only()
        self._ppg_g_base = self._median_finite([f.ppg_green * PPG_ADU_TO_NA for f in init_frames], default=0.0)
        self._ppg_r_base = self._median_finite([f.ppg_red * PPG_ADU_TO_NA for f in init_frames], default=0.0)
        self._ppg_ir_base = self._median_finite([f.ppg_ir * PPG_ADU_TO_NA for f in init_frames], default=0.0)

        warmup = 50
        start = max(0, target_index - int(WINDOW_SECONDS * SAMPLE_RATE_HZ) - warmup)
        for i in range(start, target_index + 1):
            self._ingest_frame(src.frame(i), count_rate=False)

        self._replay_index = target_index + 1
        self._timeline_slider.blockSignals(True)
        self._timeline_slider.setValue(target_index)
        self._timeline_slider.blockSignals(False)
        self._update_time_label(src.frame(target_index).t, src.duration_s)
        self._render_plots()
        self._update_metrics_ui()

    def _advance_replay(self) -> None:
        src = self._replay_source
        if not self._replay_playing or src is None:
            return
        now = time.monotonic()
        dt = min(now - self._replay_last_wall, 0.08)
        self._replay_last_wall = now
        self._replay_accum += dt * SAMPLE_RATE_HZ * self._replay_speed
        steps = int(self._replay_accum)
        if steps <= 0:
            return
        self._replay_accum -= steps

        for _ in range(steps):
            if self._replay_index >= src.total_samples:
                if self._replay_loop:
                    self._replay_index = 0
                    self._clear_wave_state_only()
                else:
                    self._pause_replay()
                    return
            self._ingest_frame(src.frame(self._replay_index), count_rate=True)
            self._replay_index += 1

        if not self._slider_dragging:
            idx = max(0, self._replay_index - 1)
            self._timeline_slider.blockSignals(True)
            self._timeline_slider.setValue(idx)
            self._timeline_slider.blockSignals(False)
            self._update_time_label(src.frame(idx).t, src.duration_s)

    def _update_time_label(self, current_s: float, total_s: float) -> None:
        cm, cs = divmod(max(current_s, 0.0), 60.0)
        tm, ts = divmod(max(total_s, 0.0), 60.0)
        self._time_lbl.setText(f"{int(cm):02d}:{cs:04.1f} / {int(tm):02d}:{ts:04.1f}")

    # ── 实时串口接收与 CSV 录制控制 ──────────────────────────

    def _on_connect_clicked(self) -> None:
        if self._reader is not None:
            self._stop_serial()
        else:
            bind_mac = self._link_combo.currentData() == "wireless"
            self._start_serial(bind_mac=bind_mac)

    def _update_connect_button(self) -> None:
        active = self._reader is not None
        self._btn_connect.setText("断开串口" if active else "连接串口")
        self._btn_connect.setProperty("danger", active)
        self._btn_connect.style().unpolish(self._btn_connect)
        self._btn_connect.style().polish(self._btn_connect)
        self._port_combo.setEnabled(not active)
        self._link_combo.setEnabled(not active)
        self._btn_refresh_ports.setEnabled(not active)

    def _on_record_clicked(self) -> None:
        if self._recorder.is_recording:
            self.stop_recording()
        else:
            self.start_recording()

    def start_recording(self, output_path: Optional[Path] = None) -> Optional[Path]:
        if self._recorder.is_recording:
            return self._recorder.current_path
        if self._reader is None and output_path is None:
            self._footer_status.setText("请先连接串口，再点击开始录制")
            return None
        path = self._recorder.start(output_path)
        self._update_record_button()
        self._footer_status.setText(f"正在录制 · {path.name}")
        return path

    def stop_recording(self) -> Optional[Path]:
        saved = self._recorder.stop()
        self._update_record_button()
        if saved is not None:
            self._register_recorded_csv_for_replay(saved)
            self._footer_status.setText(f"已保存 {saved.name}（可切至回放查看）")
        return saved

    def _update_record_button(self) -> None:
        if not hasattr(self, "_btn_record"):
            return
        rec = self._recorder.is_recording
        self._btn_record.setText("停止录制" if rec else "开始录制")
        self._btn_record.setProperty("recording", rec)
        self._btn_record.style().unpolish(self._btn_record)
        self._btn_record.style().polish(self._btn_record)

    def _start_serial(self, bind_mac: bool) -> None:
        port = self._port_combo.currentData()
        if not port or "No ports" in str(port):
            self._footer_status.setText("未发现可用串口，请插入设备后点击刷新")
            return
        self.clear_buffers()
        self._reader = SerialReader(port, baudrate=115200, bind_mac=bind_mac)
        self._reader.raw_packet_received.connect(self._on_serial_raw_packet)
        self._reader.error_occurred.connect(self._on_serial_error)
        self._reader.connection_changed.connect(self._on_serial_connection_changed)
        self._reader.mac_configured.connect(self._on_mac_configured)
        self._reader.start()
        self._footer_status.setText(f"正在连接 {port}...")
        self._update_connect_button()

    def _stop_serial(self) -> None:
        if self._recorder.is_recording:
            self.stop_recording()
        if self._reader is not None:
            self._reader.stop()
            self._reader = None
        self._live_connected = False
        if hasattr(self, "_btn_connect"):
            self._update_connect_button()
        if self._mode == "live" and hasattr(self, "_footer_status") and not self._footer_status.text().startswith("已保存"):
            self._footer_status.setText("已断开 · 请选择串口后重新连接")

    def _on_serial_connection_changed(self, connected: bool) -> None:
        self._live_connected = connected
        if connected:
            port = self._port_combo.currentData() or ""
            bind_mac = self._link_combo.currentData() == "wireless"
            self._footer_status.setText(f"已打开 {port} · {'正在绑定蓝牙...' if bind_mac else '实时接收中'}")
        else:
            if self._recorder.is_recording:
                self.stop_recording()
            self._reader = None
            self._footer_status.setText("串口已断开")
        self._update_connect_button()

    def _on_mac_configured(self, mac: str, success: bool) -> None:
        if success:
            self._footer_status.setText(f"蓝牙已绑定 {mac.upper()} · 实时接收中")
        else:
            self._footer_status.setText("蓝牙 MAC 绑定失败，请检查接收器")

    def _on_serial_error(self, msg: str) -> None:
        self._footer_status.setText(f"串口异常：{msg[:28]}")

    def _on_serial_raw_packet(self, pkt: RawDataPacket) -> None:
        if self._recorder.is_recording:
            self._recorder.write_packet(pkt)

        t = self._live_sample_count / SAMPLE_RATE_HZ
        self._live_sample_count += 1
        frame = ReplayFrame(
            t=t,
            ut1=pkt.Ut1,
            ut2=pkt.Ut2,
            acc_x=pkt.acc_x,
            acc_y=pkt.acc_y,
            acc_z=pkt.acc_z,
            ppg_green=pkt.ppg_green,
            ppg_red=pkt.ppg_red,
            ppg_ir=pkt.ppg_ir,
        )
        self._ingest_frame(frame, count_rate=True)

    # ── 数据写入与后台去噪 ───────────────────────────────────

    @staticmethod
    def _median_finite(values, default: Optional[float] = 0.0) -> Optional[float]:
        arr = np.asarray(values, dtype=float)
        finite = arr[np.isfinite(arr)]
        if finite.size == 0:
            return default
        return float(np.median(finite))

    def _ingest_frame(self, fr: ReplayFrame, count_rate: bool = True) -> None:
        g_na = fr.ppg_green * PPG_ADU_TO_NA if math.isfinite(fr.ppg_green) else math.nan
        r_na = fr.ppg_red * PPG_ADU_TO_NA if math.isfinite(fr.ppg_red) else math.nan
        ir_na = fr.ppg_ir * PPG_ADU_TO_NA if math.isfinite(fr.ppg_ir) else math.nan
        ut1_f = self._ut1_denoiser.process(fr.ut1)
        ut2_f = self._ut2_denoiser.process(fr.ut2)

        self._buf.append(
            fr.t, fr.ppg_green, g_na, r_na, ir_na,
            ut1_f, ut2_f,
            fr.acc_x, fr.acc_y, fr.acc_z,
        )
        self._dirty = True
        if count_rate:
            self._rate_counter += 1

        if self._ppg_g_base is None and self._buf.size >= BASELINE_LOCK_SAMPLES:
            n = BASELINE_LOCK_SAMPLES
            self._ppg_g_base = self._median_finite(self._buf.ppg_g_na[:n], default=0.0)
            self._ppg_r_base = self._median_finite(self._buf.ppg_r_na[:n], default=0.0)
            self._ppg_ir_base = self._median_finite(self._buf.ppg_ir_na[:n], default=0.0)

    def _clear_wave_state_only(self) -> None:
        self._buf.clear()
        self._ut1_denoiser.reset()
        self._ut2_denoiser.reset()
        self._dirty = False

    def clear_buffers(self) -> None:
        self._clear_wave_state_only()
        self._ppg_g_base = None
        self._ppg_r_base = None
        self._ppg_ir_base = None
        self._live_sample_count = 0
        self._last_hr_text = ""
        self._card_ppg.clear_curves()
        self._card_hf.clear_curves()
        self._card_acc.clear_curves()
        self._metric_ppg.set_value("--")
        self._metric_hf.set_value("--")
        self._metric_acc.set_value("--")
        self._motion_badge.set_state("idle")

    # ── 60 FPS 平滑曲线渲染 + 5 Hz 数值解耦更新 ───────────────

    def _on_frame_tick(self) -> None:
        if self._mode == "replay" and self._replay_playing:
            self._advance_replay()
        if self._dirty:
            self._render_plots()

    def _render_plots(self) -> None:
        if self._buf.size == 0:
            self._dirty = False
            return

        sl = self._buf.tail_slice(VISIBLE_SLICE_SAMPLES)
        t = self._buf.t[sl]
        x_max = max(float(t[-1]), WINDOW_SECONDS)
        x_min = x_max - WINDOW_SECONDS

        g_base = self._ppg_g_base if self._ppg_g_base is not None else 0.0
        r_base = self._ppg_r_base if self._ppg_r_base is not None else 0.0
        ir_base = self._ppg_ir_base if self._ppg_ir_base is not None else 0.0

        d_g = self._buf.ppg_g_na[sl] - g_base
        d_r = self._buf.ppg_r_na[sl] - r_base
        d_ir = self._buf.ppg_ir_na[sl] - ir_base

        self._card_ppg.update_series(t, [d_g, d_r, d_ir], x_min, x_max)
        self._card_hf.update_series(t, self._buf.ut1_filt[sl], self._buf.ut2_filt[sl], x_min, x_max)
        self._card_acc.update_series(
            t, [self._buf.acc_x[sl], self._buf.acc_y[sl], self._buf.acc_z[sl]], x_min, x_max
        )
        self._dirty = False

    def _update_metrics_ui(self) -> None:
        if self._buf.size == 0:
            return
        sl = self._buf.tail_slice(200)

        g_base = self._ppg_g_base if self._ppg_g_base is not None else 0.0
        d_g = self._buf.ppg_g_na[sl] - g_base
        ppg_ptp = _finite_ptp(d_g)
        ppg_cur = _latest_finite(self._buf.ppg_g_na[sl])
        has_ppg_now = ppg_cur is not None and (ppg_cur != 0.0 or ppg_ptp > 0.0)
        self._metric_ppg.set_value(f"{ppg_ptp:.1f}" if has_ppg_now else "--", self._last_hr_text)

        ut1_ptp = _finite_ptp(self._buf.ut1_filt[sl])
        ut2_ptp = _finite_ptp(self._buf.ut2_filt[sl])
        self._metric_hf.set_value(f"{ut1_ptp:.1f} / {ut2_ptp:.1f}")

        ax, ay, az = self._buf.acc_x[sl], self._buf.acc_y[sl], self._buf.acc_z[sl]
        acc_mag = np.sqrt(ax * ax + ay * ay + az * az)
        self._metric_acc.set_value(f"{_finite_ptp(acc_mag):.2f}")

        self._motion_badge.set_state(detect_motion_state(ax, ay, az))

        if self._recorder.is_recording and self._recorder.current_path is not None:
            em, es = divmod(self._recorder.elapsed_s, 60.0)
            self._footer_status.setText(
                f"正在录制 {int(em):02d}:{es:04.1f} · {self._recorder.current_path.name}"
            )

    def _update_periodic_stats(self) -> None:
        self._current_hz = self._rate_counter
        self._rate_counter = 0

        if self._buf.size >= 800:
            sl = self._buf.tail_slice(800)
            arr = self._buf.ppg_g_raw[sl]
            finite = arr[np.isfinite(arr)]
            if finite.size >= 800 and float(np.ptp(finite)) > 0.0:
                est = estimate_green_fft_hr(finite)
                self._last_hr_text = f"{est.bpm:.0f} BPM" if est.ready and est.bpm else ""
            else:
                self._last_hr_text = ""

    def closeEvent(self, event) -> None:
        self._stop_replay()
        self.stop_recording()
        self._stop_serial()
        super().closeEvent(event)


def main() -> None:
    parser = argparse.ArgumentParser(description="多模态生理与运动信号实时监测上位机 (方案 B 暖玉康养三模态版)")
    parser.add_argument(
        "--mode",
        choices=("live", "replay"),
        default=None,
        help="启动工作模式：默认 live (实时采集)，指定 --csv/--npz 时自动进入 replay",
    )
    parser.add_argument("--csv", type=str, default=None, help="指定启动加载的实测 CSV 文件路径")
    parser.add_argument("--npz", type=str, choices=tuple(NPZ_REPLAYS.keys()), default=None, help="加载内置三波长 PPG 实测数据")
    parser.add_argument("--seek", type=float, default=None, help="启动后直接定位到指定秒数")
    parser.add_argument("--paused", action="store_true", help="启动时暂停在目标时刻")
    parser.add_argument("--screenshot", type=str, default=None, help="渲染后导出 PNG 截图并退出")
    args = parser.parse_args()

    pg.setConfigOptions(antialias=True)
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps)
    app = QApplication(sys.argv)
    install_typography()
    app.setFont(mix_font(12, QFont.Normal, compute_ui_scale()))
    app.setStyle("Fusion")

    resolved_mode = args.mode or ("replay" if (args.csv or args.npz or args.seek is not None) else "live")
    csv_path = Path(args.csv) if args.csv else (DEFAULT_CSV_PATH if DEFAULT_CSV_PATH.exists() else None)
    auto_play = not args.paused and args.screenshot is None
    win = PresentationMonitorWindow(initial_csv=csv_path, auto_play=auto_play, initial_mode=resolved_mode)

    if resolved_mode == "replay" and args.npz:
        for i in range(win._source_combo.count()):
            item = win._source_combo.itemData(i)
            if item and tuple(item) == ("npz", args.npz):
                win._source_combo.blockSignals(True)
                win._source_combo.setCurrentIndex(i)
                win._source_combo.blockSignals(False)
                break
        win._load_npz(args.npz, auto_play=auto_play)

    if resolved_mode == "replay" and args.seek is not None:
        win.seek_seconds(args.seek)

    win.show()

    if args.screenshot:
        out_path = Path(args.screenshot)
        out_path.parent.mkdir(parents=True, exist_ok=True)

        def _capture() -> None:
            win._render_plots()
            win._update_metrics_ui()
            app.processEvents()
            win.grab().save(str(out_path))
            app.quit()

        QTimer.singleShot(280, _capture)

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
