"""Device-time buffering, causal filters and deterministic 100 Hz simulation."""
from __future__ import annotations

from collections import deque
from math import pi, sin

import numpy as np
from scipy.signal import butter, cheby1, sosfilt, sosfilt_zi

from analysis_dsp import SAMPLE_RATE, WINDOW
from protocol import RawDataPacket
from raw_quality import RawQualityStats
from raw_data_panel import PPG_ADU_TO_NA


class StreamingFilter:
    def __init__(self, sos):
        self.sos = sos
        self.initial = sosfilt_zi(sos)
        self.state = None

    def apply(self, block):
        if self.state is None:
            self.state = self.initial[:, :, None] * block[0]
        filtered, self.state = sosfilt(self.sos, block, axis=0, zi=self.state)
        return filtered


class AnalysisStream:
    def __init__(self, channel="green"):
        self.channel = channel
        self.quality = RawQualityStats()
        self.generation = 0
        self.display = deque(maxlen=WINDOW + 1)
        self.pending = []
        self.restart_segment()

    def restart_segment(self):
        self.generation += 1
        self.contiguous = 0
        self.window = deque(maxlen=WINDOW // 4)
        self.raw_window = deque(maxlen=WINDOW)
        self.pending.clear()
        self.filters = [
            StreamingFilter(butter(4, band, fs=SAMPLE_RATE, btype="bandpass", output="sos"))
            for band in ((0.5, 5), (0.1, 5), (0.5, 10))
        ]
        self.antialias = StreamingFilter(cheby1(8, 0.05, 10, fs=SAMPLE_RATE, output="sos"))

    def append(self, packet):
        missing = self.quality.observe(packet.sequence)
        if not self.quality.latest_sequence_observation.accepted:
            return
        index = self.quality.expected_count - 1
        if missing:
            # Flush the real samples before the break, then discard their FFT history.
            self.flush()
            self.restart_segment()
            self.display.append([float(index - 1) / SAMPLE_RATE, *([np.nan] * 12)])
        self.pending.append((index, getattr(packet, "ppg_" + self.channel) * PPG_ADU_TO_NA,
                             packet.Ut1, packet.Ut2, packet.acc_x, packet.acc_y, packet.acc_z))

    def flush(self):
        """Consume arrivals in blocks; yield only the newest complete window."""
        if not self.pending:
            return None
        rows = np.asarray(self.pending, dtype=float)
        self.pending.clear()
        raw = rows[:, 1:]
        shared = self.filters[0].apply(raw)
        hf = self.filters[1].apply(raw[:, 1:3])
        acc = self.filters[2].apply(raw[:, 3:])
        filtered = np.column_stack((shared[:, 0], hf, acc))
        display = np.column_stack((rows[:, 0] / SAMPLE_RATE, raw, filtered))
        self.display.extend(display)
        analysis = self.antialias.apply(shared)
        result = None
        for row, values, original in zip(rows, analysis, raw):
            self.contiguous += 1
            self.raw_window.append(original)
            if self.contiguous % 4 == 0:
                self.window.append(values)
            if self.contiguous >= WINDOW and self.contiguous % SAMPLE_RATE == 0:
                samples = np.array(self.window)
                # A held or disabled sensor must not turn a filter tail into a peak.
                flat = np.ptp(np.asarray(self.raw_window), axis=0) == 0
                samples[:, flat] = 0
                result = (int(row[0]), samples)
        return result


def simulation_packet(index: int) -> RawDataPacket:
    t = index / SAMPLE_RATE
    pulse = sin(2 * pi * 1.25 * t)
    thermal = sin(2 * pi * 1.65 * t)
    harmonic = sin(2 * pi * 3.30 * t)
    movement = sin(2 * pi * 2.20 * t)
    light = 850 * pulse + 940 * thermal + 760 * movement + 310 * harmonic
    return RawDataPacket(
        Ut1=1260 + 7 * thermal, Ut2=1630 + 2 * thermal + sin(2 * pi * 0.8 * t),
        Uc1=600, Uc2=800, acc_x=0.31 * movement, acc_y=0.06 * movement + 0.04 * pulse,
        acc_z=1 + 0.02 * sin(2 * pi * 0.9 * t), gyro_x=0, gyro_y=0, gyro_z=0,
        ppg_green=82000 + light, ppg_red=65000 + 0.7 * light,
        ppg_ir=73000 + 0.85 * light, sequence=index & 0xFFFF,
    )
