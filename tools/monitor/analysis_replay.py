"""Recorded 100 Hz exercise excerpts and their independent HR references."""
from pathlib import Path

import numpy as np

from analysis_dsp import FREQUENCIES, SAMPLE_RATE, WINDOW
from protocol import RawDataPacket

DEMO_DIR = Path(__file__).with_name("demo_data")
REPLAYS = {"wanju1": "弯举", "kaihe1": "开合跳", "tiaosheng1": "跳绳"}
REPLAYS = {key: label for key, label in REPLAYS.items() if (DEMO_DIR / f"{key}.npz").is_file()}


class Recording:
    def __init__(self, key):
        with np.load(DEMO_DIR / f"{key}.npz") as data:
            self.samples = data["samples"]
            self.truth = data["truth"]

    def packet(self, index):
        u1, u2, x, y, z, green, red, ir = self.samples[index]
        return RawDataPacket(Ut1=u1, Ut2=u2, Uc1=0, Uc2=0, acc_x=x, acc_y=y, acc_z=z,
                             gyro_x=0, gyro_y=0, gyro_z=0, ppg_green=green, ppg_red=red,
                             ppg_ir=ir, sequence=index & 0xffff)

    def reference(self, end_index):
        # Frozen evaluation convention: window center + 5 s on the HR_ref clock.
        t = (end_index + 1 - WINDOW / 2) / SAMPLE_RATE + 5
        return np.interp(t, self.truth[:, 0], self.truth[:, 1], left=np.nan, right=np.nan)


def band_contrast(amplitudes, bpm):
    """Peak amplitude within ±10 bpm relative to the strongest outside."""
    inside = abs(FREQUENCIES * 60 - bpm) <= 10
    if not inside.any() or inside.all():
        return np.nan
    pulse, other = amplitudes[inside].max(), amplitudes[~inside].max()
    return 20 * np.log10(pulse / other) if min(pulse, other) > 0 else np.nan
