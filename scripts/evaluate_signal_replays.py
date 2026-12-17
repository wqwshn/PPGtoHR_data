"""Compare unpenalized spectra in all complete 8 s windows of the UI replays."""
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/monitor"))
from analysis_dsp import FREQUENCIES, SAMPLE_RATE, analyze_window
from analysis_replay import REPLAYS, Recording, band_contrast
from analysis_stream import AnalysisStream


def evaluate(key):
    recording = Recording(key)
    stream = AnalysisStream()
    margins, hits = [], []
    for index in range(len(recording.samples)):
        stream.append(recording.packet(index))
        if (index + 1) % SAMPLE_RATE:
            continue
        window = stream.flush()
        if window is None:
            continue
        end, samples = window
        bpm = recording.reference(end)
        pair = analyze_window(samples)
        margins.append([band_contrast(p.amplitudes, bpm) for p in pair])
        hits.append([abs(FREQUENCIES[p.amplitudes.argmax()] * 60 - bpm) <= 10 for p in pair])
    return np.asarray(margins), np.asarray(hits)


if __name__ == "__main__":
    for key in REPLAYS:
        margins, hits = evaluate(key)
        assert np.isfinite(margins).all()
        print(key, len(hits), "HF/ACC median dB", np.median(margins, axis=0).round(2),
              "top hits", hits.sum(axis=0), "HF higher", sum(margins[:, 0] > margins[:, 1]))
