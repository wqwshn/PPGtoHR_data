"""Windowed dual-reference LMS and spectrum diagnostics for the live monitor."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.signal import find_peaks

SAMPLE_RATE = 100
ANALYSIS_RATE = 25
MAX_MEMORY_MS = 200
MAX_ORDER = round(ANALYSIS_RATE * MAX_MEMORY_MS / 1000)
MU_BASE = 0.010
MU_MIN = 1e-6
WINDOW = 8 * SAMPLE_RATE
FFT_LENGTH = 8192
_FREQ = np.fft.rfftfreq(FFT_LENGTH, 1 / ANALYSIS_RATE)
_BAND = (_FREQ > 0.7) & (_FREQ < 4)
FREQUENCIES = _FREQ[_BAND]
HALF_WIDTH = 0.2


def _standardize(signal):
    centered = signal - signal.mean()
    spread = centered.std(ddof=1)
    return centered / spread if spread > 1e-12 else np.zeros_like(centered)


def _rank_references(ppg, references):
    """Pearson correlations on overlapping samples, without future frames."""
    lags = np.arange(-MAX_ORDER, MAX_ORDER + 1)
    scores = np.zeros((len(lags), references.shape[1]))
    for i, lag in enumerate(lags):
        start = max(0, -lag)
        stop = min(len(ppg), len(ppg) - lag)
        x = ppg[start:stop]
        x = x - x.mean()
        y = references[start + lag:stop + lag]
        y = y - y.mean(axis=0)
        norm = np.linalg.norm(x) * np.linalg.norm(y, axis=0)
        scores[i] = np.abs(np.divide(x @ y, norm, where=norm > 0, out=np.zeros_like(norm)))
    correlations = scores.max(axis=0)
    order = np.argsort(-correlations, kind="stable")
    lag = lags[scores[:, order[0]].argmax()]
    return order, correlations, max(1, -int(lag))


def _lms(reference, desired, taps, lookahead, correlation):
    # Match core.lms_filter: z-score each stage, ACC K=1 inside the closed window.
    u = _standardize(reference[:len(desired) + lookahead])
    d = _standardize(desired)
    error = np.zeros(len(u) - lookahead)
    weights = np.zeros(taps + lookahead)
    step = 2 * max(MU_MIN, MU_BASE - correlation / 100)
    for i in range(taps - 1, len(error)):
        inputs = u[i - taps + 1:i + lookahead + 1][::-1]
        error[i] = d[i] - weights @ inputs
        weights += (step * error[i]) * inputs
    return error


def _ppg_spectrum(signal):
    windowed = (signal - signal.mean()) * np.hamming(len(signal))
    return np.abs(np.fft.rfft(windowed, FFT_LENGTH))[_BAND] * (2 / len(signal))


def _reference_peaks(signal):
    # fft_peaks finds maxima before clipping the band, retaining boundary peaks.
    amp = np.abs(np.fft.rfft(signal, FFT_LENGTH)) * (2 / len(signal))
    indices = find_peaks(amp)[0]
    indices = indices[(_FREQ[indices] > 0.7) & (indices + 1 < 4.0 * FFT_LENGTH / ANALYSIS_RATE)]
    if indices.size:
        indices = indices[amp[indices] > 0.3 * amp[indices].max()]
    indices = indices[np.argsort(-amp[indices], kind="stable")]
    return _FREQ[indices], amp[indices]


def _peaks(amplitudes, ratio=0.15):
    indices = find_peaks(amplitudes)[0]
    if indices.size:
        indices = indices[amplitudes[indices] > amplitudes[indices].max() * ratio]
    return indices[np.argsort(-amplitudes[indices], kind="stable")]


@dataclass(frozen=True)
class PathSpectrum:
    reference: str
    amplitudes: np.ndarray
    centers: tuple[float, ...]
    weights: np.ndarray
    raw_peaks: np.ndarray
    scored_peaks: np.ndarray
    prediction: float | None


def _path(ppg, references, names, lookahead, previous):
    order, correlations, taps = _rank_references(ppg, references)
    residual = _standardize(ppg)
    for index in order:
        if np.ptp(references[:, index]) > 1e-12:
            residual = _lms(references[:, index], residual, taps, lookahead, correlations[index])
    amp = _ppg_spectrum(residual)
    peaks = _peaks(amp)
    best = order[0]
    ref_freq, ref_amp = _reference_peaks(references[:, best])
    centers = []
    weights = np.ones_like(amp)
    if len(peaks) and len(ref_freq) and np.ptp(references[:, best]) > 1e-12:
        fundamental = ref_freq[0]
        centers.append(fundamental)
        harmonic = 2 * fundamental
        if harmonic < 4 and np.any(np.abs(FREQUENCIES[peaks] - harmonic) <= HALF_WIDTH):
            centers.append(harmonic)
        confidence = 1.0
        if len(ref_amp) > 1:
            confidence -= ref_amp[1] / ref_amp[0]
        floor = 1 - max(0.9, confidence) * (1 - 0.4)
        for center in centers:
            distance = np.abs(FREQUENCIES - center) / HALF_WIDTH
            weights = np.minimum(weights, floor + (1 - floor) * distance)
        if previous is not None:
            weights[np.abs(FREQUENCIES - previous) <= 7 / 60] = 1

    scored = amp * weights
    # Rank genuine spectral maxima, avoiding artificial peaks at penalty edges.
    ranked = peaks[np.argsort(-scored[peaks], kind="stable")]
    prediction = None
    if ranked.size:
        preferred = ranked[weights[ranked] == 1]
        pool = preferred if len(preferred) else ranked
        if previous is not None:
            nearby = pool[np.abs(FREQUENCIES[pool] - previous) <= 25 / 60]
            if len(nearby):
                pool = nearby
        prediction = FREQUENCIES[pool[0]]
        if previous is not None and abs(prediction - previous) > 10 / 60:
            prediction = previous + np.sign(prediction - previous) * 7 / 60
    return PathSpectrum(names[best], amp, tuple(centers), weights, peaks[:3], ranked[:3], prediction)


def analyze_window(samples, previous=(None, None)):
    """Input is 200 antialiased rows [PPG, Ut1, Ut2, X, Y, Z] at 25 Hz."""
    return (
        _path(samples[:, 0], samples[:, 1:3], ("Ut1", "Ut2"), 0, previous[0]),
        _path(samples[:, 0], samples[:, 3:6], ("ACC X", "ACC Y", "ACC Z"), 1, previous[1]),
    )
