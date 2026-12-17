"""Measure simulated device-time to Qt paint completion on the real analyzer UI."""
import argparse
import json
import os
from pathlib import Path
import sys
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "monitor"))

import numpy as np
from PyQt5.QtCore import QTimer
from PyQt5.QtGui import QFont, QFontDatabase
from PyQt5.QtWidgets import QApplication
import pyqtgraph as pg
from signal_analyzer import AnalyzerWindow


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=600)
    parser.add_argument("--screenshot", type=Path)
    args = parser.parse_args()
    if args.seconds < 9:
        parser.error("--seconds must be at least 9")
    app = QApplication([])
    # The Windows offscreen platform has no system font database.
    if sys.platform == "win32" and not QFontDatabase().families():
        fonts = Path(os.environ["WINDIR"]) / "Fonts"
        for name in ("msyh.ttc", "msyhbd.ttc"):
            if QFontDatabase.addApplicationFont(str(fonts / name)) < 0:
                raise RuntimeError(f"Unable to render the UI with {fonts / name}")
        app.setFont(QFont("Microsoft YaHei UI", 10))
    win = AnalyzerWindow()
    win.resize(1360, 800)
    win.show()
    win.source.setCurrentIndex(win.source.findData("sim"))
    win.penalty.setChecked(True)
    wave_indices = {wave.plot: 0 for wave in win.waves}
    spec_indices = {card.plot: 0 for card in win.cards}
    wave_delays, spec_delays, spec_ends = [], [], []
    target = args.seconds * 100
    original = pg.GraphicsView.paintEvent

    def painted(view, event):
        original(view, event)
        if win.sim_origin is None:
            return
        now = time.perf_counter() - win.sim_origin
        if view in wave_indices and win.stream.display:
            wave_indices[view] = round(win.stream.display[-1][0] * 100) + 1
            for sample in range(len(wave_delays) + 1, min(target, min(wave_indices.values())) + 1):
                wave_delays.append(1000 * (now - sample / 100))
        if view in spec_indices and win.end_index is not None:
            spec_indices[view] = win.end_index + 1
            end = min(spec_indices.values())
            if 0 < end <= target and (not spec_ends or end > spec_ends[-1]):
                spec_ends.append(end)
                spec_delays.append(1000 * (now - end / 100))

    pg.GraphicsView.paintEvent = painted
    win.toggle_source()
    if args.screenshot:
        args.screenshot.parent.mkdir(parents=True, exist_ok=True)
        QTimer.singleShot(8500, lambda: win.grab().save(str(args.screenshot)))
    timer = QTimer()

    def finished():
        if (spec_ends and spec_ends[-1] == target) or time.perf_counter() - win.sim_origin > args.seconds + 4:
            app.quit()

    timer.timeout.connect(finished)
    timer.start(50)
    app.exec_()
    pg.GraphicsView.paintEvent = original
    missing = win.stream.quality.missing_count
    win.close()
    wave_p95 = float(np.percentile(wave_delays, 95)) if wave_delays else None
    spec_p95 = float(np.percentile(spec_delays, 95)) if spec_delays else None
    print(json.dumps(dict(seconds=args.seconds, samples_painted=len(wave_delays),
                          spectra_painted=len(spec_delays), missing=missing,
                          wave_p95_ms=wave_p95, spectrum_p95_ms=spec_p95)))
    return 0 if (len(wave_delays) == target and spec_ends == list(range(800, target + 1, 100))
                 and not missing and wave_p95 < 150 and spec_p95 < 250) else 1


if __name__ == "__main__":
    sys.exit(main())
