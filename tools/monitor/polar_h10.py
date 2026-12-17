"""Polar H10 BLE client, GATT/PMD parsers, simulator, and time-aligned sync recorder.

Follows the official polar-ble-sdk BLE GATT & Polar Measurement Data (PMD) specifications:
  - Standard Heart Rate Service (0x180D / 0x2A37): 1 Hz HR (BPM), RR intervals (1/1024 s), contact flags
  - Standard Battery Service (0x180F / 0x2A19): battery percentage
  - Polar PMD Service (FB005C80-02E7-F387-1CAD-8ACD2D8DF0C8):
      * Control Point (FB005C81-...): start/stop 130 Hz 14-bit ECG streaming
      * Data (FB005C82-...): 24-bit signed little-endian microvolt ECG frames with 64-bit ns timestamps
"""
from __future__ import annotations

import asyncio
import csv
import json
import math
import struct
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Callable, Optional

from PyQt5.QtCore import QObject, QThread, QTimer, pyqtSignal


# ── Polar H10 BLE GATT / PMD UUIDs ───────────────────────────────────────
HR_SERVICE_UUID = "0000180d-0000-1000-8000-00805f9b34fb"
HR_MEASUREMENT_UUID = "00002a37-0000-1000-8000-00805f9b34fb"

BATTERY_SERVICE_UUID = "0000180f-0000-1000-8000-00805f9b34fb"
BATTERY_LEVEL_UUID = "00002a19-0000-1000-8000-00805f9b34fb"

PMD_SERVICE_UUID = "fb005c80-02e7-f387-1cad-8acd2d8df0c8"
PMD_CONTROL_UUID = "fb005c81-02e7-f387-1cad-8acd2d8df0c8"
PMD_DATA_UUID = "fb005c82-02e7-f387-1cad-8acd2d8df0c8"

# PMD protocol constants
PMD_OPCODE_GET_SETTINGS = 0x01
PMD_OPCODE_START = 0x02
PMD_OPCODE_STOP = 0x03
PMD_RESPONSE_CODE = 0xF0

PMD_TYPE_ECG = 0x00
PMD_SETTING_SAMPLE_RATE = 0x00
PMD_SETTING_RESOLUTION = 0x01

PMD_ERROR_SUCCESS = 0x00
PMD_ERROR_ALREADY_IN_STATE = 0x06

POLAR_ECG_SAMPLE_RATE_HZ = 130.0
POLAR_ECG_RESOLUTION_BITS = 14
POLAR_ECG_SAMPLE_PERIOD_NS = 1_000_000_000.0 / POLAR_ECG_SAMPLE_RATE_HZ

# Standard Polar H10 130 Hz / 14-bit ECG start & stop commands
ECG_START_COMMAND = bytes([
    PMD_OPCODE_START,
    PMD_TYPE_ECG,
    PMD_SETTING_SAMPLE_RATE, 0x01, 0x82, 0x00,   # 130 Hz (LE uint16)
    PMD_SETTING_RESOLUTION, 0x01, 0x0E, 0x00,    # 14 bit (LE uint16)
])
ECG_STOP_COMMAND = bytes([PMD_OPCODE_STOP, PMD_TYPE_ECG])
ECG_GET_SETTINGS_COMMAND = bytes([PMD_OPCODE_GET_SETTINGS, PMD_TYPE_ECG])

PMD_ERROR_NAMES: dict[int, str] = {
    0x00: "SUCCESS",
    0x01: "INVALID_OP_CODE",
    0x02: "INVALID_MEASUREMENT_TYPE",
    0x03: "NOT_SUPPORTED",
    0x04: "INVALID_LENGTH",
    0x05: "INVALID_PARAMETER",
    0x06: "ALREADY_IN_STATE",
    0x07: "INVALID_RESOLUTION",
    0x08: "INVALID_SAMPLE_RATE",
    0x09: "INVALID_RANGE",
    0x0A: "INVALID_MTU",
    0x0B: "INVALID_NUMBER_OF_CHANNELS",
    0x0C: "INVALID_STATE",
    0x0D: "DEVICE_IN_CHARGER",
}

POLAR_HR_CSV_HEADER = [
    "Time(s)",
    "HR(BPM)",
    "RR_ms",
    "Contact",
    "SampleIndex",
    "PcMonotonic(s)",
    "WallTime",
]

POLAR_ECG_CSV_HEADER = [
    "Time(s)",
    "ECG(uV)",
    "PolarTimestamp(ns)",
    "RxElapsed(s)",
    "SampleIndex",
]

DEFAULT_DEVICE_CACHE_PATH = (
    Path(__file__).resolve().parents[2] / ".local" / "polar_device.json"
)


# ── Data models ──────────────────────────────────────────────────────────

@dataclass(frozen=True)
class PolarDeviceInfo:
    """Discovered or remembered Polar BLE peripheral."""

    name: str
    address: str
    rssi: Optional[int] = None
    remembered: bool = False

    def display_label(self, lang: str = "zh") -> str:
        base = self.name or self.address
        if self.rssi is not None:
            return f"{base} ({self.rssi} dBm)"
        if self.remembered:
            tag = "上次连接" if lang == "zh" else "Last"
            return f"{base} ({tag})"
        return base


@dataclass(frozen=True)
class PolarHRPacket:
    """Decoded Bluetooth SIG Heart Rate Measurement (0x2A37) notification."""

    bpm: int
    rr_ms: tuple[float, ...]
    contact_supported: bool
    contact_detected: Optional[bool]
    energy_expended_kj: Optional[int]
    rx_monotonic: float
    wall_time: str


@dataclass(frozen=True)
class PolarECGFrame:
    """Decoded Polar PMD ECG notification frame (130 Hz, microvolts)."""

    timestamp_last_ns: int
    frame_type: int
    samples_uv: tuple[int, ...]
    sample_timestamps_ns: tuple[int, ...]
    rx_monotonic: float
    sample_rate_hz: float = POLAR_ECG_SAMPLE_RATE_HZ


@dataclass(frozen=True)
class PolarPMDResponse:
    """Decoded Polar PMD Control Point (FB005C81) response frame."""

    op_code: int
    measurement_type: int
    error_code: int
    more_frames: bool
    payload: bytes

    @property
    def ok(self) -> bool:
        return self.error_code in (PMD_ERROR_SUCCESS, PMD_ERROR_ALREADY_IN_STATE)

    @property
    def error_name(self) -> str:
        return PMD_ERROR_NAMES.get(self.error_code, f"UNKNOWN_0x{self.error_code:02X}")


# ── Pure protocol parsers (BLE-independent, unit-testable) ───────────────

def is_polar_h10_advertisement(
    name: Optional[str],
    service_uuids: Optional[list[str]] = None,
) -> bool:
    """Return True when a BLE advertisement looks like a Polar H10 (or Polar chest strap)."""
    normalized = (name or "").strip().lower()
    if not normalized:
        return False
    if "polar h10" in normalized:
        return True
    if normalized.startswith("polar "):
        uuids = {u.lower() for u in (service_uuids or [])}
        return not uuids or HR_SERVICE_UUID in uuids or PMD_SERVICE_UUID in uuids
    return False


def parse_hr_measurement(
    data: bytes | bytearray,
    *,
    rx_monotonic: Optional[float] = None,
    wall_time: Optional[str] = None,
) -> PolarHRPacket:
    """Parse Bluetooth SIG Heart Rate Measurement (0x2A37) payload."""
    raw = bytes(data)
    if len(raw) < 2:
        raise ValueError(f"HR measurement payload too short: {len(raw)} bytes")

    flags = raw[0]
    hr_uint16 = bool(flags & 0x01)
    contact_bits = (flags >> 1) & 0x03
    energy_present = bool(flags & 0x08)
    rr_present = bool(flags & 0x10)

    offset = 1
    if hr_uint16:
        if len(raw) < offset + 2:
            raise ValueError("HR measurement truncated before 16-bit BPM")
        bpm = struct.unpack_from("<H", raw, offset)[0]
        offset += 2
    else:
        bpm = raw[offset]
        offset += 1

    if contact_bits in (0, 1):
        contact_supported = False
        contact_detected: Optional[bool] = None
    elif contact_bits == 2:
        contact_supported = True
        contact_detected = False
    else:
        contact_supported = True
        contact_detected = True

    energy_kj: Optional[int] = None
    if energy_present:
        if len(raw) < offset + 2:
            raise ValueError("HR measurement truncated before energy expended")
        energy_kj = struct.unpack_from("<H", raw, offset)[0]
        offset += 2

    rr_intervals: list[float] = []
    if rr_present:
        while offset + 2 <= len(raw):
            rr_ticks = struct.unpack_from("<H", raw, offset)[0]
            rr_intervals.append(round(rr_ticks * 1000.0 / 1024.0, 2))
            offset += 2

    return PolarHRPacket(
        bpm=int(bpm),
        rr_ms=tuple(rr_intervals),
        contact_supported=contact_supported,
        contact_detected=contact_detected,
        energy_expended_kj=energy_kj,
        rx_monotonic=time.monotonic() if rx_monotonic is None else float(rx_monotonic),
        wall_time=datetime.now().isoformat(timespec="milliseconds") if wall_time is None else wall_time,
    )


def parse_pmd_control_response(data: bytes | bytearray) -> PolarPMDResponse:
    """Parse a Polar PMD Control Point (FB005C81) response notification."""
    raw = bytes(data)
    if len(raw) < 4:
        raise ValueError(f"PMD control response too short: {len(raw)} bytes")
    if raw[0] != PMD_RESPONSE_CODE:
        raise ValueError(f"Unexpected PMD response prefix: 0x{raw[0]:02X}")
    more = bool(raw[4]) if len(raw) >= 5 else False
    payload = raw[5:] if len(raw) > 5 else b""
    return PolarPMDResponse(
        op_code=raw[1],
        measurement_type=raw[2],
        error_code=raw[3],
        more_frames=more,
        payload=payload,
    )


def build_ecg_start_command(
    sample_rate_hz: int = int(POLAR_ECG_SAMPLE_RATE_HZ),
    resolution_bits: int = POLAR_ECG_RESOLUTION_BITS,
) -> bytes:
    """Build a PMD Start ECG command matching polar-ble-sdk."""
    return struct.pack(
        "<BBBBHBBH",
        PMD_OPCODE_START,
        PMD_TYPE_ECG,
        PMD_SETTING_SAMPLE_RATE,
        1,
        sample_rate_hz,
        PMD_SETTING_RESOLUTION,
        1,
        resolution_bits,
    )


def parse_pmd_ecg_frame(
    data: bytes | bytearray,
    *,
    rx_monotonic: Optional[float] = None,
    sample_rate_hz: float = POLAR_ECG_SAMPLE_RATE_HZ,
) -> PolarECGFrame:
    """Parse a Polar PMD ECG data notification frame (FB005C82).

    Polar H10 ECG frames use measurement type 0x00, 64-bit LE timestamp (ns of last sample),
    frame type 0x00 (uncompressed), and packed 24-bit signed LE samples in microvolts.
    """
    raw = bytes(data)
    if len(raw) < 13:
        raise ValueError(f"PMD ECG frame too short: {len(raw)} bytes")
    measurement_type = raw[0]
    if measurement_type != PMD_TYPE_ECG:
        raise ValueError(f"Expected PMD ECG type 0x00, got 0x{measurement_type:02X}")

    timestamp_last_ns = struct.unpack_from("<Q", raw, 1)[0]
    frame_type = raw[9]
    payload = raw[10:]

    if frame_type != 0x00:
        raise ValueError(f"Unsupported PMD ECG frame type: 0x{frame_type:02X}")
    if len(payload) == 0 or len(payload) % 3 != 0:
        raise ValueError(f"Invalid PMD ECG payload length: {len(payload)} bytes")

    sample_count = len(payload) // 3
    samples = tuple(
        int.from_bytes(payload[i : i + 3], byteorder="little", signed=True)
        for i in range(0, len(payload), 3)
    )
    period_ns = 1_000_000_000.0 / sample_rate_hz
    timestamps = tuple(
        timestamp_last_ns - round((sample_count - 1 - idx) * period_ns)
        for idx in range(sample_count)
    )
    return PolarECGFrame(
        timestamp_last_ns=timestamp_last_ns,
        frame_type=frame_type,
        samples_uv=samples,
        sample_timestamps_ns=timestamps,
        rx_monotonic=time.monotonic() if rx_monotonic is None else float(rx_monotonic),
        sample_rate_hz=sample_rate_hz,
    )


# ── Remembered device cache (.local/polar_device.json) ───────────────────

def load_remembered_polar_device(
    cache_path: Path = DEFAULT_DEVICE_CACHE_PATH,
) -> Optional[PolarDeviceInfo]:
    """Load the last successfully connected Polar H10 from local cache."""
    try:
        if not cache_path.is_file():
            return None
        payload = json.loads(cache_path.read_text(encoding="utf-8"))
        address = str(payload.get("address", "")).strip()
        name = str(payload.get("name", "")).strip()
        if not address:
            return None
        return PolarDeviceInfo(name=name or address, address=address, rssi=None, remembered=True)
    except (OSError, ValueError, TypeError):
        return None


def save_remembered_polar_device(
    device: PolarDeviceInfo,
    cache_path: Path = DEFAULT_DEVICE_CACHE_PATH,
) -> None:
    """Persist the last successfully connected Polar H10 to local cache."""
    cache_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "name": device.name,
        "address": device.address,
        "updated_at": datetime.now().isoformat(timespec="seconds"),
    }
    cache_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


# ── Time-aligned synchronized CSV recorder ───────────────────────────────

class PolarSyncRecorder:
    """Records synchronized Polar H10 HR/RR and 130 Hz ECG companion CSV files.

    Time alignment strategy:
      - Recording starts at `record_start_mono`.
      - When the first accepted STM32 Raw packet (SampleIndex=0) arrives,
        `anchor_raw_start(t_raw0)` sets the shared `t_anchor = t_raw0` and flushes
        any packets buffered during the brief pre-anchor window.
      - `_polar_hr.csv` writes `Time(s) = rx_monotonic - t_anchor` plus `SampleIndex`.
      - `_polar_ecg.csv` anchors each continuous BLE connection segment on its first
        ECG frame (`t_ref = rx_monotonic - t_anchor` at `ts_ref_ns = frame.timestamp_last_ns`),
        then uses Polar H10's internal nanosecond hardware clock for drift-free,
        jitter-free 130 Hz per-sample `Time(s)`.
      - Mid-recording BLE disconnects are logged and trigger clean clock re-anchoring
        on the first ECG frame after reconnect.
    """

    def __init__(
        self,
        hr_path: Path,
        ecg_path: Path,
        *,
        record_start_mono: float,
        device_name: str = "",
        device_address: str = "",
        battery_percent: Optional[int] = None,
        simulated: bool = False,
    ) -> None:
        self.hr_path = Path(hr_path)
        self.ecg_path = Path(ecg_path)
        self._record_start_mono = float(record_start_mono)
        self._device_name = device_name
        self._device_address = device_address
        self._battery_percent = battery_percent
        self._simulated = simulated

        self._t_anchor: Optional[float] = None
        self._ecg_anchor_ts_ns: Optional[int] = None
        self._ecg_anchor_time_s: Optional[float] = None
        self._pending_hr: list[tuple[PolarHRPacket, Optional[int]]] = []
        self._pending_ecg: list[tuple[PolarECGFrame, Optional[int]]] = []
        self._hr_row_count = 0
        self._ecg_row_count = 0
        self._first_hr_time_s: Optional[float] = None
        self._first_ecg_time_s: Optional[float] = None
        self._events: list[dict[str, object]] = []
        self._active = True

        self.hr_path.parent.mkdir(parents=True, exist_ok=True)
        self._hr_file = open(self.hr_path, "x", newline="", encoding="utf-8-sig")
        self._hr_writer = csv.writer(self._hr_file)
        self._hr_writer.writerow(POLAR_HR_CSV_HEADER)
        self._hr_file.flush()

        self._ecg_file = open(self.ecg_path, "x", newline="", encoding="utf-8-sig")
        self._ecg_writer = csv.writer(self._ecg_file)
        self._ecg_writer.writerow(POLAR_ECG_CSV_HEADER)
        self._ecg_file.flush()

    @property
    def is_anchored(self) -> bool:
        return self._t_anchor is not None

    @property
    def hr_row_count(self) -> int:
        return self._hr_row_count

    @property
    def ecg_row_count(self) -> int:
        return self._ecg_row_count

    @property
    def events(self) -> list[dict[str, object]]:
        return list(self._events)

    def anchor_raw_start(self, raw_start_mono: float) -> None:
        """Anchor Polar time axis to the arrival instant of STM32 SampleIndex=0."""
        if not self._active or self._t_anchor is not None:
            return
        self._t_anchor = float(raw_start_mono)
        self._flush_pending()

    def _flush_pending(self) -> None:
        pending_hr = self._pending_hr
        pending_ecg = self._pending_ecg
        self._pending_hr = []
        self._pending_ecg = []
        for pkt, sample_idx in pending_hr:
            self._write_hr(pkt, sample_idx)
        for frame, sample_idx in pending_ecg:
            self._write_ecg(frame, sample_idx)

    def write_hr(self, pkt: PolarHRPacket, sample_index: Optional[int]) -> None:
        if not self._active:
            return
        if self._t_anchor is None:
            self._pending_hr.append((pkt, sample_index))
            return
        self._write_hr(pkt, sample_index)

    def _write_hr(self, pkt: PolarHRPacket, sample_index: Optional[int]) -> None:
        assert self._t_anchor is not None
        elapsed = round(pkt.rx_monotonic - self._t_anchor, 3)
        if self._first_hr_time_s is None:
            self._first_hr_time_s = elapsed
        rr_str = ";".join(f"{rr:.2f}" for rr in pkt.rr_ms)
        contact_val: object = ""
        if pkt.contact_supported and pkt.contact_detected is not None:
            contact_val = 1 if pkt.contact_detected else 0
        self._hr_writer.writerow([
            elapsed,
            pkt.bpm,
            rr_str,
            contact_val,
            "" if sample_index is None else sample_index,
            round(pkt.rx_monotonic, 6),
            pkt.wall_time,
        ])
        self._hr_file.flush()
        self._hr_row_count += 1

    def write_ecg(self, frame: PolarECGFrame, sample_index: Optional[int]) -> None:
        if not self._active:
            return
        if self._t_anchor is None:
            self._pending_ecg.append((frame, sample_index))
            return
        self._write_ecg(frame, sample_index)

    def _write_ecg(self, frame: PolarECGFrame, sample_index: Optional[int]) -> None:
        assert self._t_anchor is not None
        rx_elapsed = round(frame.rx_monotonic - self._t_anchor, 4)
        if self._ecg_anchor_ts_ns is None:
            self._ecg_anchor_ts_ns = frame.timestamp_last_ns
            self._ecg_anchor_time_s = frame.rx_monotonic - self._t_anchor

        assert self._ecg_anchor_time_s is not None
        rows: list[list[object]] = []
        idx_val: object = "" if sample_index is None else sample_index
        for sample_uv, ts_ns in zip(frame.samples_uv, frame.sample_timestamps_ns):
            t_s = self._ecg_anchor_time_s + (ts_ns - self._ecg_anchor_ts_ns) / 1_000_000_000.0
            if t_s < 0.0:
                continue
            t_rounded = round(t_s, 4)
            if self._first_ecg_time_s is None:
                self._first_ecg_time_s = t_rounded
            rows.append([t_rounded, sample_uv, ts_ns, rx_elapsed, idx_val])

        if rows:
            self._ecg_writer.writerows(rows)
            self._ecg_file.flush()
            self._ecg_row_count += len(rows)

    def record_disconnect(self, reason: str = "", now_mono: Optional[float] = None) -> None:
        if not self._active:
            return
        now = time.monotonic() if now_mono is None else float(now_mono)
        ref = self._t_anchor if self._t_anchor is not None else self._record_start_mono
        self._ecg_anchor_ts_ns = None
        self._ecg_anchor_time_s = None
        self._events.append({
            "event": "disconnected",
            "elapsed_s": round(now - ref, 3),
            "reason": reason,
        })

    def record_reconnect(self, now_mono: Optional[float] = None) -> None:
        if not self._active:
            return
        now = time.monotonic() if now_mono is None else float(now_mono)
        ref = self._t_anchor if self._t_anchor is not None else self._record_start_mono
        self._ecg_anchor_ts_ns = None
        self._ecg_anchor_time_s = None
        self._events.append({
            "event": "reconnected",
            "elapsed_s": round(now - ref, 3),
        })

    def close(self) -> dict[str, object]:
        """Flush pending packets (falling back to record start if no Raw packet arrived) and close files."""
        if self._active:
            if self._t_anchor is None:
                self._t_anchor = self._record_start_mono
                self._flush_pending()
            self._active = False
        if self._hr_file:
            self._hr_file.flush()
            self._hr_file.close()
            self._hr_file = None
        if self._ecg_file:
            self._ecg_file.flush()
            self._ecg_file.close()
            self._ecg_file = None
        return self.metadata_summary()

    def metadata_summary(self) -> dict[str, object]:
        raw_anchor_delay = (
            round(self._t_anchor - self._record_start_mono, 6)
            if self._t_anchor is not None
            else None
        )
        return {
            "enabled": True,
            "simulated": self._simulated,
            "device_name": self._device_name,
            "device_address": self._device_address,
            "battery_percent": self._battery_percent,
            "hr_file": self.hr_path.name,
            "ecg_file": self.ecg_path.name,
            "ecg_sample_rate_hz": POLAR_ECG_SAMPLE_RATE_HZ,
            "time_alignment": "anchored to first Raw SampleIndex=0 arrival (fallback: record click monotonic); ECG uses Polar hardware ns clock",
            "raw_anchor_delay_s": raw_anchor_delay,
            "first_hr_time_s": self._first_hr_time_s,
            "first_ecg_time_s": self._first_ecg_time_s,
            "hr_rows": self._hr_row_count,
            "ecg_rows": self._ecg_row_count,
            "connection_events": list(self._events),
        }


# ── Simulated Polar H10 generator (for --simulate / offline testing) ─────

class PolarSimulator(QObject):
    """Generates synthetic Polar H10 1 Hz HR/RR + 130 Hz ECG locked to 72 BPM (1.2 Hz)."""

    hr_received = pyqtSignal(object)   # PolarHRPacket
    ecg_received = pyqtSignal(object)  # PolarECGFrame

    def __init__(self, parent: Optional[QObject] = None, bpm: float = 72.0) -> None:
        super().__init__(parent)
        self._base_bpm = float(bpm)
        self._running = False
        self._sec_step = 0
        self._ecg_sample_counter = 0
        self._sim_ns_origin = 0
        self._hr_timer = QTimer(self)
        self._hr_timer.timeout.connect(self._emit_hr)
        self._ecg_timer = QTimer(self)
        self._ecg_timer.timeout.connect(self._emit_ecg_batch)

    @property
    def running(self) -> bool:
        return self._running

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._sec_step = 0
        self._ecg_sample_counter = 0
        self._sim_ns_origin = int(time.monotonic() * 1_000_000_000)
        # Emit an initial HR + ECG frame immediately so simulated Polar becomes ready right away.
        self._emit_hr()
        self._emit_ecg_batch()
        self._hr_timer.start(1000)
        self._ecg_timer.start(500)  # ~65 samples every 0.5 s = 130 Hz

    def stop(self) -> None:
        self._running = False
        self._hr_timer.stop()
        self._ecg_timer.stop()

    def _emit_hr(self) -> None:
        if not self._running:
            return
        self._sec_step += 1
        bpm = int(round(self._base_bpm + 1.5 * math.sin(self._sec_step * 0.25)))
        rr = round(60000.0 / max(bpm, 40), 2)
        pkt = PolarHRPacket(
            bpm=bpm,
            rr_ms=(rr,),
            contact_supported=True,
            contact_detected=True,
            energy_expended_kj=None,
            rx_monotonic=time.monotonic(),
            wall_time=datetime.now().isoformat(timespec="milliseconds"),
        )
        self.hr_received.emit(pkt)

    def _emit_ecg_batch(self, batch_size: int = 65) -> None:
        if not self._running:
            return
        period_ns = POLAR_ECG_SAMPLE_PERIOD_NS
        samples: list[int] = []
        timestamps: list[int] = []
        freq_hz = self._base_bpm / 60.0
        for _ in range(batch_size):
            t_s = self._ecg_sample_counter / POLAR_ECG_SAMPLE_RATE_HZ
            phase = (t_s * freq_hz) % 1.0
            # Synthetic P-QRS-T morphology in microvolts
            p_wave = 120.0 * math.exp(-((phase - 0.16) / 0.03) ** 2)
            q_wave = -180.0 * math.exp(-((phase - 0.28) / 0.012) ** 2)
            r_wave = 1150.0 * math.exp(-((phase - 0.30) / 0.014) ** 2)
            s_wave = -260.0 * math.exp(-((phase - 0.325) / 0.015) ** 2)
            t_wave = 260.0 * math.exp(-((phase - 0.52) / 0.055) ** 2)
            uv = int(round(p_wave + q_wave + r_wave + s_wave + t_wave))
            ts_ns = self._sim_ns_origin + round(self._ecg_sample_counter * period_ns)
            samples.append(uv)
            timestamps.append(ts_ns)
            self._ecg_sample_counter += 1

        frame = PolarECGFrame(
            timestamp_last_ns=timestamps[-1],
            frame_type=0x00,
            samples_uv=tuple(samples),
            sample_timestamps_ns=tuple(timestamps),
            rx_monotonic=time.monotonic(),
            sample_rate_hz=POLAR_ECG_SAMPLE_RATE_HZ,
        )
        self.ecg_received.emit(frame)


# ── Asynchronous Windows BLE worker (isolated QThread) ───────────────────

def bleak_available() -> bool:
    try:
        import bleak  # noqa: F401
        return True
    except ImportError:
        return False


class PolarScanWorker(QThread):
    """One-shot background BLE scanner filtering Polar H10 devices."""

    devices_found = pyqtSignal(list)  # list[PolarDeviceInfo]
    scan_failed = pyqtSignal(str)

    def __init__(self, timeout: float = 4.0, parent: Optional[QObject] = None) -> None:
        super().__init__(parent)
        self._timeout = float(timeout)

    def run(self) -> None:
        try:
            from bleak import BleakScanner
        except ImportError:
            self.scan_failed.emit("未安装 bleak，请运行 pip install bleak")
            return

        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        try:
            discovered = loop.run_until_complete(
                BleakScanner.discover(timeout=self._timeout, return_adv=True)
            )
            found: list[PolarDeviceInfo] = []
            for device, adv in discovered.values():
                name = device.name or adv.local_name or ""
                if is_polar_h10_advertisement(name, list(adv.service_uuids or [])):
                    found.append(
                        PolarDeviceInfo(
                            name=name,
                            address=device.address,
                            rssi=adv.rssi,
                        )
                    )
            found.sort(
                key=lambda d: (
                    0 if "h10" in d.name.lower() else 1,
                    -(d.rssi if d.rssi is not None else -999),
                )
            )
            self.devices_found.emit(found)
        except Exception as exc:
            self.scan_failed.emit(str(exc))
        finally:
            try:
                loop.close()
            except Exception:
                pass


class PolarBLEWorker(QThread):
    """Persistent background BLE session for Polar H10 HR + 130 Hz ECG streaming.

    Supports automatic reconnect when an unexpected disconnect occurs while active.
    """

    state_changed = pyqtSignal(str, str)        # (state_code, detail_message)
    hr_received = pyqtSignal(object)            # PolarHRPacket
    ecg_received = pyqtSignal(object)           # PolarECGFrame
    battery_received = pyqtSignal(int)          # battery %
    error_occurred = pyqtSignal(str)
    unexpected_disconnect = pyqtSignal(str)
    reconnected = pyqtSignal()

    def __init__(
        self,
        device: PolarDeviceInfo,
        *,
        auto_reconnect: bool = True,
        parent: Optional[QObject] = None,
    ) -> None:
        super().__init__(parent)
        self.device = device
        self._auto_reconnect = auto_reconnect
        self._stop_requested = False
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._stop_event: Optional[asyncio.Event] = None

    def request_stop(self) -> None:
        """Signal the background BLE loop to cleanly stop streaming and disconnect."""
        self._stop_requested = True
        if self._loop is not None and self._stop_event is not None:
            try:
                self._loop.call_soon_threadsafe(self._stop_event.set)
            except RuntimeError:
                pass

    def run(self) -> None:
        try:
            from bleak import BleakClient, BleakScanner
        except ImportError:
            self.error_occurred.emit("未安装 bleak，无法连接 Polar H10")
            self.state_changed.emit("disconnected", "bleak missing")
            return

        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self._loop = loop
        self._stop_event = asyncio.Event()
        if self._stop_requested:
            self._stop_event.set()
        try:
            loop.run_until_complete(self._session_loop(BleakClient, BleakScanner))
        except Exception as exc:
            if not self._stop_requested:
                self.error_occurred.emit(str(exc))
        finally:
            self.state_changed.emit("disconnected", "")
            try:
                loop.close()
            except Exception:
                pass
            self._loop = None
            self._stop_event = None

    async def _session_loop(self, bleak_client_cls, bleak_scanner_cls) -> None:
        assert self._stop_event is not None
        ever_connected = False
        backoff_s = 1.5

        while not self._stop_requested:
            self.state_changed.emit(
                "reconnecting" if ever_connected else "connecting",
                self.device.name or self.device.address,
            )
            disconnected_event = asyncio.Event()
            pmd_response_queue: asyncio.Queue[PolarPMDResponse] = asyncio.Queue()

            def _on_disconnect(_client) -> None:
                if not disconnected_event.is_set():
                    disconnected_event.set()

            def _on_hr(_sender, data: bytearray) -> None:
                try:
                    pkt = parse_hr_measurement(data)
                    self.hr_received.emit(pkt)
                except ValueError:
                    pass

            def _on_pmd_control(_sender, data: bytearray) -> None:
                try:
                    resp = parse_pmd_control_response(data)
                    pmd_response_queue.put_nowait(resp)
                except ValueError:
                    pass

            def _on_pmd_data(_sender, data: bytearray) -> None:
                try:
                    frame = parse_pmd_ecg_frame(data)
                    self.ecg_received.emit(frame)
                except ValueError:
                    pass

            def _on_battery(_sender, data: bytearray) -> None:
                if data:
                    self.battery_received.emit(int(data[0]))

            target = self.device.address
            try:
                # Try resolving fresh BLEDevice by address first on Windows for faster reliable connect
                resolved = await bleak_scanner_cls.find_device_by_address(
                    self.device.address, timeout=4.0
                )
                if resolved is not None:
                    target = resolved
            except Exception:
                target = self.device.address

            if self._stop_requested:
                break

            client = bleak_client_cls(
                target,
                disconnected_callback=_on_disconnect,
                timeout=12.0,
            )
            try:
                await client.connect()
                if self._stop_requested:
                    await client.disconnect()
                    break

                # Read battery level (best-effort)
                try:
                    bat_raw = await client.read_gatt_char(BATTERY_LEVEL_UUID)
                    if bat_raw:
                        self.battery_received.emit(int(bat_raw[0]))
                    try:
                        await client.start_notify(BATTERY_LEVEL_UUID, _on_battery)
                    except Exception:
                        pass
                except Exception:
                    pass

                # Subscribe to standard HR + RR stream
                await client.start_notify(HR_MEASUREMENT_UUID, _on_hr)

                # Subscribe to PMD Control Point & Data, then start 130 Hz ECG stream
                await client.start_notify(PMD_CONTROL_UUID, _on_pmd_control)
                await client.start_notify(PMD_DATA_UUID, _on_pmd_data)
                await client.write_gatt_char(
                    PMD_CONTROL_UUID, ECG_START_COMMAND, response=True
                )

                # Wait briefly for matching PMD Control Point confirmation
                deadline = time.monotonic() + 3.0
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    try:
                        resp = await asyncio.wait_for(
                            pmd_response_queue.get(), timeout=remaining
                        )
                    except asyncio.TimeoutError:
                        break
                    if (
                        resp.op_code == PMD_OPCODE_START
                        and resp.measurement_type == PMD_TYPE_ECG
                    ):
                        if not resp.ok:
                            raise RuntimeError(
                                f"Polar PMD ECG 启动被拒绝: {resp.error_name}"
                            )
                        break

                if ever_connected:
                    self.reconnected.emit()
                ever_connected = True
                backoff_s = 1.5
                self.state_changed.emit("connected", self.device.name or self.device.address)

                # Wait until either user requests stop or peripheral drops unexpectedly
                stop_task = asyncio.create_task(self._stop_event.wait())
                disc_task = asyncio.create_task(disconnected_event.wait())
                done, pending = await asyncio.wait(
                    {stop_task, disc_task}, return_when=asyncio.FIRST_COMPLETED
                )
                for task in pending:
                    task.cancel()

                if self._stop_requested:
                    try:
                        if client.is_connected:
                            await client.write_gatt_char(
                                PMD_CONTROL_UUID, ECG_STOP_COMMAND, response=True
                            )
                            await client.stop_notify(PMD_DATA_UUID)
                            await client.stop_notify(PMD_CONTROL_UUID)
                            await client.stop_notify(HR_MEASUREMENT_UUID)
                    except Exception:
                        pass
                    try:
                        if client.is_connected:
                            await client.disconnect()
                    except Exception:
                        pass
                    break

                # Unexpected disconnect
                self.unexpected_disconnect.emit("BLE connection lost")
                if not self._auto_reconnect:
                    break
            except Exception as exc:
                try:
                    if client.is_connected:
                        await client.disconnect()
                except Exception:
                    pass
                if self._stop_requested:
                    break
                if not ever_connected:
                    self.error_occurred.emit(str(exc))
                    break
                self.error_occurred.emit(str(exc))

            # Exponential backoff before auto-reconnect retry
            try:
                await asyncio.wait_for(self._stop_event.wait(), timeout=backoff_s)
                break
            except asyncio.TimeoutError:
                backoff_s = min(backoff_s * 1.5, 6.0)


# ── UI-friendly state & lifecycle manager ────────────────────────────────

class PolarManager(QObject):
    """Coordinates Polar H10 BLE scan, connection, readiness, simulation, and signals."""

    state_changed = pyqtSignal(str, str)        # ("disconnected"|"connecting"|"connected"|"reconnecting"|"simulated", detail)
    devices_updated = pyqtSignal(list)          # list[PolarDeviceInfo]
    hr_updated = pyqtSignal(object)             # PolarHRPacket
    ecg_updated = pyqtSignal(object)            # PolarECGFrame
    battery_updated = pyqtSignal(int)
    readiness_changed = pyqtSignal(bool)
    error_occurred = pyqtSignal(str)
    unexpected_disconnect = pyqtSignal(str)
    reconnected = pyqtSignal()

    def __init__(
        self,
        *,
        cache_path: Path = DEFAULT_DEVICE_CACHE_PATH,
        parent: Optional[QObject] = None,
    ) -> None:
        super().__init__(parent)
        self._cache_path = cache_path
        self._scan_worker: Optional[PolarScanWorker] = None
        self._ble_worker: Optional[PolarBLEWorker] = None
        self._simulator = PolarSimulator(self)
        self._simulator.hr_received.connect(self._on_hr)
        self._simulator.ecg_received.connect(self._on_ecg)

        self._state = "disconnected"
        self._detail = ""
        self._simulated = False
        self._active_device: Optional[PolarDeviceInfo] = None
        self._devices: list[PolarDeviceInfo] = []
        self._hr_seen = False
        self._ecg_seen = False
        self._ready = False
        self._last_hr: Optional[PolarHRPacket] = None
        self._battery: Optional[int] = None
        self._ecg_packet_count = 0

        remembered = load_remembered_polar_device(self._cache_path)
        if remembered is not None:
            self._devices.append(remembered)

    @property
    def state(self) -> str:
        return self._state

    @property
    def is_connected(self) -> bool:
        return self._state in ("connected", "simulated")

    @property
    def is_simulated(self) -> bool:
        return self._simulated

    @property
    def is_ready(self) -> bool:
        return self._ready

    @property
    def hr_seen(self) -> bool:
        return self._hr_seen

    @property
    def ecg_seen(self) -> bool:
        return self._ecg_seen

    @property
    def last_hr(self) -> Optional[PolarHRPacket]:
        return self._last_hr

    @property
    def battery_percent(self) -> Optional[int]:
        return self._battery

    @property
    def active_device(self) -> Optional[PolarDeviceInfo]:
        return self._active_device

    @property
    def devices(self) -> list[PolarDeviceInfo]:
        return list(self._devices)

    @property
    def is_scanning(self) -> bool:
        return self._scan_worker is not None and self._scan_worker.isRunning()

    def start_scan(self, timeout: float = 4.0) -> bool:
        if self.is_scanning or self._ble_worker is not None:
            return False
        self._scan_worker = PolarScanWorker(timeout=timeout, parent=self)
        self._scan_worker.devices_found.connect(self._on_scan_finished)
        self._scan_worker.scan_failed.connect(self._on_scan_failed)
        self._scan_worker.finished.connect(self._clear_scan_worker)
        self._scan_worker.start()
        return True

    def _clear_scan_worker(self) -> None:
        if self._scan_worker is not None:
            self._scan_worker.deleteLater()
            self._scan_worker = None

    def _on_scan_finished(self, devices: list[PolarDeviceInfo]) -> None:
        # Preserve remembered device at bottom if not found in current scan
        remembered = load_remembered_polar_device(self._cache_path)
        merged = list(devices)
        if remembered is not None and all(
            d.address.lower() != remembered.address.lower() for d in merged
        ):
            merged.append(remembered)
        self._devices = merged
        self.devices_updated.emit(list(self._devices))

    def _on_scan_failed(self, msg: str) -> None:
        self.error_occurred.emit(msg)
        self.devices_updated.emit(list(self._devices))

    def connect_device(self, device: PolarDeviceInfo) -> None:
        self.disconnect_device()
        self._simulated = False
        self._active_device = device
        self._reset_stream_flags()
        worker = PolarBLEWorker(device, auto_reconnect=True, parent=self)
        worker.state_changed.connect(self._on_worker_state)
        worker.hr_received.connect(self._on_hr)
        worker.ecg_received.connect(self._on_ecg)
        worker.battery_received.connect(self._on_battery)
        worker.error_occurred.connect(self.error_occurred)
        worker.unexpected_disconnect.connect(self._on_unexpected_disconnect)
        worker.reconnected.connect(self._on_reconnected)
        worker.finished.connect(self._on_worker_finished)
        self._ble_worker = worker
        worker.start()

    def start_simulation(self, bpm: float = 72.0) -> None:
        if self._ble_worker is not None:
            return  # Real BLE connection takes precedence over simulated Polar
        self._simulator.stop()
        self._simulated = True
        self._active_device = PolarDeviceInfo(
            name="Polar H10 SIM", address="SIM:POLAR:H10", rssi=-45
        )
        self._reset_stream_flags()
        self._battery = 100
        self._set_state("simulated", "Polar H10 SIM")
        self.battery_updated.emit(100)
        self._simulator._base_bpm = float(bpm)
        self._simulator.start()

    def stop_simulation(self) -> None:
        if not self._simulated:
            return
        self._simulator.stop()
        self._simulated = False
        self._active_device = None
        self._battery = None
        self._reset_stream_flags()
        self._set_state("disconnected", "")

    def disconnect_device(self) -> None:
        if self._simulated:
            self.stop_simulation()
        if self._ble_worker is not None:
            worker = self._ble_worker
            self._ble_worker = None
            worker.request_stop()
            worker.wait(4000)
            worker.deleteLater()
        self._active_device = None
        self._battery = None
        self._reset_stream_flags()
        self._set_state("disconnected", "")

    def cleanup(self) -> None:
        if self._scan_worker is not None and self._scan_worker.isRunning():
            self._scan_worker.wait(1500)
        self.disconnect_device()

    def _reset_stream_flags(self) -> None:
        self._hr_seen = False
        self._ecg_seen = False
        self._last_hr = None
        self._ecg_packet_count = 0
        self._set_ready(False)

    def _set_ready(self, ready: bool) -> None:
        if self._ready != ready:
            self._ready = ready
            self.readiness_changed.emit(ready)

    def _set_state(self, state: str, detail: str) -> None:
        self._state = state
        self._detail = detail
        self.state_changed.emit(state, detail)

    def _on_worker_state(self, state: str, detail: str) -> None:
        if state == "connected" and self._active_device is not None:
            try:
                save_remembered_polar_device(self._active_device, self._cache_path)
            except OSError:
                pass
        elif state in ("disconnected", "reconnecting"):
            self._hr_seen = False
            self._ecg_seen = False
            self._set_ready(False)
        self._set_state(state, detail)

    def _on_worker_finished(self) -> None:
        worker = self.sender()
        if worker is self._ble_worker:
            self._ble_worker = None
            self._active_device = None
            self._battery = None
            self._reset_stream_flags()
            self._set_state("disconnected", "")

    def _on_hr(self, pkt: PolarHRPacket) -> None:
        self._last_hr = pkt
        self._hr_seen = True
        self.hr_updated.emit(pkt)
        self._refresh_readiness()

    def _on_ecg(self, frame: PolarECGFrame) -> None:
        self._ecg_seen = True
        self._ecg_packet_count += 1
        self.ecg_updated.emit(frame)
        self._refresh_readiness()

    def _on_battery(self, level: int) -> None:
        self._battery = level
        self.battery_updated.emit(level)

    def _on_unexpected_disconnect(self, reason: str) -> None:
        self._hr_seen = False
        self._ecg_seen = False
        self._set_ready(False)
        self.unexpected_disconnect.emit(reason)

    def _on_reconnected(self) -> None:
        self.reconnected.emit()

    def _refresh_readiness(self) -> None:
        ready = self.is_connected and self._hr_seen and self._ecg_seen
        self._set_ready(ready)
