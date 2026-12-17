"""Raw recording metadata validation and algorithm-compatible file naming."""
from __future__ import annotations

import re
from dataclasses import dataclass
from datetime import date
from pathlib import Path


MOTION_SCENARIOS: tuple[tuple[str, str], ...] = (
    ("波比跳", "bobi"),
    ("敲键盘", "jianpan"),
    ("开合跳", "kaihe"),
    ("拳击", "quanji"),
    ("跑步", "run"),
    ("跳绳", "tiaosheng"),
    ("握力", "woli"),
    ("写字", "xiezi"),
    ("俯卧撑", "fuwo"),
    ("弯举", "wanju"),
    ("静息", "rest"),
    ("仰卧起坐", "yangwo"),
    ("快速出拳", "quanji"),
    ("高抬腿", "gaotai"),
)
SIGNAL_SCENARIOS: tuple[tuple[str, str], ...] = (
    ("开机", "kaiji"),
    ("温漂测试", "wenpiao"),
    ("接近度/接触压力测试（上到下：接触压力→接近度）", "PnP_down"),
    ("接近度/接触压力测试（下到上：接近度→接触压力）", "PnP_up"),
    ("滑移测试", "huayi"),
)
PATTERN_RECOGNITION_SCENARIOS: tuple[tuple[str, str, str], ...] = (
    ("静息放松", "Resting", "RST"),
    ("握力计", "Handgrip", "HG"),
    ("单手刷手机", "Smartphone scrolling", "SPS"),
    ("敲键盘", "Typing", "TYP"),
    ("执笔写字", "Handwriting", "HW"),
    ("用鼠标", "Mouse operating", "MO"),
    ("腕部背伸掌屈", "Wrist extension–flexion", "WEF"),
    ("拧瓶盖", "Bottle-cap twisting", "BCT"),
    ("跑步", "Running", "RUN"),
    ("开合跳", "Jumping jacks", "JJ"),
    ("跳绳", "Rope skipping", "RS"),
)
SPORT_HR_SCENARIOS: tuple[tuple[str, str], ...] = (
    ("力量训练（手部弯曲类）", "strength"),
    ("跳绳", "rope"),
    ("HIIT", "hiit"),
    ("跑步", "run"),
    ("静息基线 / 试采", "rest"),
)
SCENARIO_OPTIONS = MOTION_SCENARIOS + SIGNAL_SCENARIOS + tuple(
    (label, token) for label, _, token in PATTERN_RECOGNITION_SCENARIOS
)
_SCENARIO_TOKENS = frozenset(
    token for _, token in (SCENARIO_OPTIONS + SPORT_HR_SCENARIOS)
)
_SIGNAL_TOKENS = frozenset(token for _, token in SIGNAL_SCENARIOS)
_PATTERN_RECOGNITION_TOKENS = frozenset(token for _, _, token in PATTERN_RECOGNITION_SCENARIOS)
_SPORT_HR_TOKENS = frozenset(token for _, token in SPORT_HR_SCENARIOS)
_SUBJECT_RE = re.compile(r"^[A-Z]{1,8}$")


def is_signal_scenario(token: str) -> bool:
    return token in _SIGNAL_TOKENS


def is_pattern_recognition_scenario(token: str) -> bool:
    return token in _PATTERN_RECOGNITION_TOKENS


@dataclass(frozen=True)
class RecordingMetadata:
    """The user-selected metadata for one Raw recording."""

    save_root: Path
    scenario_token: str
    trial: int
    subject: str
    record_date: date
    subdir: str = ""


@dataclass(frozen=True)
class RecordingPaths:
    """All paths derived from one recording metadata value."""

    directory: Path
    raw_path: Path
    status_path: Path
    marker_path: Path
    polar_hr_path: Path = Path()
    polar_ecg_path: Path = Path()

    def __post_init__(self) -> None:
        if self.polar_hr_path == Path():
            object.__setattr__(
                self,
                "polar_hr_path",
                self.raw_path.with_name(f"{self.raw_path.stem}_polar_hr{self.raw_path.suffix}"),
            )
        if self.polar_ecg_path == Path():
            object.__setattr__(
                self,
                "polar_ecg_path",
                self.raw_path.with_name(f"{self.raw_path.stem}_polar_ecg{self.raw_path.suffix}"),
            )


def validate_metadata(metadata: RecordingMetadata) -> None:
    """Raise ValueError when metadata cannot produce a safe record name."""
    if not metadata.save_root:
        raise ValueError("保存根目录不能为空")
    if metadata.scenario_token not in _SCENARIO_TOKENS:
        raise ValueError("实验场景无效")
    if not isinstance(metadata.trial, int) or isinstance(metadata.trial, bool) or metadata.trial < 1:
        raise ValueError("实验编号必须是正整数")
    if not is_signal_scenario(metadata.scenario_token) and not _SUBJECT_RE.fullmatch(metadata.subject):
        raise ValueError("受试者缩写必须为 1–8 位大写 ASCII 字母")
    if not isinstance(metadata.record_date, date):
        raise ValueError("实验日期无效")


def build_recording_paths(metadata: RecordingMetadata) -> RecordingPaths:
    """Build the Raw CSV family paths without creating any filesystem entries."""
    validate_metadata(metadata)
    if is_signal_scenario(metadata.scenario_token):
        day = metadata.record_date.strftime("%Y%m%d")
        root = Path(metadata.save_root)
        if metadata.subdir:
            root = root / metadata.subdir
        directory = root / day
        stem = f"{metadata.scenario_token}{metadata.trial}_{day}"
    else:
        day = metadata.record_date.strftime("%m%d")
        root = Path(metadata.save_root)
        if metadata.subdir:
            root = root / metadata.subdir
        elif is_pattern_recognition_scenario(metadata.scenario_token):
            root = root / "pattern_recognition"
        directory = root / f"{day}-{metadata.subject}"
        stem = f"{metadata.scenario_token}{metadata.trial}_{metadata.subject}_{day}"
    raw_path = directory / f"{stem}.csv"
    return RecordingPaths(
        directory=directory,
        raw_path=raw_path,
        status_path=directory / f"{stem}_status.csv",
        marker_path=directory / f"{stem}_markers.csv",
        polar_hr_path=directory / f"{stem}_polar_hr.csv",
        polar_ecg_path=directory / f"{stem}_polar_ecg.csv",
    )


def suggest_next_trial(metadata: RecordingMetadata) -> int:
    """Return one greater than the highest matching main Raw file trial."""
    paths = build_recording_paths(metadata)
    if not paths.directory.is_dir():
        return 1
    prefix = f"{metadata.scenario_token}{metadata.trial}"
    suffix = paths.raw_path.name[len(prefix):]
    pattern = re.compile(
        rf"^{re.escape(metadata.scenario_token)}(\d+){re.escape(suffix)}$"
    )
    trials = [
        int(match.group(1))
        for path in paths.directory.iterdir()
        if path.is_file() and (match := pattern.fullmatch(path.name))
    ]
    return max(trials, default=0) + 1


def ensure_recording_available(paths: RecordingPaths) -> None:
    """Raise FileExistsError if any member of the recording family exists."""
    for path in (
        paths.raw_path,
        paths.status_path,
        paths.marker_path,
        paths.polar_hr_path,
        paths.polar_ecg_path,
        paths.raw_path.with_name(paths.raw_path.stem + "_processing.json"),
        paths.raw_path.with_name(paths.raw_path.stem + "_rf_events.csv"),
    ):
        if path.exists():
            raise FileExistsError(f"录制文件已存在: {path}")
