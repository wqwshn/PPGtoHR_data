"""Sport-HR dedicated collection protocol, offline pinyin initials, and subject registry.

All user-facing labels remain neutral and compliant with subject-facing privacy rules.
"""
from __future__ import annotations

import csv
import re
from bisect import bisect_right
from dataclasses import dataclass
from datetime import date, datetime
from pathlib import Path
from typing import Optional

from recording_naming import RecordingMetadata, build_recording_paths

SPORT_HR_SUBDIR = "sport_hr"
SUBJECT_REGISTRY_FILENAME = "subjects_registry.csv"

# GB2312 Level-1 (0xB0A1..0xD7F9, 3755 common Hanzi) phonetic boundary table.
_GB2312_BOUNDARIES: tuple[int, ...] = (
    0xB0A1, 0xB0C5, 0xB2C1, 0xB4EE, 0xB6EA, 0xB7A2, 0xB8C1, 0xB9FE,
    0xBBF7, 0xBFA6, 0xC0AC, 0xC2E8, 0xC4C3, 0xC5B6, 0xC5BE, 0xC6DA,
    0xC8BB, 0xC8F6, 0xCBFA, 0xCDDA, 0xCEF4, 0xD1B9, 0xD4D1,
)
_GB2312_LETTERS: str = "ABCDEFGHJKLMNOPQRSTWXYZ"

# Surname polyphone overrides applied only at index 0 of a Chinese name.
_SURNAME_INITIAL_OVERRIDES: dict[str, str] = {
    "曾": "Z",
    "单": "S",
    "仇": "Q",
    "查": "Z",
    "解": "X",
    "区": "O",
    "朴": "P",
    "繁": "P",
    "柏": "B",
    "沈": "S",
    "任": "R",
    "乐": "Y",
    "种": "C",
    "盖": "G",
    "缪": "M",
    "冼": "X",
    "翟": "Z",
    "尉": "Y",
    "覃": "Q",
    "折": "S",
    "秘": "B",
    "员": "Y",
    "纪": "J",
    "华": "H",
    "盛": "S",
    "重": "C",
    "贾": "J",
    "齐": "Q",
    "肖": "X",
    "陆": "L",
    "俞": "Y",
    "於": "Y",
    "都": "D",
    "宁": "N",
    "过": "G",
    "谌": "C",
    "乜": "N",
    "晁": "C",
    "阚": "K",
    "那": "N",
}

# Common Level-2 (outside 0xB0A1..0xD7F9) surnames and given-name characters.
_EXTRA_CHAR_INITIALS: dict[str, str] = {
    # Common surnames outside GB2312 level-1
    "闫": "Y", "阎": "Y", "窦": "D", "闵": "M", "晏": "Y", "褚": "C",
    "滕": "T", "靳": "J", "阙": "Q", "岑": "C", "邱": "Q", "邵": "S",
    "邹": "Z", "喻": "Y", "樊": "F", "邬": "W", "龚": "G", "裴": "P",
    "荀": "X", "嵇": "J", "芮": "R", "甄": "Z", "翟": "Z", "邢": "X",
    "庞": "P", "郝": "H", "耿": "G", "骆": "L", "倪": "N", "戚": "Q",
    "奚": "X", "酆": "F", "鲍": "B", "殷": "Y", "卞": "B", "穆": "M",
    "萧": "X", "湛": "Z", "祁": "Q", "狄": "D", "臧": "Z", "戴": "D",
    "阮": "R", "娄": "L", "刁": "D", "霍": "H", "虞": "Y", "昝": "Z",
    "裘": "Q", "缪": "M", "贲": "B", "郁": "Y", "钮": "N", "羿": "Y",
    "汲": "J", "邴": "B", "糜": "M", "隗": "W", "宓": "M", "郗": "X",
    "栾": "L", "钭": "T", "詹": "Z", "韶": "S", "郜": "G", "蓟": "J",
    "邰": "T", "鄂": "E", "蔺": "L", "胥": "X", "莘": "S", "逄": "P",
    "姬": "J", "冉": "R", "郦": "L", "濮": "P", "扈": "H", "郏": "J",
    "瞿": "Q", "茹": "R", "宦": "H", "廖": "L", "庾": "Y", "暨": "J",
    "殳": "S", "夔": "K", "厍": "S", "晁": "C", "敖": "A", "訾": "Z",
    "阚": "K", "毋": "W", "乜": "N", "蒯": "K", "竺": "Z", "逯": "L",
    "桓": "H", "覃": "Q", "佟": "T", "冼": "X", "谌": "C", "於": "Y",
    # Common given-name characters outside GB2312 level-1
    "梓": "Z", "轩": "X", "涵": "H", "睿": "R", "宸": "C", "昊": "H",
    "煜": "Y", "铭": "M", "熙": "X", "彤": "T", "萱": "X", "琪": "Q",
    "瑶": "Y", "琳": "L", "璇": "X", "璐": "L", "瑾": "J", "瑜": "Y",
    "玮": "W", "琦": "Q", "玥": "Y", "珺": "J", "璟": "J", "珏": "J",
    "琰": "Y", "皓": "H", "晟": "S", "昱": "Y", "晞": "X", "曦": "X",
    "昕": "X", "昀": "Y", "晔": "Y", "晗": "H", "晖": "H", "祺": "Q",
    "鑫": "X", "淼": "M", "垚": "Y", "焱": "Y", "喆": "Z", "奕": "Y",
    "弈": "Y", "翊": "Y", "瀚": "H", "泓": "H", "沐": "M", "潇": "X",
    "淇": "Q", "汐": "X", "霆": "T", "霁": "J", "桦": "H", "榕": "R",
    "茗": "M", "茜": "Q", "芊": "Q", "芃": "P", "芸": "Y", "荟": "H",
    "怡": "Y", "恬": "T", "恺": "K", "忻": "X", "懿": "Y", "峥": "Z",
    "岚": "L", "屹": "Y", "岱": "D", "骁": "X", "骥": "J", "麒": "Q",
    "麟": "L", "逍": "X", "铠": "K", "钰": "Y", "铮": "Z", "铎": "D",
    "钧": "J", "铂": "B", "熠": "Y", "烁": "S", "烨": "Y", "炫": "X",
    "炜": "W", "炀": "Y", "煦": "X", "韬": "T", "旻": "M", "昱": "Y",
    "倩": "Q", "婷": "T", "妍": "Y", "婉": "W", "娴": "X", "婧": "J",
    "婕": "J", "媛": "Y", "嫣": "Y", "姝": "S", "姗": "S", "娉": "P",
    "霏": "F", "雯": "W", "霓": "N", "瑄": "X", "暄": "X", "煊": "X",
    "栩": "X", "翎": "L", "灏": "H", "濠": "H", "卉": "H", "苒": "R",
    "祯": "Z", "桢": "Z", "钊": "Z", "肇": "Z", "珈": "J", "伽": "J",
    "菁": "J", "旌": "J", "斐": "F", "璞": "P", "鲲": "K", "滔": "T",
    "瞳": "T", "莞": "W", "宸": "C", "丞": "C", "旸": "Y", "曜": "Y",
    "骐": "Q", "淼": "M", "沫": "M", "陌": "M", "帛": "B", "珺": "J",
    "昊": "H", "轩": "X", "萱": "X", "瑜": "Y", "瑾": "J", "喆": "Z",
    "缙": "J", "镛": "Y", "钊": "Z", "淼": "M", "鑫": "X", "淼": "M",
}

_SUBJECT_CODE_RE = re.compile(r"^S(\d{1,3})$", re.IGNORECASE)
_INITIALS_RE = re.compile(r"^[A-Z]{1,8}$")

SUBJECT_REGISTRY_HEADER: tuple[str, ...] = (
    "SubjectCode",
    "Name",
    "Initials",
    "Gender",
    "Age",
    "Height_cm",
    "Weight_kg",
    "DeviceNo",
    "EnvTemp_C",
    "EnvHumidity_RH",
    "RegisteredDate",
    "UpdatedAt",
    "Notes",
)


@dataclass(frozen=True)
class ProtocolStage:
    """One checkpoint / stage inside a standardized Sport-HR scenario."""

    marker_note: str
    stage_label: str
    target_seconds: int = 0   # 0 for rep-counted or terminal marker


@dataclass(frozen=True)
class SportHRScenarioSpec:
    """Metadata and Marker protocol for one Sport-HR collection scenario."""

    token: str
    title: str
    short_title: str
    duration_hint: str
    artifact_type: str
    core_required: bool
    stages: tuple[ProtocolStage, ...]

    @property
    def marker_count(self) -> int:
        return len(self.stages)


# Ordered per the recommended collection sequence (strength -> rope -> hiit -> run + rest)
SPORT_HR_SCENARIO_SPECS: tuple[SportHRScenarioSpec, ...] = (
    SportHRScenarioSpec(
        token="strength",
        title="力量训练（手部弯曲类）",
        short_title="力量训练",
        duration_hint="10–12 min",
        artifact_type="组织压迫伪影",
        core_required=True,
        stages=(
            ProtocolStage("起始静止开始", "起始静止（2 min）", 120),
            ProtocolStage("哑铃弯举开始", "哑铃弯举 15 次", 0),
            ProtocolStage("弯举结束/休息1开始", "组间休息 1（2 min）", 120),
            ProtocolStage("仰卧起坐开始", "仰卧起坐 20 个", 0),
            ProtocolStage("仰卧起坐结束/休息2开始", "组间休息 2（2 min）", 120),
            ProtocolStage("俯卧撑开始", "俯卧撑 20 个（可跪姿备注）", 0),
            ProtocolStage("俯卧撑结束/结束静止开始", "结束静止（2 min）", 120),
            ProtocolStage("结束静止完成", "协议完成 · 可停止录制", 0),
        ),
    ),
    SportHRScenarioSpec(
        token="rope",
        title="跳绳",
        short_title="跳绳",
        duration_hint="10 min",
        artifact_type="运动位移伪影",
        core_required=True,
        stages=(
            ProtocolStage("起始静止开始", "起始静止（2 min）", 120),
            ProtocolStage("慢速跳绳开始", "慢速跳绳 50–80/min（2 min）", 120),
            ProtocolStage("调整开始", "中途调整（2 min）", 120),
            ProtocolStage("快速跳绳开始", "快速跳绳 >80/min（2 min）", 120),
            ProtocolStage("结束静止开始", "结束静止（2 min）", 120),
            ProtocolStage("结束静止完成", "协议完成 · 可停止录制", 0),
        ),
    ),
    SportHRScenarioSpec(
        token="hiit",
        title="HIIT",
        short_title="HIIT",
        duration_hint="11 min",
        artifact_type="位移与压迫复合伪影",
        core_required=True,
        stages=(
            ProtocolStage("起始静止开始", "起始静止（2 min）", 120),
            ProtocolStage("快速出拳开始", "快速出拳（1 min）", 60),
            ProtocolStage("调整1开始", "调整 1（1 min）", 60),
            ProtocolStage("波比跳开始", "波比跳（1 min）", 60),
            ProtocolStage("调整2开始", "调整 2（1 min）", 60),
            ProtocolStage("开合跳开始", "开合跳（1 min）", 60),
            ProtocolStage("调整3开始", "调整 3（1 min）", 60),
            ProtocolStage("高抬腿开始", "高抬腿（1 min）", 60),
            ProtocolStage("结束静止开始", "结束静止（2 min）", 120),
            ProtocolStage("结束静止完成", "协议完成 · 可停止录制", 0),
        ),
    ),
    SportHRScenarioSpec(
        token="run",
        title="跑步（室内跑步机）",
        short_title="跑步",
        duration_hint="22 min",
        artifact_type="运动位移伪影",
        core_required=True,
        stages=(
            ProtocolStage("起始静止开始", "起始静止（2 min）", 120),
            ProtocolStage("匀速跑开始", "匀速跑步（8 min）", 480),
            ProtocolStage("休息开始", "中途休息（2 min）", 120),
            ProtocolStage("间歇跑开始", "间歇跑步（8 min）", 480),
            ProtocolStage("结束静止开始", "结束静止（2 min）", 120),
            ProtocolStage("结束静止完成", "协议完成 · 可停止录制", 0),
        ),
    ),
    SportHRScenarioSpec(
        token="rest",
        title="静息基线 / 试采",
        short_title="静息试采",
        duration_hint="1–2 min",
        artifact_type="基线核验",
        core_required=False,
        stages=(
            ProtocolStage("静息开始", "静息基线确认（1 min）", 60),
            ProtocolStage("静息结束", "试采完成 · 可停止录制", 0),
        ),
    ),
)

SPORT_HR_SCENARIO_MAP: dict[str, SportHRScenarioSpec] = {
    spec.token: spec for spec in SPORT_HR_SCENARIO_SPECS
}

DEVICE_OPTIONS: tuple[str, ...] = ("", "1号机", "2号机", "3号机", "4号机")


def char_to_pinyin_initial(ch: str, *, is_surname: bool = False) -> str:
    """Return uppercase A-Z initial for one Chinese or ASCII character, or '' if unknown."""
    if not ch:
        return ""
    if "a" <= ch <= "z" or "A" <= ch <= "Z":
        return ch.upper()
    if is_surname and ch in _SURNAME_INITIAL_OVERRIDES:
        return _SURNAME_INITIAL_OVERRIDES[ch]
    if ch in _EXTRA_CHAR_INITIALS:
        return _EXTRA_CHAR_INITIALS[ch]
    try:
        raw = ch.encode("gbk")
    except UnicodeEncodeError:
        return ""
    if len(raw) != 2:
        return ""
    code = (raw[0] << 8) | raw[1]
    if 0xB0A1 <= code <= 0xD7F9:
        idx = bisect_right(_GB2312_BOUNDARIES, code) - 1
        if 0 <= idx < len(_GB2312_LETTERS):
            return _GB2312_LETTERS[idx]
    return ""


def chinese_name_to_initials(name: str, max_len: int = 8) -> str:
    """Convert a Chinese (or mixed ASCII) subject name into uppercase pinyin initials."""
    text = name.strip()
    if not text:
        return ""
    initials: list[str] = []
    # Treat the first Han character as surname for polyphone disambiguation.
    seen_han = False
    for ch in text:
        if ch.isspace() or ch in "·•._-":
            continue
        is_han = "\u4e00" <= ch <= "\u9fff"
        letter = char_to_pinyin_initial(ch, is_surname=(is_han and not seen_han))
        if is_han:
            seen_han = True
        if letter:
            initials.append(letter)
            if len(initials) >= max_len:
                break
    return "".join(initials)


@dataclass(frozen=True)
class SubjectProfile:
    """One registered participant profile for Sport-HR collection."""

    name: str
    initials: str
    gender: str
    age: int
    height_cm: float
    weight_kg: float
    subject_code: str = ""
    device_no: str = ""
    env_temp_c: Optional[float] = None
    env_humidity_rh: Optional[float] = None
    registered_date: str = ""
    notes: str = ""

    def validate(self) -> None:
        if not self.name.strip():
            raise ValueError("请填写受试者姓名")
        if not _INITIALS_RE.fullmatch(self.initials.strip().upper()):
            raise ValueError("文件缩写须为 1–8 位大写英文字母（可由姓名自动生成或手动修改）")
        if self.gender not in ("男", "女"):
            raise ValueError("请选择受试者性别（男/女）")
        if not (1 <= self.age <= 120):
            raise ValueError("年龄须在 1–120 岁之间")
        if not (50.0 <= self.height_cm <= 250.0):
            raise ValueError("身高须在 50–250 cm 之间")
        if not (20.0 <= self.weight_kg <= 250.0):
            raise ValueError("体重须在 20–250 kg 之间")
        code = self.subject_code.strip()
        if code and not _SUBJECT_CODE_RE.fullmatch(code):
            raise ValueError("匿名编号格式应为 S01–S99（或留空）")

    @property
    def age_in_standard_range(self) -> bool:
        return 20 <= self.age <= 45

    def compact_summary(self) -> str:
        parts = [f"{self.name} ({self.initials})"]
        if self.subject_code:
            parts.append(self.subject_code)
        parts.append(f"{self.gender} {self.age}岁")
        parts.append(f"{self.height_cm:g}cm / {self.weight_kg:g}kg")
        if self.device_no:
            parts.append(self.device_no)
        return " · ".join(parts)

    def to_non_pii_metadata(self) -> dict[str, object]:
        """Return de-identified metadata safe to write into <stem>_processing.json."""
        data: dict[str, object] = {
            "subject_code": self.subject_code,
            "subject_initials": self.initials,
            "gender": self.gender,
            "age": self.age,
            "height_cm": round(self.height_cm, 1),
            "weight_kg": round(self.weight_kg, 1),
            "device_no": self.device_no,
        }
        if self.env_temp_c is not None:
            data["env_temp_c"] = round(self.env_temp_c, 1)
        if self.env_humidity_rh is not None:
            data["env_humidity_rh"] = round(self.env_humidity_rh, 1)
        return data


def registry_path(save_root: Path) -> Path:
    return Path(save_root) / SPORT_HR_SUBDIR / SUBJECT_REGISTRY_FILENAME


def _parse_optional_float(raw: str) -> Optional[float]:
    text = raw.strip()
    if not text:
        return None
    try:
        return float(text)
    except ValueError:
        return None


def load_subjects(save_root: Path) -> list[SubjectProfile]:
    """Load registered subjects from <save_root>/sport_hr/subjects_registry.csv."""
    path = registry_path(save_root)
    if not path.is_file():
        return []
    subjects: list[SubjectProfile] = []
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            name = (row.get("Name") or "").strip()
            initials = (row.get("Initials") or "").strip().upper()
            if not name or not initials:
                continue
            try:
                age = int(float(row.get("Age") or 0))
                height_cm = float(row.get("Height_cm") or 0)
                weight_kg = float(row.get("Weight_kg") or 0)
            except ValueError:
                continue
            subjects.append(
                SubjectProfile(
                    name=name,
                    initials=initials,
                    gender=(row.get("Gender") or "男").strip() or "男",
                    age=age,
                    height_cm=height_cm,
                    weight_kg=weight_kg,
                    subject_code=(row.get("SubjectCode") or "").strip().upper(),
                    device_no=(row.get("DeviceNo") or "").strip(),
                    env_temp_c=_parse_optional_float(row.get("EnvTemp_C") or ""),
                    env_humidity_rh=_parse_optional_float(row.get("EnvHumidity_RH") or ""),
                    registered_date=(row.get("RegisteredDate") or "").strip(),
                    notes=(row.get("Notes") or "").strip(),
                )
            )
    return subjects


def suggest_next_subject_code(subjects: list[SubjectProfile]) -> str:
    """Return next available S01..S99 anonymous code."""
    used: set[int] = set()
    for subj in subjects:
        m = _SUBJECT_CODE_RE.fullmatch(subj.subject_code.strip())
        if m:
            used.add(int(m.group(1)))
    num = 1
    while num in used:
        num += 1
    return f"S{num:02d}"


def upsert_subject(save_root: Path, profile: SubjectProfile) -> Path:
    """Insert or update a subject in the isolated local registry CSV."""
    profile.validate()
    path = registry_path(save_root)
    path.parent.mkdir(parents=True, exist_ok=True)
    reg_date = profile.registered_date or date.today().isoformat()
    normalized = SubjectProfile(
        name=profile.name.strip(),
        initials=profile.initials.strip().upper(),
        gender=profile.gender,
        age=int(profile.age),
        height_cm=round(float(profile.height_cm), 1),
        weight_kg=round(float(profile.weight_kg), 1),
        subject_code=profile.subject_code.strip().upper(),
        device_no=profile.device_no.strip(),
        env_temp_c=round(profile.env_temp_c, 1) if profile.env_temp_c is not None else None,
        env_humidity_rh=round(profile.env_humidity_rh, 1) if profile.env_humidity_rh is not None else None,
        registered_date=reg_date,
        notes=profile.notes.strip(),
    )

    existing_rows: list[dict[str, str]] = []
    if path.is_file():
        with path.open("r", encoding="utf-8-sig", newline="") as f:
            existing_rows = list(csv.DictReader(f))

    now_iso = datetime.now().isoformat(timespec="seconds")
    new_row = {
        "SubjectCode": normalized.subject_code,
        "Name": normalized.name,
        "Initials": normalized.initials,
        "Gender": normalized.gender,
        "Age": str(normalized.age),
        "Height_cm": f"{normalized.height_cm:g}",
        "Weight_kg": f"{normalized.weight_kg:g}",
        "DeviceNo": normalized.device_no,
        "EnvTemp_C": "" if normalized.env_temp_c is None else f"{normalized.env_temp_c:g}",
        "EnvHumidity_RH": "" if normalized.env_humidity_rh is None else f"{normalized.env_humidity_rh:g}",
        "RegisteredDate": normalized.registered_date,
        "UpdatedAt": now_iso,
        "Notes": normalized.notes,
    }

    matched_idx: Optional[int] = None
    for idx, row in enumerate(existing_rows):
        row_code = (row.get("SubjectCode") or "").strip().upper()
        if normalized.subject_code and row_code == normalized.subject_code:
            matched_idx = idx
            break
        if (
            (row.get("Name") or "").strip() == normalized.name
            and (row.get("Initials") or "").strip().upper() == normalized.initials
            and (row.get("RegisteredDate") or "").strip() == normalized.registered_date
        ):
            matched_idx = idx
            break

    if matched_idx is not None:
        existing_rows[matched_idx] = new_row
    else:
        existing_rows.append(new_row)

    tmp = path.with_suffix(".csv.tmp")
    with tmp.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(SUBJECT_REGISTRY_HEADER))
        writer.writeheader()
        writer.writerows(existing_rows)
    tmp.replace(path)
    return path


def count_completed_scenarios(
    save_root: Path,
    initials: str,
    record_date: date,
) -> dict[str, int]:
    """Count completed main Raw CSV recordings per Sport-HR scenario for one subject/date."""
    counts = {spec.token: 0 for spec in SPORT_HR_SCENARIO_SPECS}
    clean_initials = initials.strip().upper()
    if not _INITIALS_RE.fullmatch(clean_initials):
        return counts
    sample_meta = RecordingMetadata(
        save_root=Path(save_root),
        scenario_token="run",
        trial=1,
        subject=clean_initials,
        record_date=record_date,
        subdir=SPORT_HR_SUBDIR,
    )
    directory = build_recording_paths(sample_meta).directory
    if not directory.is_dir():
        return counts
    day = record_date.strftime("%m%d")
    for spec in SPORT_HR_SCENARIO_SPECS:
        pattern = re.compile(
            rf"^{re.escape(spec.token)}(\d+)_{re.escape(clean_initials)}_{re.escape(day)}\.csv$"
        )
        counts[spec.token] = sum(
            1 for p in directory.iterdir() if p.is_file() and pattern.fullmatch(p.name)
        )
    return counts
