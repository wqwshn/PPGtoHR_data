from pathlib import Path
import re
import sys


ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / "docs" / "acquisition" / "原始数据录制文件结构说明.md"
sys.path.insert(0, str(ROOT / "tools" / "monitor"))

from raw_data_panel import RAW_CSV_HEADER


def test_current_main_csv_fields_match_the_writer():
    text = DOC.read_text(encoding="utf-8")
    current_fields = text.split("### 2.2", 1)[1].split("### 2.3", 1)[0]
    field_cells = re.findall(r"^\| \d+(?:-\d+)? \| ([^|]+) \|", current_fields, re.MULTILINE)
    assert re.findall(r"`([^`]+)`", " ".join(field_cells)) == RAW_CSV_HEADER


def test_raw_data_file_structure_doc_describes_metadata_based_recording_outputs():
    text = DOC.read_text(encoding="utf-8")

    for filename in [
        "<scenario><trial>_<SUBJECT>_<MMDD>.csv",
        "run1_LYX_0710.csv",
        "huayi1_20261027.csv",
        "_status.csv",
        "至少一次",
        "ValidFlag",
        "GapLen",
    ]:
        assert filename in text


def test_raw_data_file_structure_doc_explains_nan_placeholders():
    text = DOC.read_text(encoding="utf-8")

    assert "NaN" in text
    assert "ValidFlag=0" in text
    assert "InterpFlag" in text
    assert "30-50" in text
    assert "丢包" in text
    assert "缺失占位符" in text
