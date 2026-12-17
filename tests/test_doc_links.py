from pathlib import Path
import re
from urllib.parse import unquote, urlsplit

import pytest


ROOT = Path(__file__).resolve().parents[1]
INLINE_LINK = re.compile(
    r"(?<!\\)\]\(\s*(?:<(?P<angle>[^>\n]+)>|"
    r"(?P<bare>(?:\\[()]|[^\s()<>\\]|\([^\s()<>]*\))+))"
    r"""(?:\s+(?:"[^"]*"|'[^']*'))?\s*\)"""
)
FENCE = re.compile(r"^ {0,3}(`{3,}|~{3,})(.*)$")
INLINE_CODE = re.compile(r"(?<!`)(`+)(?!`).+?(?<!`)\1(?!`)")


def missing_local_links(root: Path, document: Path) -> list[tuple[int, str]]:
    """Check inline Markdown link and image destinations against the checkout."""
    missing = []
    fence = ""
    for number, line in enumerate(document.read_text(encoding="utf-8-sig").splitlines(), 1):
        marker = FENCE.match(line)
        if fence:
            if marker and marker[1].startswith(fence) and not marker[2].strip():
                fence = ""
            continue
        if marker:
            fence = marker[1]
            continue

        for match in INLINE_LINK.finditer(INLINE_CODE.sub("", line)):
            destination = match["angle"] or match["bare"]
            if re.match(r"^[A-Za-z]:/", destination):
                missing.append((number, destination))
                continue
            url = urlsplit(destination)
            if url.scheme or url.netloc or not url.path:
                continue
            path = re.sub(r"\\([()])", r"\1", unquote(url.path))
            base = root if path.startswith("/") else document.parent
            if not (base / path.lstrip("/")).exists():
                missing.append((number, destination))
    return missing


def test_active_document_inline_links_resolve():
    documents = [
        ROOT / name
        for name in ("AGENTS.md", "CLAUDE.md", "README.md", "config/README.md")
        if (ROOT / name).is_file()
    ]
    documents += [
        path
        for path in sorted((ROOT / "docs").rglob("*.md"))
        if "archive" not in path.relative_to(ROOT).parts
    ]
    documents += sorted((ROOT / ".claude" / "skills").glob("*.md"))
    failures = [
        f"{document.relative_to(ROOT)}:{number}: {destination}"
        for document in documents
        for number, destination in missing_local_links(ROOT, document)
    ]
    assert not failures, "\n" + "\n".join(failures)


@pytest.fixture
def link_document(tmp_path):
    docs = tmp_path / "docs"
    docs.mkdir()
    (docs / "存在 (说明).md").touch()
    (docs / "figure(1).png").touch()
    return docs / "guide.md"


def test_valid_inline_destinations(link_document):
    link_document.write_text(
        "[说明](<存在 (说明).md#小节>)\n"
        "[编码](/docs/存在%20%28说明%29.md '标题')\n"
        "![图](figure(1).png)\n"
        "[目录](../docs/)\n"
        "[页内](#section) [外部](https://example.invalid/) [邮件](mailto:a@example.invalid)\n"
        "`[行内示例](missing.md)`\n"
        "````markdown\n```\n[围栏内示例](missing.md)\n````\n"
        "~~~text\n[另一种围栏](missing.md)\n~~~\n",
        encoding="utf-8",
    )
    assert not missing_local_links(link_document.parents[1], link_document)


def test_missing_inline_destinations_are_reported_with_line_numbers(link_document):
    link_document.write_text(
        "标题\n"
        "[缺失文件](missing.md#section)\n"
        "![缺失图片](<missing (fig).png>)\n"
        "[缺失目录](/missing/)\n"
        "[本机绝对路径](D:/private.md)\n",
        encoding="utf-8",
    )
    assert missing_local_links(link_document.parents[1], link_document) == [
        (2, "missing.md#section"),
        (3, "missing (fig).png"),
        (4, "/missing/"),
        (5, "D:/private.md"),
    ]
