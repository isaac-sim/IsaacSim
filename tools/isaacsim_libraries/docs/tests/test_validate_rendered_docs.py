# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


"""Exercise the static site checker with small rendered sites."""

from pathlib import Path

import pytest

from tools.isaacsim_libraries.docs import validate_rendered_docs


def _scan(root: Path, monkeypatch: pytest.MonkeyPatch) -> int:
    """Run the default command and verify that it leaves the site intact."""
    monkeypatch.setattr(validate_rendered_docs, "OUTPUT_ROOT", root)
    monkeypatch.setattr("sys.argv", ["validate_rendered_docs"])

    def snapshot() -> dict[Path, bytes]:
        return {path: path.read_bytes() for path in root.rglob("*") if path.is_file()}

    before = snapshot()
    status = validate_rendered_docs._main()
    assert snapshot() == before
    return status


def test_valid_site(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Resolve encoded paths and anchors while ignoring external URLs and theme templates."""
    (tmp_path / "index.html").write_text(
        """
        <a href="user%20guide/?lang=en#A%26B">Guide</a>
        <a href="user%20guide#legacy">Legacy</a>
        <a href="https://example.invalid/"></a><script src="//cdn.invalid/app.js"></script>
        <a href="mailto:help@example.invalid"></a><img src="data:image/png;base64,AAAA">
        <img srcset="retina&nbsp;logo.png 2x, &nbsp;">
        <img srcset="data:image/png;base64,AAAA 1x, https://example.invalid/img.png 2x">
        <script>const example = '<a href="absent.html">';</script>
        """,
        encoding="utf-8",
    )
    guide = tmp_path / "user guide"
    guide.mkdir()
    (guide / "index.html").write_text(
        """
        <a id="A&amp;B" name="A&amp;B"></a><a name="legacy"></a>
        <a href="#A&amp;B:~:text=help"></a><a href="?download#top"></a>
        <a href="/index.html"></a><a href="../"></a>
        <script src="../_static/app.js?v=1"></script>
        """,
        encoding="utf-8",
    )
    (tmp_path / "retina\u00a0logo.png").touch()
    (tmp_path / "\u00a0").touch()
    assets = tmp_path / "_static"
    assets.mkdir()
    (assets / "app.js").touch()
    (assets / "template.html").write_text('<img src="{{ image }}">', encoding="utf-8")
    assert _scan(tmp_path, monkeypatch) == 0


@pytest.mark.parametrize(
    ("markup", "issue"),
    [
        ('<a href="guide.html#gone">', "missing anchor 'gone' in 'guide.html'"),
        ('<a href="#here">', "missing anchor 'here' in 'index.html'"),
        ('<a href="missing%20page.html?query">', "missing file 'missing page.html'"),
        ('<img src="image.png">', "missing file 'image.png'"),
        ('<img src="guide.html" srcset="guide.html 1x, missing.png 2x">', "missing file 'missing.png'"),
        ('<picture><source srcset="guide.html, missing.webp"></picture>', "missing file 'missing.webp'"),
        ('<script src="/app.js"></script>', "missing file 'app.js'"),
        ('<link href="site.css">', "missing file 'site.css'"),
        ('<video poster="frame.png">', "missing file 'frame.png'"),
        ('<object data="logo.svg">', "missing file 'logo.svg'"),
        ('<a name="present">', "duplicate anchor 'present'"),
        ('<div id="present">', "duplicate anchor 'present'"),
        ('<a href="//[bad">', "invalid URL '//[bad'"),
    ],
)
def test_broken_site(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str], markup: str, issue: str
) -> None:
    """Report the first offending page and line for each problem."""
    (tmp_path / "index.html").write_text(f'<p id="present"></p>\n{markup}\n{markup}', encoding="utf-8")
    (tmp_path / "guide.html").write_text('<p id="other"></p>', encoding="utf-8")
    assert _scan(tmp_path, monkeypatch) == 1
    errors = capsys.readouterr().err.splitlines()
    assert len(errors) == 1
    assert errors[0].startswith(f"index.html:2: {issue}")


def test_missing_page_with_distinct_fragments(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Report a missing file only once, even if several sections were referenced."""
    (tmp_path / "index.html").write_text('<a href="gone.html#a"></a>\n<a href="gone.html#b"></a>', encoding="utf-8")
    assert _scan(tmp_path, monkeypatch) == 1
    assert capsys.readouterr().err.splitlines() == ["index.html:1: missing file 'gone.html' from 'gone.html#a'"]


def test_missing_index(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]) -> None:
    """Fail when no site has been built or downloaded."""
    monkeypatch.setattr("sys.argv", ["validate_rendered_docs", str(tmp_path)])
    assert validate_rendered_docs._main() == 1
    assert str(tmp_path / "index.html") in capsys.readouterr().err


def test_tutorials_require_tomllib(monkeypatch: pytest.MonkeyPatch) -> None:
    """Reject unsupported Python versions before reading documentation."""
    monkeypatch.setattr("sys.argv", ["validate_rendered_docs", "--tutorials"])
    monkeypatch.setattr("sys.version_info", (3, 10))
    with pytest.raises(SystemExit) as error:
        validate_rendered_docs._main()
    assert error.value.code == 2
