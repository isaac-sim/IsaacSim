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

"""Check the documentation diagram generator and that committed diagrams match their definitions."""

import hashlib
import os
import sys
from pathlib import Path

import pytest

from tools.isaacsim_libraries.docs.diagrams import generate
from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram, Sequence, preview_page

_CLEAN = """
from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = {output!r}


def build():
    d = Diagram("A small diagram", sid="t")
    a = d.box("a", 24, 72, 160, name="Caller")
    b = d.box("b", 280, 72, 160, name="Callee")
    d.edge("call", [(a["r"], a["cy"]), (b["l"], b["cy"])], label="calls")
    return d
"""

_CRAMPED = """
from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "images/cramped.svg"


def build():
    d = Diagram("A cramped diagram", sid="c")
    d.box("a", 200, 72, 48, name="A name far too long for its box")
    return d
"""


def _write(directory: Path, name: str, text: str) -> Path:
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"{name}.py"
    path.write_text(text, encoding="utf-8")
    return path


def test_committed_diagrams_match_their_definitions() -> None:
    """Every committed diagram SVG is what its definition generates, and every layout is clean."""
    assert generate.check(generate.load_definitions()) == []


def test_generate_writes_files_that_check_accepts(tmp_path: Path) -> None:
    """Generate an SVG, then report it once it goes stale or missing."""
    _write(tmp_path / "defs", "small", _CLEAN.format(output="docs/images/small.svg"))
    definitions = generate.load_definitions(tmp_path / "defs", tmp_path)
    output = tmp_path / "docs" / "images" / "small.svg"

    assert generate.generate(definitions) == []
    assert output.read_text(encoding="utf-8").startswith("<svg xmlns='http://www.w3.org/2000/svg'")
    assert generate.check(definitions) == []

    output.write_text(output.read_text(encoding="utf-8").replace("Callee", "Caller"), encoding="utf-8")
    assert [problem.split(":")[0] for problem in generate.check(definitions)] == ["small"]
    assert "differs from its definition" in generate.check(definitions)[0]

    output.unlink()
    assert "is missing" in generate.check(definitions)[0]


def test_layout_problems_are_reported_by_generate_and_check(tmp_path: Path) -> None:
    """Report text that does not fit its box, while still writing the file to look at."""
    _write(tmp_path / "defs", "cramped", _CRAMPED)
    definitions = generate.load_definitions(tmp_path / "defs", tmp_path)

    problems = generate.generate(definitions)
    assert len(problems) == 1 and problems[0].startswith("cramped: a-name: text about 250 wide needs a box")
    assert (tmp_path / "images" / "cramped.svg").is_file()
    assert generate.check(definitions) == problems


@pytest.mark.parametrize(
    "output",
    ["/tmp/absolute.svg", "../outside.svg", "docs/images/diagram.png"],
)
def test_outputs_must_be_svg_files_inside_the_root(tmp_path: Path, output: str) -> None:
    """Refuse an output path that is absolute, escapes the root, or is not an SVG file."""
    _write(tmp_path / "root" / "defs", "bad", _CLEAN.format(output=output))
    with pytest.raises(ValueError, match="is not an SVG path inside the repository"):
        generate.load_definitions(tmp_path / "root" / "defs", tmp_path / "root")


def test_two_definitions_cannot_write_one_file(tmp_path: Path) -> None:
    """Refuse two definitions with the same output."""
    for name in ("first", "second"):
        _write(tmp_path / "defs", name, _CLEAN.format(output="images/same.svg"))
    with pytest.raises(ValueError, match="also written by first.py"):
        generate.load_definitions(tmp_path / "defs", tmp_path)


def test_definitions_need_output_and_build(tmp_path: Path) -> None:
    """Refuse a definition without a build function, and skip files that start with an underscore."""
    _write(tmp_path / "defs", "_shared", "VALUE = 1\n")
    assert generate.load_definitions(tmp_path / "defs", tmp_path) == []
    _write(tmp_path / "defs", "incomplete", "OUTPUT = 'images/x.svg'\n")
    with pytest.raises(ValueError, match="defines build"):
        generate.load_definitions(tmp_path / "defs", tmp_path)


def test_command_line_selects_and_checks_diagrams(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Generate one named diagram, check it, and reject an unknown name."""
    _write(tmp_path / "defs", "small", _CLEAN.format(output="images/small.svg"))
    _write(tmp_path / "defs", "cramped", _CRAMPED)
    monkeypatch.setattr(generate, "DEFINITIONS", tmp_path / "defs")
    monkeypatch.setattr(generate, "REPO_ROOT", tmp_path)

    assert generate.main(["small"]) == 0
    assert (tmp_path / "images" / "small.svg").is_file()
    assert not (tmp_path / "images" / "cramped.svg").exists()
    assert generate.main(["--check", "small"]) == 0
    assert generate.main(["--check"]) == 1
    assert generate.main(["missing"]) == 1


def test_diagram_check_finds_crossings_and_overlaps() -> None:
    """Report a connector through a box, slanted segments, and overlapping labels."""
    d = Diagram("Checks", sid="k")
    a = d.box("a", 24, 72, 120, name="A")
    d.box("b", 200, 72, 120, name="B")
    d.edge("through", [(a["r"], a["cy"]), (400, a["cy"])])
    d.edge("slanted", [(24, 200), (80, 240)])
    d.label("first", 400, 300, "same place")
    d.label("second", 400, 300, "same place")
    problems = d.check()
    assert "through: connector crosses b" in problems
    assert any(problem.startswith("slanted: segment") for problem in problems)
    assert "texts overlap: first and second" in problems


def test_diagram_refuses_duplicate_ids_and_unknown_kinds() -> None:
    """Refuse a reused id and an unknown box or edge kind."""
    d = Diagram("Ids", sid="i")
    d.box("a", 24, 72, 120, name="A")
    with pytest.raises(ValueError, match="duplicate id"):
        d.box("A", 24, 200, 120, name="Again")
    with pytest.raises(ValueError, match="unknown box kind"):
        d.box("c", 24, 200, 120, name="C", kind="loud")
    with pytest.raises(ValueError, match="unknown edge kind"):
        d.edge("e", [(0, 0), (10, 0)], kind="dotted")


def test_check_accepts_a_git_lfs_pointer_to_the_generated_content(tmp_path: Path) -> None:
    """Compare a Git LFS pointer by the SHA-256 and size it names, as in a checkout without LFS content."""
    _write(tmp_path / "defs", "small", _CLEAN.format(output="images/small.svg"))
    definitions = generate.load_definitions(tmp_path / "defs", tmp_path)
    generate.generate(definitions)
    output = tmp_path / "images" / "small.svg"
    content = output.read_bytes()

    def pointer(data: bytes) -> str:
        return (
            "version https://git-lfs.github.com/spec/v1\n"
            f"oid sha256:{hashlib.sha256(data).hexdigest()}\nsize {len(data)}\n"
        )

    output.write_text(pointer(content), encoding="utf-8")
    assert generate.check(definitions) == []
    for other in (content[:-1] + b" ", content + b" "):  # same size with another hash, then another size
        output.write_text(pointer(other), encoding="utf-8")
        assert "differs from its definition" in generate.check(definitions)[0]


def test_definitions_load_from_current_source(tmp_path: Path) -> None:
    """Load an edited definition even when its size and modification time are unchanged, and cache nothing."""
    path = _write(tmp_path / "defs", "small", _CLEAN.format(output="images/small.svg"))
    stat = path.stat()
    assert generate.load_definitions(tmp_path / "defs", tmp_path)[0].build().title == "A small diagram"
    path.write_text(path.read_text(encoding="utf-8").replace("A small", "A brief"), encoding="utf-8")
    os.utime(path, ns=(stat.st_atime_ns, stat.st_mtime_ns))
    assert path.stat().st_size == stat.st_size
    assert generate.load_definitions(tmp_path / "defs", tmp_path)[0].build().title == "A brief diagram"
    assert not (tmp_path / "defs" / "__pycache__").exists()


def test_diagram_check_finds_text_outside_box_and_frame_heights() -> None:
    """Report box text taller than its box, and text above the frame."""
    d = Diagram("Heights", sid="h")
    d.box("short", 24, 72, 200, 24, name="Name", lines=["one", "two", "three"])
    d.label("above", 300, 4, "too high")
    problems = d.check()
    assert "short-name: text runs outside the height of short; make the box taller" in problems
    assert any(problem.startswith("above: text runs outside the frame (y") for problem in problems)


def test_diagram_check_keeps_texts_with_equal_ids_apart() -> None:
    """Check a label whose id equals another item's text id at its own position."""
    d = Diagram("Ids", sid="q")
    d.box("x", 24, 72, 120, name="X")
    d.label("x-name", 400, 300, "far away")
    assert d.check() == []


def test_standalone_svg_follows_the_dark_color_scheme() -> None:
    """Apply the dark palette to a standalone SVG, whose root element is the diagram."""
    svg = Diagram("Dark", sid="d").svg()
    media = svg[svg.index("@media (prefers-color-scheme: dark)") :].split("\n", 1)[0]
    assert ",.sd:root{--sd-ink:#e3e8ef" in media


def test_preview_keeps_the_light_cell_light() -> None:
    """Force the light palette on the light preview cell, after the dark rule."""
    page = preview_page([Diagram("Preview", sid="p")])
    assert page.index(".cell.light .sd{--sd-ink:#1b2430") > page.index("@media (prefers-color-scheme: dark)")


_DATACLASS = """{future}
from dataclasses import dataclass

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "images/{name}.svg"


@dataclass
class Part:
    name: str
    x: int


def build():
    d = Diagram("Parts", sid="dc")
    for part in (Part("A", 24), Part("B", 200)):
        d.box(part.name, part.x, 72, 120, name=part.name)
    return d
"""


def test_definitions_can_use_dataclasses(tmp_path: Path) -> None:
    """Load definitions that define dataclasses, with and without postponed annotations."""
    _write(tmp_path / "defs", "plain", _DATACLASS.format(future="", name="plain"))
    _write(tmp_path / "defs", "postponed", _DATACLASS.format(future="from __future__ import annotations", name="p"))
    definitions = generate.load_definitions(tmp_path / "defs", tmp_path)
    assert [definition.name for definition in definitions] == ["plain", "postponed"]
    assert generate.generate(definitions) == []
    assert all(not name.startswith("isaacsim_docs_diagram_") for name in sys.modules)


def test_definitions_do_not_inherit_the_loaders_future_imports(tmp_path: Path) -> None:
    """Evaluate annotations in a definition without postponed annotations eagerly, as Python would."""
    _write(
        tmp_path / "defs",
        "eager",
        _CLEAN.format(output="images/eager.svg")
        + "\n\nclass Holder:\n    value: int\n\n\nKIND = Holder.__annotations__\n",
    )
    module_globals = generate.load_definitions(tmp_path / "defs", tmp_path)[0].build.__globals__
    assert module_globals["KIND"] == {"value": int}


def test_a_missing_definitions_directory_is_an_error(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Refuse a missing directory instead of checking nothing."""
    with pytest.raises(ValueError, match="is not a directory of diagram definitions"):
        generate.load_definitions(tmp_path / "missing", tmp_path)
    monkeypatch.setattr(generate, "DEFINITIONS", tmp_path / "missing")
    assert generate.main(["--check"]) == 1


def test_check_accepts_crlf_line_ends(tmp_path: Path) -> None:
    """Accept a text SVG file that a Windows checkout gave CRLF line ends."""
    _write(tmp_path / "defs", "small", _CLEAN.format(output="images/small.svg"))
    definitions = generate.load_definitions(tmp_path / "defs", tmp_path)
    generate.generate(definitions)
    output = tmp_path / "images" / "small.svg"
    assert b"\n" in output.read_bytes()
    output.write_bytes(output.read_bytes().replace(b"\n", b"\r\n"))
    assert generate.check(definitions) == []


def test_svg_files_are_written_before_previews(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Write every SVG file even when rendering a preview fails, and report a missing browser cleanly."""
    _write(tmp_path / "defs", "first", _CLEAN.format(output="images/first.svg"))
    _write(tmp_path / "defs", "second", _CLEAN.format(output="images/second.svg"))
    definitions = generate.load_definitions(tmp_path / "defs", tmp_path)

    def fail(*_args: object) -> None:
        raise FileNotFoundError("no Chrome or Chromium on PATH")

    monkeypatch.setattr(generate, "render_png", fail)
    with pytest.raises(FileNotFoundError):
        generate.generate(definitions, tmp_path / "previews")
    assert sorted(path.name for path in (tmp_path / "images").iterdir()) == ["first.svg", "second.svg"]

    # Without a browser, the command line stops before it writes anything.
    for path in (tmp_path / "images").iterdir():
        path.unlink()
    monkeypatch.setattr(generate, "render_png", lambda *_args: None)
    monkeypatch.setattr(generate, "find_chrome", fail)
    monkeypatch.setattr(generate, "DEFINITIONS", tmp_path / "defs")
    monkeypatch.setattr(generate, "REPO_ROOT", tmp_path)
    assert generate.main(["--preview", str(tmp_path / "previews")]) == 1
    assert list((tmp_path / "images").iterdir()) == []


def test_sequence_lays_out_groups_and_refuses_cramped_lanes() -> None:
    """Separate process groups by a gap, keep a grouped sequence clean, and refuse lanes too narrow for names."""
    s = Sequence(
        "Two processes",
        lanes=[("a", "Caller", "script"), ("b", "Proxy"), ("c", "Server", "remote"), ("d", "Store")],
        groups=[("left", "Client", "a", "b"), ("right", "Host", "c", "d")],
        sid="sg",
    )
    s.call("a", "b", "1 ask")
    s.call("b", "c", "2 forward", cross=True)
    s.call("c", "b", "3 answer", cross=True, reply=True)
    s.call("c", "d", "4 store", new=True, reply=True, below="later")
    s.note(["c", "d"], "5 stored")
    s.sep("next step")
    d = s.diagram()
    assert d.check() == []
    within, across = s.x["b"] - s.x["a"], s.x["c"] - s.x["b"]
    assert across == within + 40
    kinds = [item["kind"] for item in d.items if item["t"] == "edge"]
    assert kinds == ["call", "cross", "cross reply", "new reply"]
    with pytest.raises(ValueError, match="lane names need lanes"):
        Sequence("Cramped", lanes=[(str(k), "A very long lane name indeed") for k in range(8)])


def test_diagram_refuses_unknown_anchors_and_file_types(tmp_path: Path) -> None:
    """Refuse an unknown text anchor, dot kind, or file type; write an HTML preview page."""
    d = Diagram("Files", sid="f")
    with pytest.raises(ValueError, match="unknown text anchor"):
        d.label("l", 24, 100, "words", anchor="center")
    with pytest.raises(ValueError, match="unknown text anchor"):
        d.edge("e", [(0, 100), (40, 100)], label="x", at=(20, 90), anchor="left")
    with pytest.raises(ValueError, match="unknown dot kind"):
        d.dot("dot", 40, 100, kind="loud")
    with pytest.raises(ValueError, match="unsupported diagram file type"):
        d.save(tmp_path / "diagram.png")
    d.save(tmp_path / "diagram.html")
    assert (tmp_path / "diagram.html").read_text(encoding="utf-8").startswith("<!doctype html>")


def test_svg_escapes_text() -> None:
    """Escape markup in titles and labels."""
    d = Diagram("Use <T> & co", sid="x")
    d.box("a", 24, 72, 200, name="vector<int>")
    svg = d.svg()
    assert "<title>Use &lt;T&gt; &amp; co</title>" in svg
    assert "vector&lt;int&gt;" in svg and "vector<int>" not in svg
