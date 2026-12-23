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

"""Keep library Python examples in tested docs/snippets programs and their includes in sync."""

import ast
import functools
import importlib.util
import os
import re
import shutil
import subprocess
import sys
import textwrap
import time
from pathlib import Path

import pytest

REPOSITORY_ROOT = Path(__file__).resolve().parents[4]
LIBRARIES_ROOT = REPOSITORY_ROOT / "source" / "libraries"
PYTHON_LEXERS = r"(?:python3?|py3?|pycon|ipython3?|python-console)"
INLINE_PYTHON = re.compile(
    rf"^\s*(?:\.\.\s+(?:code-block|code|sourcecode|highlight)::\s*{PYTHON_LEXERS}\s*$"
    rf"|\.\.\s+(?:doctest|testcode)::"
    rf"|```\s*(?:\{{(?:code-block|code)\}}\s*)?{PYTHON_LEXERS}\b"
    rf"|>>> )",
    re.MULTILINE | re.IGNORECASE,
)
LITERALINCLUDE = re.compile(r"^(?P<indent>\s*)\.\.\s+literalinclude::\s*(?P<target>\S+)\s*$", re.MULTILINE)
OPTION = re.compile(r"^\s*:(?P<name>[\w-]+):\s*(?P<value>.*?)\s*$")
START = re.compile(r"^\s*# \[start-(?P<name>[a-z0-9-]+)\]\s*$", re.MULTILINE)
END = re.compile(r"^\s*# \[end-(?P<name>[a-z0-9-]+)\]\s*$", re.MULTILINE)


def python_literal_blocks(text: str) -> list[int]:
    """Return the line numbers of reST ``::`` literal blocks whose body is Python code.

    Sphinx highlights these blocks as Python by default. A body counts as Python when it parses and contains a
    statement, such as an import or an assignment. Bodies of expressions only, such as a JavaScript call or a
    hyphenated name, also parse as Python, so they do not count.
    """
    lines = text.splitlines()
    found = []
    for index, line in enumerate(lines):
        stripped = line.rstrip()
        if not stripped.endswith("::") or stripped.lstrip().startswith(".."):
            continue
        indent = len(line) - len(line.lstrip())
        body = []
        for following in lines[index + 1 :]:
            if following.strip() and len(following) - len(following.lstrip()) <= indent:
                break
            body.append(following)
        try:
            tree = ast.parse(textwrap.dedent("\n".join(body)))
        except SyntaxError:
            continue
        if any(not isinstance(node, ast.Expr) for node in tree.body):
            found.append(index + 1)
    return found


def _docs_files() -> list[Path]:
    """Return the library documentation pages, without files under ``snippets`` directories."""
    return sorted(
        path
        for path in LIBRARIES_ROOT.glob("**/docs/**/*")
        if path.suffix in {".rst", ".md"} and "snippets" not in path.relative_to(LIBRARIES_ROOT).parts
    )


def _snippet_files() -> list[Path]:
    """Return every library documentation snippet program."""
    return sorted(LIBRARIES_ROOT.glob("**/docs/snippets/*.py"))


@functools.cache
def _load_runner():
    """Import the CTest snippet runner, which owns the directive grammar."""
    path = LIBRARIES_ROOT / "testing" / "snippets" / "test_doc_snippets.py"
    spec = importlib.util.spec_from_file_location("doc_snippet_runner", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _snippet_includes() -> list[tuple[Path, Path, dict[str, str]]]:
    """Return each literalinclude of a docs/snippets program with its options."""
    includes = []
    for document in _docs_files():
        lines = document.read_text(encoding="utf-8").splitlines()
        for index, line in enumerate(lines):
            match = LITERALINCLUDE.match(line)
            if not match:
                continue
            target = (document.parent / match["target"]).resolve()
            if target.parent.name != "snippets" or target.parent.parent.name != "docs":
                continue
            options = {}
            for option_line in lines[index + 1 :]:
                option = OPTION.match(option_line)
                if not option:
                    break
                options[option["name"]] = option["value"]
            includes.append((document, target, options))
    return includes


def test_library_docs_have_no_inline_python() -> None:
    """Library documentation includes Python from docs/snippets programs, which CTest runs."""
    offenders = []
    for document in _docs_files():
        text = document.read_text(encoding="utf-8")
        for match in INLINE_PYTHON.finditer(text):
            line = text.count("\n", 0, match.start()) + 1
            offenders.append(f"{document.relative_to(REPOSITORY_ROOT)}:{line}")
        if document.suffix == ".rst":
            offenders.extend(f"{document.relative_to(REPOSITORY_ROOT)}:{line}" for line in python_literal_blocks(text))
    assert not offenders, "Move these Python blocks to docs/snippets and use literalinclude:\n" + "\n".join(offenders)


@pytest.mark.parametrize(
    "document, target, options",
    _snippet_includes(),
    ids=lambda value: str(value.relative_to(REPOSITORY_ROOT)) if isinstance(value, Path) else "",
)
def test_snippet_include_names_existing_markers(document: Path, target: Path, options: dict[str, str]) -> None:
    """Each include selects one marked region of an existing snippet program."""
    assert target.is_file(), f"{document}: {target} does not exist"
    start = re.fullmatch(r"# \[start-(?P<name>[a-z0-9-]+)\]", options.get("start-after", ""))
    assert start, f"{document}: include of {target.name} needs ':start-after: # [start-NAME]'"
    assert options.get("end-before") == f"# [end-{start['name']}]", f"{document}: end marker must match start marker"
    source = target.read_text(encoding="utf-8")
    assert start["name"] in START.findall(source), f"{target.name} has no start marker {start['name']}"
    assert start["name"] in END.findall(source), f"{target.name} has no end marker {start['name']}"


def test_snippets_are_not_nested() -> None:
    """CTest runs only programs directly in docs/snippets, so programs in subdirectories would never run."""
    nested = sorted(
        str(path.relative_to(LIBRARIES_ROOT))
        for path in LIBRARIES_ROOT.glob("**/docs/snippets/**/*.py")
        if path.parent.parent.name != "docs"
    )
    assert not nested, f"Move these programs directly into docs/snippets: {nested}"


@pytest.mark.parametrize("snippet", _snippet_files(), ids=lambda path: str(path.relative_to(LIBRARIES_ROOT)))
def test_snippet_markers_are_paired_and_included(snippet: Path) -> None:
    """Each marker name appears once as a start and once as an end, and a document includes it."""
    source = snippet.read_text(encoding="utf-8")
    starts = START.findall(source)
    ends = END.findall(source)
    assert starts, f"{snippet.name} has no '# [start-NAME]' marker"
    assert len(starts) == len(set(starts)), f"{snippet.name} repeats a start marker"
    assert sorted(starts) == sorted(ends), f"{snippet.name} start and end markers differ"
    # Regions follow one another; a marker inside another region would appear in the rendered code.
    events = sorted(
        [(match.start(), "start", match["name"]) for match in START.finditer(source)]
        + [(match.start(), "end", match["name"]) for match in END.finditer(source)]
    )
    pairs = zip(events[::2], events[1::2], strict=True)
    assert all(
        start[1:] == ("start", end[2]) and end[1] == "end" for start, end in pairs
    ), f"{snippet.name} regions overlap or end before they start"
    assert not re.search(r"^\s*(?:import|from)\s+pytest\b", source, re.MULTILINE), f"{snippet.name} imports pytest"
    _load_runner().parse_directives(source)
    included = {
        options.get("start-after", "")[len("# [start-") : -1]
        for _, target, options in _snippet_includes()
        if target == snippet.resolve()
    }
    unused = sorted(set(starts) - included)
    assert not unused, f"{snippet.name} markers that no document includes: {unused}"


@pytest.mark.parametrize(
    "line",
    [
        "# doc-snippet: requires=Cuda",
        "#doc-snippet: requires=display",
        "# doc-snippet: requires = display",
        "# doc-snippet: requires=gpu",
        "# doc-snippet: locks=renderer",
        "# Doc-Snippet: requires=cuda",
        "# doc-snippet requires=cuda",
        "# doc_snippet: requires=cuda",
        "# docsnippet: locks=physics_backend",
        "# doc-snippets: requires=cuda",
    ],
)
def test_runner_rejects_malformed_or_unknown_directives(line: str) -> None:
    """A typo in a directive fails instead of letting the program run without its requirement."""
    with pytest.raises(ValueError):
        _load_runner().parse_directives(f'"""Doc."""\n{line}\n')


def test_runner_reads_requirements_and_locks() -> None:
    """Directives accumulate across lines and keep their order."""
    source = (
        "# doc-snippet: requires=linux,cuda\n# doc-snippet: requires=display\n# doc-snippet: locks=ovrtx_renderer\n"
    )
    assert _load_runner().parse_directives(source) == {
        "requires": ["linux", "cuda", "display"],
        "locks": ["ovrtx_renderer"],
    }


def test_runner_skips_or_fails_for_missing_requirements(monkeypatch: pytest.MonkeyPatch) -> None:
    """A missing requirement skips the program, unless the strict list names it."""
    runner = _load_runner()
    monkeypatch.setitem(runner.REQUIREMENTS, "cuda", lambda: False)
    monkeypatch.setitem(runner.REQUIREMENTS, "linux", lambda: True)
    assert runner.check_requirements(["linux"], set()) is None
    assert runner.check_requirements(["linux", "cuda"], {"display"}) == "requires cuda"
    with pytest.raises(pytest.fail.Exception, match="mandatory"):
        runner.check_requirements(["linux", "cuda"], {"cuda", "display"})
    # A strict requirement fails even when an earlier, optional requirement is also missing.
    monkeypatch.setitem(runner.REQUIREMENTS, "display", lambda: False)
    with pytest.raises(pytest.fail.Exception, match="cuda"):
        runner.check_requirements(["display", "cuda"], {"cuda"})
    with pytest.raises(ValueError, match="CUDA"):
        runner.check_requirements(["linux"], {"CUDA"})


def test_runner_skips_requirements_named_unavailable(monkeypatch: pytest.MonkeyPatch) -> None:
    """A requirement named unavailable skips the program without probing, and cannot also be strict."""
    runner = _load_runner()

    def probe() -> bool:
        raise AssertionError("An unavailable requirement was probed")

    monkeypatch.setitem(runner.REQUIREMENTS, "display", probe)
    monkeypatch.setitem(runner.REQUIREMENTS, "cuda", lambda: True)
    assert runner.check_requirements(["cuda", "display"], {"cuda"}, frozenset({"display"})) == "requires display"
    assert runner.check_requirements(["cuda"], {"cuda"}, frozenset({"display"})) is None
    monkeypatch.setitem(runner.REQUIREMENTS, "cuda", lambda: False)
    with pytest.raises(pytest.fail.Exception, match="cuda"):
        runner.check_requirements(["display", "cuda"], {"cuda"}, frozenset({"display"}))
    with pytest.raises(ValueError, match="both required and skipped"):
        runner.check_requirements(["cuda"], {"display"}, frozenset({"display"}))
    with pytest.raises(ValueError, match="SKIP names"):
        runner.check_requirements(["cuda"], set(), frozenset({"Display"}))


class _FakeCudaDriver:
    """Stand in for the CUDA driver library with a given initialization status and device count."""

    def __init__(self, init_status: int, devices: int, count_status: int = 0) -> None:
        self.init_status = init_status
        self.devices = devices
        self.count_status = count_status

    def cuInit(self, flags: int) -> int:  # noqa: N802 - the driver's symbol name
        return self.init_status

    def cuDeviceGetCount(self, count) -> int:  # noqa: N802, ANN001 - the driver's symbol name; a ctypes pointer
        count._obj.value = self.devices
        return self.count_status


@pytest.mark.parametrize(
    ("library", "driver", "expected"),
    [
        (None, None, False),
        ("libcuda.so.1", OSError("cannot load"), False),
        ("libcuda.so.1", _FakeCudaDriver(init_status=100, devices=0), False),  # CUDA_ERROR_NO_DEVICE
        ("libcuda.so.1", _FakeCudaDriver(init_status=0, devices=0), False),
        ("libcuda.so.1", _FakeCudaDriver(init_status=0, devices=1, count_status=101), False),
        ("libcuda.so.1", _FakeCudaDriver(init_status=0, devices=1), True),
    ],
)
def test_runner_cuda_probe_requires_an_initialized_device(
    library: str | None, driver: object, expected: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A driver library that is present but fails to initialize or reports no device is not CUDA."""
    runner = _load_runner()

    def load(name: str) -> object:
        if isinstance(driver, Exception):
            raise driver
        return driver

    monkeypatch.setattr(runner.ctypes.util, "find_library", lambda name: library)
    monkeypatch.setattr(runner.ctypes, "CDLL", load)
    assert runner._has_cuda() is expected


@pytest.mark.parametrize(
    "line",
    [
        "# doc-snippet: locks=physics_backend ",
        "    # doc-snippet: locks=physics_backend",
        "# doc-snippet:  locks=physics_backend",
    ],
)
def test_runner_rejects_directives_that_cmake_would_misread(line: str) -> None:
    """CMake reads lock lines only in the exact form, so the runner rejects every other form."""
    with pytest.raises(ValueError):
        _load_runner().parse_directives(f"{line}\n")


@pytest.mark.parametrize(
    "text",
    [
        ".. code-block:: Python",
        ".. code:: py",
        ".. highlight:: python3",
        ".. doctest::",
        "```python",
        "```{code-block} python",
        ">>> import numpy",
    ],
)
def test_inline_python_forms_are_detected(text: str) -> None:
    """Each form that renders Python code in Sphinx or MyST counts as inline Python."""
    assert INLINE_PYTHON.search(f"Intro.\n\n{text}\n")


@pytest.mark.parametrize("text", [".. code-block:: bash", "```javascript", ".. literalinclude:: snippets/a.py"])
def test_other_blocks_are_not_inline_python(text: str) -> None:
    """Shell, JavaScript, and included programs are allowed."""
    assert not INLINE_PYTHON.search(f"Intro.\n\n{text}\n")


@pytest.mark.skipif(sys.platform == "win32", reason="Checks POSIX process groups")
def test_runner_timeout_stops_the_whole_process_group(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """A timed-out snippet fails, and the processes it started stop with it."""
    runner = _load_runner()
    monkeypatch.setattr(runner, "TIMEOUT_SECONDS", 2)
    pid_file = tmp_path / "grandchild.pid"
    snippet = tmp_path / "hang.py"
    snippet.write_text(
        "import subprocess, sys, time\n"
        "child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(600)'])\n"
        f"open({str(pid_file)!r}, 'w').write(str(child.pid))\n"
        "print('started', flush=True)\n"
        "time.sleep(600)\n"
    )
    try:
        with pytest.raises(pytest.fail.Exception, match="(?s)did not finish.*started"):
            runner._run(snippet, tmp_path)
        grandchild = int(pid_file.read_text())
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            try:
                os.kill(grandchild, 0)
            except ProcessLookupError:
                break
            # A killed child stays a zombie until its parent, already gone, would reap it; init reaps it shortly.
            time.sleep(0.1)
        else:
            status = subprocess.run(["ps", "-o", "stat=", "-p", str(grandchild)], capture_output=True, text=True).stdout
            assert status.strip().startswith("Z"), f"Grandchild {grandchild} still runs: {status!r}"
    finally:
        # Do not leave the sleeping grandchild behind when the runner regresses.
        if pid_file.exists():
            try:
                os.kill(int(pid_file.read_text()), 9)
            except ProcessLookupError:
                pass


@pytest.mark.skipif(sys.platform == "win32", reason="Checks X11 and Wayland detection")
@pytest.mark.parametrize("display", ["", ":9999", "203.0.113.1:0"])
def test_runner_display_probe_rejects_unusable_displays(display: str, monkeypatch: pytest.MonkeyPatch) -> None:
    """An unset, unserved, or remote DISPLAY does not count as a desktop session."""
    monkeypatch.setenv("DISPLAY", display)
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)
    runner = _load_runner()

    def connect(name: str) -> None:
        raise AssertionError(f"Probed {name} for DISPLAY={display!r}; only local displays are probed")

    if display.startswith(":"):
        connect = runner.ctypes.CDLL  # A local display may be probed, and :9999 has no server.
    monkeypatch.setattr(runner.ctypes, "CDLL", connect)
    assert not runner._has_display()


def test_python_literal_blocks_are_detected() -> None:
    """A ``::`` block of Python counts as inline Python; prose, shell, and JavaScript blocks do not."""
    text = (
        "Use the API::\n\n    from pxr import Usd\n    stage = Usd.Stage.CreateInMemory()\n\n"
        "Run::\n\n    ./build.sh -r --test\n\n"
        "Register::\n\n    startViewer({ panels: [] });\n\n"
        "Name::\n\n    tests-snippets-isaacsim-common-math\n\n"
        ".. note::\n\n   x = 1\n"
    )
    assert python_literal_blocks(text) == [1]


def test_continuation_uses_only_displayed_context(tmp_path: Path) -> None:
    """A later block can see earlier displayed setup, but cannot see hidden imports or another interpreter."""
    from tools.isaacsim_libraries.docs import inline_snippets

    (tmp_path / "demo.py").write_text("import math\n# start\nassert math.sqrt(4) == 2\n")
    page = "example.rst"
    (tmp_path / page).write_text(
        ".. code-block:: python\n\n    import math\n\n"
        ".. literalinclude:: demo.py\n   :language: python\n   :start-after: # start\n"
    )
    entry = {"page": page, "blocks": ["import math", "math.sqrt"]}
    source, _ = inline_snippets.program(tmp_path, entry)
    script = tmp_path / "demo_case.py"
    script.write_text(source)
    runner = _load_runner()
    assert runner._run(script, tmp_path).returncode == 0
    standalone, _ = inline_snippets.program(tmp_path, {**entry, "blocks": ["math.sqrt"]})
    script.write_text(standalone)
    result = runner._run(script, tmp_path)
    assert result.returncode != 0 and "NameError" in result.stdout
    for selectors in (["math.sqrt", "import math"], ["import math", "import math"], ["math"], ["missing"]):
        with pytest.raises(ValueError):
            inline_snippets.program(tmp_path, {**entry, "blocks": selectors})


def test_cleanup_on_interrupted_continuation(tmp_path: Path) -> None:
    """A failing first step stops the next step but still runs cleanup."""
    from tools.isaacsim_libraries.docs import inline_snippets

    page = "example.rst"
    (tmp_path / page).write_text(
        ".. code-block:: python\n\n    raise RuntimeError('first step')\n\n"
        ".. code-block:: python\n\n    print('second step')\n"
    )
    entry = {"page": page, "blocks": ["first step", "second step"], "cleanup": "print('closed')"}
    source, _ = inline_snippets.program(tmp_path, entry)
    script = tmp_path / "demo_case.py"
    script.write_text(source)
    result = _load_runner()._run(script, tmp_path)
    assert result.returncode != 0
    assert "first step" in result.stdout and "closed" in result.stdout and "second step" not in result.stdout


def test_registered_inputs_and_locks(tmp_path: Path) -> None:
    """Registration counts groups and follows includes, even when the page has no snippets directory."""
    from tools.isaacsim_libraries.docs import inline_snippets, page_code

    registry = tmp_path / page_code.REGISTRY
    registry.parent.mkdir(parents=True)
    page = "docs/isaacsim_libraries/example.rst"
    (tmp_path / page).parent.mkdir(parents=True)
    (tmp_path / page).write_text(".. include:: section.txt\n")
    (tmp_path / page).with_name("section.txt").write_text(".. literalinclude:: example.py\n")
    (tmp_path / page).with_name("example.py").write_text("raise AssertionError\n")
    registry.write_text(
        f'[program.demo]\npage = "{page}"\nblocks = ["one", "two"]\n'
        'locks = ["physics_backend", "ovrtx_renderer"]\nrequires = ["cuda"]\n'
    )
    metadata = inline_snippets.metadata(tmp_path)
    assert metadata["count"] == 1
    assert metadata["locks"] == "ovrtx_renderer;physics_backend"
    assert set(metadata["inputs"].split(";")) == {
        page,
        page_code.REGISTRY.as_posix(),
        "docs/isaacsim_libraries/section.txt",
        "docs/isaacsim_libraries/example.py",
    }


def test_registered_runner_uses_its_own_requirements(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Registry requirements and locks pass through the whole-program validation and skip rules."""
    runner = _load_runner()
    monkeypatch.setattr(runner, "_ROOT", tmp_path)
    monkeypatch.setenv("ISAACSIM_DOC_SNIPPETS_SKIP", "cuda")
    monkeypatch.delenv("ISAACSIM_DOC_SNIPPETS_REQUIRE", raising=False)
    (tmp_path / "pilot.rst").write_text(".. code-block:: python\n\n    raise AssertionError\n")
    entry = {"page": "pilot.rst", "blocks": ["AssertionError"], "requires": ["cuda"], "locks": ["physics_backend"]}
    monkeypatch.setitem(runner._PROGRAMS, "case", entry)
    with pytest.raises(pytest.skip.Exception, match="requires cuda"):
        runner.test_snippet_runs("case", tmp_path)
    entry["requires"] = []
    entry["locks"] = ["unknown"]
    with pytest.raises(ValueError, match="Unknown doc-snippet locks"):
        runner.test_snippet_runs("case", tmp_path)


def test_cleanup_preserves_multiline_text(tmp_path: Path) -> None:
    """The cleanup harness must not indent or change a multiline literal inside the example."""
    from tools.isaacsim_libraries.docs import inline_snippets

    page = "example.rst"
    (tmp_path / page).write_text('.. code-block:: python\n\n    message = """first\n    second"""\n')
    entry = {"page": page, "blocks": ["message"], "check": "assert message == 'first\\nsecond'", "cleanup": "pass"}
    source, _ = inline_snippets.program(tmp_path, entry)
    script = tmp_path / "demo_case.py"
    script.write_text(source)
    assert _load_runner()._run(script, tmp_path).returncode == 0
    entry["check"] = "raise RuntimeError('wrong output')"
    script.write_text(inline_snippets.program(tmp_path, entry)[0])
    assert _load_runner()._run(script, tmp_path).returncode != 0


@pytest.mark.parametrize("directive", ["requires=display", "locks=physics_backend"])
def test_inline_directives_cannot_skip_tests(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, directive: str) -> None:
    """A copied block cannot declare its own skip conditions or change CTest resource locks."""
    runner = _load_runner()
    monkeypatch.setattr(runner, "_ROOT", tmp_path)
    monkeypatch.setenv("ISAACSIM_DOC_SNIPPETS_SKIP", "display")
    monkeypatch.delenv("ISAACSIM_DOC_SNIPPETS_REQUIRE", raising=False)
    (tmp_path / "pilot.rst").write_text(f".. code-block:: python\n\n    # doc-snippet: {directive}\n    print(1)\n")
    monkeypatch.setitem(runner._PROGRAMS, "case", {"page": "pilot.rst", "blocks": ["print"]})
    with pytest.raises(ValueError, match="registry"):
        try:
            runner.test_snippet_runs("case", tmp_path)
        except pytest.skip.Exception:
            pytest.fail("An embedded directive skipped a registered test")


@pytest.mark.parametrize("exit_code", ["import sys; sys.exit(0)", "import os; os._exit(0)", "pass"])
def test_inline_completion(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, exit_code: str) -> None:
    """Only a process that reaches the last check can pass."""
    runner = _load_runner()
    monkeypatch.setattr(runner, "_ROOT", tmp_path)
    (tmp_path / "pilot.rst").write_text(
        f".. code-block:: python\n\n    {exit_code}  # first\n\n.. code-block:: python\n\n    result = 42\n"
    )
    entry = {"page": "pilot.rst", "blocks": ["first", "result"], "check": "assert result == 42"}
    monkeypatch.setitem(runner._PROGRAMS, "case", entry)
    if exit_code == "pass":
        runner.test_snippet_runs("case", tmp_path)
    else:
        with pytest.raises(pytest.fail.Exception, match="completion"):
            runner.test_snippet_runs("case", tmp_path)


def test_inline_inputs_reject_cmake_separator(tmp_path: Path) -> None:
    """A nested include name cannot split into two CMake dependencies."""
    from tools.isaacsim_libraries.docs import inline_snippets, page_code

    registry = tmp_path / page_code.REGISTRY
    registry.parent.mkdir(parents=True)
    page = "docs/isaacsim_libraries/example.rst"
    registry.write_text(f'[program.demo]\npage = "{page}"\nblocks = ["print"]\n')
    (tmp_path / page).parent.mkdir(parents=True)
    (tmp_path / page).write_text(".. include:: section.txt\n")
    (tmp_path / page).with_name("section.txt").write_text(".. literalinclude:: a;b.py\n")
    (tmp_path / page).with_name("a;b.py").write_text("print(1)\n")
    with pytest.raises(ValueError, match="semicolon"):
        inline_snippets.metadata(tmp_path)


def test_relocated_inline_runner(tmp_path: Path) -> None:
    """A restored test finds its own registry and tools even when started below the checkout root."""
    scripts = "tools/isaacsim_libraries/docs"
    snippets = "source/libraries/testing/snippets"
    for path in (f"{scripts}/page_code.py", f"{scripts}/inline_snippets.py", f"{snippets}/test_doc_snippets.py"):
        (tmp_path / path).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(REPOSITORY_ROOT / path, tmp_path / path)
    page = "docs/isaacsim_libraries/pilot guide.rst"
    (tmp_path / page).parent.mkdir(parents=True)
    (tmp_path / page).write_text(".. code-block:: python\n\n    result = 42\n")
    (tmp_path / snippets / "inline_snippets.toml").write_text(
        f'[program.pilot]\npage = "{page}"\nblocks = ["result"]\ncheck = "assert result == 42"\n'
    )
    env = {**os.environ, "PYTHONPATH": "", "ISAACSIM_DOC_SNIPPETS_INLINE": "1", "PYTEST_DISABLE_PLUGIN_AUTOLOAD": "1"}
    env.pop("ISAACSIM_DOC_SNIPPETS_DIR", None)
    result = subprocess.run(
        [sys.executable, "-m", "pytest", "-q", "libraries/testing/snippets/test_doc_snippets.py"],
        cwd=tmp_path / "source",
        env=env,
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert result.returncode == 0 and "1 passed" in result.stdout, result.stdout + result.stderr


def test_inline_checks_survive_python_optimization(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """The registry must still detect a missing displayed import when assertions are disabled in the caller."""
    runner = _load_runner()
    monkeypatch.setattr(runner, "_ROOT", tmp_path)
    monkeypatch.setenv("PYTHONOPTIMIZE", "1")
    (tmp_path / "pilot.rst").write_text(".. code-block:: python\n\n    class Cube: pass\n")
    entry = {"page": "pilot.rst", "blocks": ["class Cube"], "check": "assert Cube and Stage"}
    monkeypatch.setitem(runner._PROGRAMS, "case", entry)
    with pytest.raises(pytest.fail.Exception, match="NameError"):
        runner.test_snippet_runs("case", tmp_path)
