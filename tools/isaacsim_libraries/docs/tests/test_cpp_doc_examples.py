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

"""Check the pages and configuration that tests-docs-cpp compiles, and the rules that select its programs."""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import textwrap
from pathlib import Path

import pytest

from tools.isaacsim_libraries.docs import cpp_doc_examples

MODULE_PAGE = "source/libraries/isaacsim/demo/widget/docs/api_cpp.rst"
GUIDE_PAGE = "docs/isaacsim_libraries/guide.rst"
STANDARDS_PAGE = "docs/isaacsim_libraries/development/coding-standards/style.rst"


def _block(code: str, language: str = "cpp") -> str:
    return f".. code-block:: {language}\n\n" + textwrap.indent(textwrap.dedent(code).strip("\n"), "    ") + "\n\n"


@pytest.fixture(name="root")
def _root(tmp_path: Path) -> Path:
    module = tmp_path / "source" / "libraries" / "isaacsim" / "demo" / "widget"
    (module / "docs").mkdir(parents=True)
    (module / "CMakeLists.txt").write_text("isaacsim_add_module(\n    NAME isaacsim.demo.widget\n)\n")
    (module / "docs" / "api_cpp.rst").write_text(
        "Guide\n=====\n\n"
        + _block("#include <demo/Widget.hpp>\n\nWidget widget;")
        + "Prose.\n\n"
        + _block("struct Point\n{\n    int x;\n};")
        + _block("// Incorrect: no semicolon\nwidget.run()")
    )
    (tmp_path / "docs" / "isaacsim_libraries" / "development" / "coding-standards").mkdir(parents=True)
    return tmp_path


def test_repository_pages_and_configuration_are_valid():
    programs, skipped, errors = cpp_doc_examples.plan()
    assert errors == []
    assert programs, "no documentation page has inline C or C++ blocks"
    assert set(skipped) <= set(cpp_doc_examples.discover())


def test_progressive_selection(root: Path) -> None:
    """The prefix keeps earlier setup and the standalone sees no hidden declarations."""
    (root / MODULE_PAGE).write_text(
        _block("struct Setup {};")
        + _block("broken")
        + _block("Setup step;")
        + _block("int later = DEMO_OTHER;")
        + _block("int independent = 0;")
    )
    settings = {
        "preamble": "int hidden;",
        "preamble_reason": "External context.",
        "targets": ["isaacsim::demo-other"],
        "targets_reason": "Only the later step needs this dependency.",
        "file_scope": [{"match": "struct Setup", "reason": "Type."}],
        "exclude": [{"match": "broken", "reason": "Partial syntax."}],
        "milestone": [{"match": "Setup step", "reason": "Build before the later step."}],
        "standalone": [{"match": "independent", "reason": "A fresh start."}],
    }
    inventory = []
    programs, _, errors = cpp_doc_examples.plan(root, {MODULE_PAGE: settings}, inventory=inventory)
    assert not errors
    whole, prefix, alone = programs
    assert whole.extra_targets == ["isaacsim::demo-other"]
    assert whole.targets == prefix.targets == alone.targets
    assert not prefix.extra_targets and not alone.extra_targets
    assert "later" in whole.source and "later" not in prefix.source
    assert "hidden" in prefix.source and "broken" not in prefix.source
    assert prefix.source.index("struct Setup") < prefix.source.index("int main") < prefix.source.index("Setup step")
    assert "independent" in alone.source and "hidden" not in alone.source and "Setup" not in alone.source
    assert any("Partial syntax." in line for line in inventory)
    assert any("whole page" in line for line in inventory)
    output = (
        f"{MODULE_PAGE}:5: error one\n{MODULE_PAGE} [{prefix.name}]:5: error two\n"
        f"bin/{prefix.name}: undefined reference\nbin/{whole.name}: undefined reference"
    )
    assert cpp_doc_examples._citations(output, whole) == [output.splitlines()[i] for i in (0, 3)]
    assert cpp_doc_examples._citations(output, prefix) == [output.splitlines()[i] for i in (1, 2)]


@pytest.mark.parametrize("other", ["milestone", "standalone", "exclude"])
def test_milestone_conflicts(root: Path, other: str) -> None:
    """A milestone must be selected once and cannot be excluded or standalone."""
    item = {"match": "struct Point", "reason": "A setup block."}
    settings = {"milestone": [item]}
    settings.setdefault(other, []).append(item)
    _, _, errors = cpp_doc_examples.plan(root, {MODULE_PAGE: settings})
    assert errors


def test_module_page_needs_no_entry_and_links_its_module(root):
    programs, skipped, errors = cpp_doc_examples.plan(root, {})
    assert errors == [] and skipped == {}
    (program,) = programs
    assert (program.page, program.language, program.targets) == (MODULE_PAGE, "cpp", ["isaacsim::demo-widget"])
    assert f'#line 6 "{MODULE_PAGE}"\n#include <demo/Widget.hpp>' in program.source
    assert f'#line 7 "{MODULE_PAGE}"\n\n    Widget widget;' in program.source


def test_selections_apply_to_the_one_block_they_match(root):
    config = {
        MODULE_PAGE: {
            "file_scope": [{"match": "struct Point", "reason": "Type definition."}],
            "exclude": [{"match": "// Incorrect", "reason": "Shows a mistake."}],
            "preamble": "struct Widget\n{\n    void run() {}\n};",
            "preamble_reason": "The reader supplies the widget type.",
            "targets": ["isaacsim::demo-other", "CUDA::toolkit"],
            "targets_reason": "The example uses both.",
        }
    }
    (program,), _, errors = cpp_doc_examples.plan(root, config)
    assert errors == []
    head, main = program.source.split("int main()")
    assert "struct Point" in head and "struct Point" not in main
    assert "widget.run()" not in program.source
    assert head.index(f'#line 1 "{MODULE_PAGE} [preamble]"') < head.index("#include <demo/Widget.hpp>")
    assert program.targets == ["CUDA::toolkit", "isaacsim::demo-other", "isaacsim::demo-widget"]


@pytest.mark.parametrize(
    ("settings", "message"),
    [
        ({"exclude": [{"match": "absent text", "reason": "r"}]}, "must hit exactly one block (hits: none)"),
        ({"exclude": [{"match": "widget", "reason": "r"}]}, "must hit exactly one block (hits: 4, 19)"),
        ({"exclude": [{"match": "// Incorrect"}]}, "needs a non-empty match and reason"),
        ({"file_scope": [{"match": "struct Point", "reason": " "}]}, "needs a non-empty match and reason"),
        ({"file_scope": {"match": "struct Point", "reason": "r"}}, "file_scope must be a list"),
        (
            {
                "exclude": [{"match": "struct Point", "reason": "r"}],
                "file_scope": [{"match": "struct Point", "reason": "r"}],
            },
            "both file_scope and exclude",
        ),
        (42, "expected a table of page settings"),
        ({"preamble": 42, "preamble_reason": "r"}, "preamble must be a string"),
        ({"preamble": "int x;", "preamble_reason": True}, "preamble needs a non-empty preamble_reason"),
        ({"preamble": "int x;"}, "preamble needs a non-empty preamble_reason"),
        ({"preamble_reason": "r"}, "preamble_reason without preamble"),
        ({"targets": ["isaacsim::other"]}, "targets needs a non-empty targets_reason"),
        ({"targets": ["Other::thing"], "targets_reason": "r"}, "targets must be a list"),
        ({"skip": "Placeholder names."}, "skip is only for the pages in SKIP_ALLOWED"),
        ({"skips": "typo"}, "unknown keys ['skips']"),
        ({"targets": ["isaacsim::demo-widget"], "targets_reason": "r"}, "which the page links already"),
    ],
)
def test_invalid_entries_fail(root, settings, message):
    _, _, errors = cpp_doc_examples.plan(root, {MODULE_PAGE: settings})
    assert any(message in error for error in errors), errors


@pytest.mark.parametrize(
    ("settings", "message"),
    [
        ({"skip": "  "}, "skip needs a reason"),
        ({"skip": "Placeholder names.", "preamble": "int x;", "preamble_reason": "r"}, "takes no other keys"),
    ],
)
def test_invalid_skip_entries_fail(root, settings, message):
    (root / STANDARDS_PAGE).write_text(_block("int value = 1;"))
    _, _, errors = cpp_doc_examples.plan(root, {STANDARDS_PAGE: settings})
    assert any(message in error for error in errors), errors


def test_excluding_every_block_of_a_language_fails(root):
    (root / MODULE_PAGE).write_text(_block("int a = 1;", "c") + _block("int b = 2;") + _block("int c = 3;"))
    exclude = [{"match": "int b", "reason": "r"}, {"match": "int c", "reason": "r"}]
    programs, _, errors = cpp_doc_examples.plan(root, {MODULE_PAGE: {"exclude": exclude}})
    assert errors == [f"{MODULE_PAGE}: exclude removes every cpp block, so nothing would be compiled"]
    assert [program.language for program in programs] == ["c"]
    programs, _, errors = cpp_doc_examples.plan(root, {MODULE_PAGE: {"exclude": exclude[:1]}})
    assert errors == [] and [program.language for program in programs] == ["cpp", "c"]


def test_entry_for_a_page_without_blocks_is_stale(root):
    (root / GUIDE_PAGE).write_text("Guide\n=====\n\n" + _block("echo hi", "bash"))
    _, _, errors = cpp_doc_examples.plan(root, {GUIDE_PAGE: {"skip": "Placeholder names."}})
    assert errors == [f"{GUIDE_PAGE}: configured, but not a page in scope with inline C or C++ blocks"]


def test_page_outside_a_module_must_name_targets_or_be_skipped(root):
    (root / GUIDE_PAGE).write_text(_block("int value = 1;", "c++"))
    programs, _, errors = cpp_doc_examples.plan(root, {})
    assert [program.page for program in programs] == [GUIDE_PAGE, MODULE_PAGE]
    assert errors == [f"{GUIDE_PAGE}: not in a module's docs directory; name its targets, or skip it with a reason"]
    programs, _, errors = cpp_doc_examples.plan(
        root, {GUIDE_PAGE: {"targets": ["isaacsim::demo-widget"], "targets_reason": "r"}}
    )
    assert errors == [] and programs[0].extra_targets == ["isaacsim::demo-widget"]


def test_skip_is_limited_to_the_allowed_pages(root):
    for page in (GUIDE_PAGE, STANDARDS_PAGE):
        (root / page).write_text(_block("int value = 1;", "c++"))
    config = {page: {"skip": "Placeholder names."} for page in (GUIDE_PAGE, STANDARDS_PAGE)}
    programs, skipped, errors = cpp_doc_examples.plan(root, config)
    assert errors == [f"{GUIDE_PAGE}: skip is only for the pages in SKIP_ALLOWED; compile the page instead"]
    assert skipped == {STANDARDS_PAGE: "Placeholder names."}
    assert [program.page for program in programs] == [MODULE_PAGE]


def test_allowed_skips_name_repository_pages():
    pages = cpp_doc_examples.discover()
    for allowed in cpp_doc_examples.SKIP_ALLOWED:
        assert any(page.startswith(allowed) for page in pages), f"{allowed} names no page with C or C++ blocks"
    _, skipped, _ = cpp_doc_examples.plan()
    for page in cpp_doc_examples.EXCLUDE_ALL_ALLOWED:
        assert skipped.get(page, "").startswith("every cpp block is excluded"), f"{page} no longer excludes every block"


def test_exclude_may_remove_every_block_only_on_allowed_pages(root, monkeypatch):
    exclude = [{"match": "int only", "reason": "In-tree only."}]
    (root / MODULE_PAGE).write_text(_block("int only = 1;"))
    _, skipped, errors = cpp_doc_examples.plan(root, {MODULE_PAGE: {"exclude": exclude}})
    assert errors == [f"{MODULE_PAGE}: exclude removes every cpp block, so nothing would be compiled"]
    monkeypatch.setattr(cpp_doc_examples, "EXCLUDE_ALL_ALLOWED", (MODULE_PAGE,))
    programs, skipped, errors = cpp_doc_examples.plan(root, {MODULE_PAGE: {"exclude": exclude}})
    assert errors == [] and programs == []
    assert skipped == {MODULE_PAGE: "every cpp block is excluded: In-tree only."}
    (root / MODULE_PAGE).write_text(_block("int only = 1;") + _block("int added = missing;"))
    (program,), skipped, errors = cpp_doc_examples.plan(root, {MODULE_PAGE: {"exclude": exclude}})
    assert errors == [] and skipped == {} and "int added = missing;" in program.source


def test_preamble_cannot_serve_c_and_cpp_blocks(root):
    (root / MODULE_PAGE).write_text(_block("int a = 1;", "c") + _block("int b = 2;"))
    _, _, errors = cpp_doc_examples.plan(root, {MODULE_PAGE: {"preamble": "int x;", "preamble_reason": "r"}})
    assert errors == [f"{MODULE_PAGE}: a preamble is C or C++, so it cannot serve a page with blocks in both"]


@pytest.mark.parametrize(("value", "expected"), [("3", 3), ("", None), ("0", None), ("x", None)])
def test_jobs_follow_the_ctest_build_budget(monkeypatch, value, expected):
    monkeypatch.setenv("CMAKE_BUILD_PARALLEL_LEVEL", value)
    assert cpp_doc_examples._default_jobs() == (expected or os.cpu_count() or 1)


def test_python_only_module_has_no_native_target(root):
    cmake = root / "source" / "libraries" / "isaacsim" / "demo" / "widget" / "CMakeLists.txt"
    cmake.write_text("isaacsim_add_python_module(\n    NAME isaacsim.demo.widget\n)\n")
    assert cpp_doc_examples.module_target(MODULE_PAGE, root) is None
    cmake.write_text("isaacsim_add_header_module(\n    NAME isaacsim.demo.widget\n)\n")
    assert cpp_doc_examples.module_target(MODULE_PAGE, root) == "isaacsim::demo-widget"


def test_scope_skips_snippets_includes_and_other_languages(root):
    docs = root / "source" / "libraries" / "isaacsim" / "demo" / "widget" / "docs"
    (docs / "snippets").mkdir()
    (docs / "snippets" / "page.rst").write_text(_block("int ignored = 0;"))
    (docs / "example.cpp").write_text("int main() { return 0; }\n")
    (docs / "tutorial.md").write_text("# T\n\n```c\nint fenced = 0;\n```\n")
    (docs / "include.rst").write_text(".. literalinclude:: example.cpp\n\n" + _block("x = 1", "python"))
    pages = cpp_doc_examples.discover(root)
    assert sorted(pages) == [MODULE_PAGE, str(Path(MODULE_PAGE).with_name("tutorial.md").as_posix())]
    (fenced,) = pages[str(Path(MODULE_PAGE).with_name("tutorial.md").as_posix())]
    assert (fenced.language, fenced.text_line) == ("c", 4)


def test_page_of_definitions_only_gets_an_entry_point(root):
    (root / MODULE_PAGE).write_text(_block("void update()\n{\n}"))
    config = {MODULE_PAGE: {"file_scope": [{"match": "void update()", "reason": "Function definition."}]}}
    (program,), _, errors = cpp_doc_examples.plan(root, config)
    assert errors == []
    assert program.source.count("int main()") == 1


def test_c_and_cpp_blocks_of_one_page_build_separate_programs(root):
    (root / MODULE_PAGE).write_text(_block("int a = 1;", "c") + _block("int b = 2;"))
    programs, _, errors = cpp_doc_examples.plan(root, {})
    assert errors == []
    assert [(p.language, "int a" in p.source, "int b" in p.source) for p in programs] == [
        ("cpp", False, True),
        ("c", True, False),
    ]
    assert len({program.name for program in programs}) == 2


def test_included_blocks_compile_in_place_and_cite_their_file(root):
    docs = root / "source" / "libraries" / "isaacsim" / "demo" / "widget" / "docs"
    (docs / "fragment.rst").write_text("Fragment\n\n" + _block("int included = 2;"))
    (root / MODULE_PAGE).write_text(
        _block("int first = 1;") + ".. include:: fragment.rst\n\n" + _block("int last = 3;")
    )
    programs, _, errors = cpp_doc_examples.plan(root, {})
    assert errors == []
    (program,) = [program for program in programs if program.page == MODULE_PAGE]
    fragment = "source/libraries/isaacsim/demo/widget/docs/fragment.rst"
    assert f'#line 5 "{fragment}"\n    int included = 2;' in program.source
    assert program.source.index("first") < program.source.index("included") < program.source.index("last")


def test_milestone_cites_included_fragments(root: Path) -> None:
    """Report only the included source labels for the failing variant."""
    page = root / MODULE_PAGE
    page.write_text(".. include:: fragment.txt\n")
    fragment = page.with_name("fragment.txt")
    fragment.write_text(_block("int broken = missing;"))
    config = {MODULE_PAGE: {"milestone": [{"match": "broken", "reason": "First step."}]}}
    (whole, prefix), _, errors = cpp_doc_examples.plan(root, config)
    assert not errors
    label = f"{fragment.relative_to(root).as_posix()} [{prefix.name}]"
    assert label in prefix.source
    diagnostic = f"{label}:3: error: missing"
    output = f"{diagnostic}\n{MODULE_PAGE}:5: error: another block"
    assert cpp_doc_examples._citations(output, prefix) == [diagnostic]
    assert diagnostic not in cpp_doc_examples._citations(output, whole)


def test_myst_code_block_with_a_caption_is_compiled(root):
    page = MODULE_PAGE.replace("api_cpp.rst", "guide.md")
    (root / page).write_text("# Guide\n\n```{code-block} cpp\n:caption: Widget\nint captioned = 1;\n```\n")
    programs, _, errors = cpp_doc_examples.plan(root, {})
    assert errors == []
    (program,) = [program for program in programs if program.page == page]
    assert f'#line 5 "{page}"\n    int captioned = 1;' in program.source


@pytest.mark.parametrize(
    ("text", "message"),
    [
        ("```{code-block} cpp\n:tab-width: 4\nint x = 1;\n```\n", "guide.md:3: unsupported MyST code-block option"),
        ("```{code-block} c\n---\ncaption: X\n---\nint x = 1;\n```\n", "guide.md:3: MyST code-block options in YAML"),
        ("```{include} missing.md\n```\n", "guide.md:3: include not found: missing.md"),
        ("```{literalinclude} example.cpp\n```\n", "guide.md:3: MyST literalinclude is not supported"),
    ],
)
def test_blocks_that_cannot_be_read_fail_the_check(root, text, message):
    page = MODULE_PAGE.replace("api_cpp.rst", "guide.md")
    (root / page).write_text("# Guide\n\n" + text)
    _, _, errors = cpp_doc_examples.plan(root, {})
    assert any(error.startswith(f"{page}: ") and message in error for error in errors), errors


def test_unread_blocks_of_other_languages_and_generated_includes_are_ignored(root, monkeypatch):
    page = MODULE_PAGE.replace("api_cpp.rst", "guide.md")
    (root / page).write_text("```{code-block} python\n:tab-width: 4\nx = 1\n```\n")
    (root / GUIDE_PAGE).write_text(".. include:: _generated.txt\n")
    monkeypatch.setattr(cpp_doc_examples, "GENERATED_INCLUDES", ("docs/isaacsim_libraries/_generated.txt",))
    _, _, errors = cpp_doc_examples.plan(root, {})
    assert errors == []
    monkeypatch.setattr(cpp_doc_examples, "GENERATED_INCLUDES", ())
    _, _, errors = cpp_doc_examples.plan(root, {})
    assert errors == [f"{GUIDE_PAGE}: {GUIDE_PAGE}:1: include not found: _generated.txt"]


def test_generated_includes_are_all_used():
    unresolved = set()
    for page in cpp_doc_examples.REPOSITORY_ROOT.glob("docs/isaacsim_libraries/**/*.rst"):
        for block in cpp_doc_examples.page_code.parse_page(page):
            if block.kind == "include" and block.error.startswith("include not found: "):
                target = block.error.removeprefix("include not found: ")
                resolved = cpp_doc_examples.page_code._resolve_include(page, target)
                unresolved.add(cpp_doc_examples._relative(resolved, cpp_doc_examples.REPOSITORY_ROOT))
    for pattern in cpp_doc_examples.GENERATED_INCLUDES:
        assert any(Path(path).match(pattern) for path in unresolved), f"{pattern} matches no include"


def test_build_root_is_replaced_only_when_this_command_created_it(tmp_path):
    owned = tmp_path / "owned"
    assert cpp_doc_examples._prepare_build_root(owned) is None
    (owned / "stale.txt").write_text("old")
    assert cpp_doc_examples._prepare_build_root(owned) is None
    assert sorted(path.name for path in owned.iterdir()) == [cpp_doc_examples.OWNER_MARKER]
    foreign = tmp_path / "foreign"
    foreign.mkdir()
    (foreign / "keep.txt").write_text("keep")
    assert "not created by this command" in cpp_doc_examples._prepare_build_root(foreign)
    assert (foreign / "keep.txt").read_text() == "keep"
    link = tmp_path / "link"
    link.symlink_to(owned, target_is_directory=True)
    assert "symbolic link" in cpp_doc_examples._prepare_build_root(link)
    assert owned.joinpath(cpp_doc_examples.OWNER_MARKER).is_file()
    empty = tmp_path / "empty"
    empty.mkdir()
    assert cpp_doc_examples._prepare_build_root(empty) is None


def test_citations_name_only_the_program_page():
    program = cpp_doc_examples.Program(MODULE_PAGE, "cpp", "demo-widget-docs-api_cpp-cpp")
    cited = [
        f"{MODULE_PAGE}:7:5: error: 'missing' was not declared in this scope",
        f"/build/src/{MODULE_PAGE}:9:(.text+0x9): undefined reference to `absent()'",
        "collect2: error: ld returned 1 exit status [demo-widget-docs-api_cpp-cpp]",
    ]
    other = [
        f"other/{MODULE_PAGE.replace('api_cpp', 'api_cpp_more')}:3:1: error: unrelated",
        f"my{MODULE_PAGE}:3:1: error: a page whose path ends with this one",
        "[4/10] Building CXX object CMakeFiles/demo-widget-docs-api_cpp-cpp.dir/demo-widget-docs-api_cpp-cpp.cpp.o",
        "FAILED: bin/other-program",
    ]
    output = "\n".join([other[0], cited[0], other[1], cited[1], other[2], cited[2], other[3]])
    assert cpp_doc_examples._citations(output, program) == cited


def _toolchain() -> bool:
    """Return whether CMake and Ninja run and a GNU-style C++ compiler is on PATH."""
    for tool in ("cmake", "ninja"):
        try:
            subprocess.run([tool, "--version"], capture_output=True, check=True, timeout=60)
        except (OSError, subprocess.SubprocessError):
            return False
    return bool(shutil.which(os.environ.get("CXX", "c++")) or shutil.which("g++"))


def test_compile_cites_page_lines_and_flags_unneeded_targets(root, capsys):
    if not _toolchain():
        # tests-docs-cpp-tool sets this, so the native CTest partition cannot skip the test silently.
        if os.environ.get("ISAACSIM_REQUIRE_DOC_TOOLCHAIN") == "1":
            pytest.fail("ISAACSIM_REQUIRE_DOC_TOOLCHAIN=1, but CMake, Ninja or a C++ compiler cannot run")
        pytest.skip("needs CMake, Ninja and a C++ compiler")
    environment = root / "developer-environment"
    package = environment / "lib" / "cmake" / "demo"
    package.mkdir(parents=True)
    (package / "demoConfig.cmake").write_text('include("${CMAKE_CURRENT_LIST_DIR}/demoTargets.cmake")\n')
    (package / "demoTargets.cmake").write_text(
        "if(NOT TARGET isaacsim::demo-widget)\n"
        "add_library(isaacsim::demo-widget INTERFACE IMPORTED)\n"
        "add_library(isaacsim::demo-other INTERFACE IMPORTED)\n"
        "add_library(isaacsim::demo-unused INTERFACE IMPORTED)\n"
        "set_target_properties(isaacsim::demo-other PROPERTIES INTERFACE_COMPILE_DEFINITIONS DEMO_OTHER=1)\n"
        "endif()\n"
    )
    pages = {
        MODULE_PAGE: _block("int value = DEMO_OTHER;"),
        MODULE_PAGE.replace("api_cpp", "compile_error"): _block("int a = 1;\nint b = missing;"),
        MODULE_PAGE.replace("api_cpp", "link_error"): _block("int absent();") + _block("int c = absent();"),
        MODULE_PAGE.replace("api_cpp", "narrowing"): _block("double d = 1.5;\nint e{ d };"),
        MODULE_PAGE.replace("api_cpp", "nodiscard"): _block("[[nodiscard]] int f();", "cpp") + _block("f();"),
        # An uncalled helper, like common/array's acquireStagingWrite: its missing symbol must still fail.
        MODULE_PAGE.replace("api_cpp", "uncalled"): _block(
            "int absentHelper();\nint helper()\n{\n    return absentHelper();\n}"
        ),
    }
    for page, text in pages.items():
        (root / page).write_text(text)
    link_error = MODULE_PAGE.replace("api_cpp", "link_error")
    nodiscard = MODULE_PAGE.replace("api_cpp", "nodiscard")
    extra = {"targets": ["isaacsim::demo-other", "isaacsim::demo-unused"], "targets_reason": "r"}
    config = {
        MODULE_PAGE: extra,
        link_error: {"file_scope": [{"match": "int absent();", "reason": "Declaration."}]},
        nodiscard: {"file_scope": [{"match": "[[nodiscard]]", "reason": "Declaration."}]},
        MODULE_PAGE.replace("api_cpp", "uncalled"): {"file_scope": [{"match": "int helper()", "reason": "Helper."}]},
    }
    programs, _, errors = cpp_doc_examples.plan(root, config)
    assert errors == []
    arguments = argparse.Namespace(
        developer_environment=environment,
        prefix_path=[],
        build_root=root / "build",
        cmake=Path(shutil.which("cmake") or "cmake"),
        generator="Ninja",
        generator_platform="",
        generator_toolset="",
        make_program="",
        config="Release",
        jobs=4,
        # The library build's section garbage collection, which would drop the uncalled helper.
        define=["CMAKE_CXX_FLAGS=-ffunction-sections", "CMAKE_EXE_LINKER_FLAGS=-Wl,--gc-sections"],
    )
    failures = cpp_doc_examples._compile(arguments, programs)
    by_page = {failure.split()[1]: failure for failure in failures if failure.startswith("FAIL ")}
    assert sorted(by_page) == sorted(set(pages) - {MODULE_PAGE})
    assert (
        f"{MODULE_PAGE.replace('api_cpp', 'compile_error')}:4:"
        in by_page[MODULE_PAGE.replace("api_cpp", "compile_error")]
    )
    # GNU ld adds the section offset after the line: "page.rst:7:(.text+0x9): undefined reference".
    assert re.search(rf"{re.escape(link_error)}:7:.*undefined reference", by_page[link_error])
    assert f"{MODULE_PAGE.replace('api_cpp', 'narrowing')}:4:" in by_page[MODULE_PAGE.replace("api_cpp", "narrowing")]
    assert f"{nodiscard}:7:" in by_page[nodiscard]
    uncalled = MODULE_PAGE.replace("api_cpp", "uncalled")
    assert re.search(rf"{re.escape(uncalled)}:6:.*undefined reference", by_page[uncalled])
    capsys.readouterr()

    for page in set(pages) - {MODULE_PAGE}:
        (root / page).unlink()
    del config[link_error], config[nodiscard], config[uncalled]
    programs, _, errors = cpp_doc_examples.plan(root, config)
    assert errors == []
    failures = cpp_doc_examples._compile(arguments, programs)
    assert failures == [
        f"{MODULE_PAGE}: the cpp program builds without its targets entry isaacsim::demo-unused; remove the entry"
    ]

    # A later header masks a missing declaration when compiling the complete page.
    (root / MODULE_PAGE).write_text(
        _block("std::vector<int> values;") + _block("#include <vector>\nint later = DEMO_OTHER;")
    )
    config[MODULE_PAGE] = {
        **extra,
        "milestone": [{"match": "values", "reason": "First use before the later header."}],
    }
    programs, _, errors = cpp_doc_examples.plan(root, config)
    assert not errors
    failures = cpp_doc_examples._compile(arguments, programs)
    assert len(failures) == 1 and "milestone" in failures[0]
    assert cpp_doc_examples._built(arguments.build_root / "programs", programs[0].name)


@pytest.mark.parametrize("options", ["", "   :start-after: START\n"])
def test_nested_generated_include_uses_document_directory(root, monkeypatch, options):
    guide = root / GUIDE_PAGE
    guide.write_text(".. include:: sub/outer.txt\n" + options)
    sub = guide.parent / "sub"
    sub.mkdir()
    (sub / "outer.txt").write_text("START\n.. include:: _generated.txt\n")
    monkeypatch.setattr(cpp_doc_examples, "GENERATED_INCLUDES", ("docs/isaacsim_libraries/_generated.txt",))
    assert GUIDE_PAGE not in cpp_doc_examples.discover(root)
    monkeypatch.setattr(cpp_doc_examples, "GENERATED_INCLUDES", ("docs/isaacsim_libraries/sub/_generated.txt",))
    (block,) = cpp_doc_examples.discover(root)[GUIDE_PAGE]
    assert block.page == sub / "outer.txt"
    assert block.error == "include not found: _generated.txt"
