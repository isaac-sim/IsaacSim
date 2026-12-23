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

"""Behavioral tests for the documentation page extractor, page_code.py."""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from tools.isaacsim_libraries.docs import page_code

REPOSITORY_ROOT = Path(__file__).resolve().parents[4]
SCRIPT = str(REPOSITORY_ROOT / "tools" / "isaacsim_libraries" / "docs" / "page_code.py")

PAGE = textwrap.dedent("""\
    Title
    =====

    .. code-block:: c++
       :caption: First

       #include <vector>
       using namespace std;
       int value = 1;

    Prose between blocks.

    .. code-block:: cpp

       int value = 2;
           // nested indent kept

    .. literalinclude:: snippets/demo.py
       :language: python
       :start-after: # [start-demo]
       :end-before: # [end-demo]

    .. code-block:: bash

       echo done
    """)

SNIPPET = "import os\n# [start-demo]\nprint(os.sep)\n# [end-demo]\nassert True\n"


@pytest.fixture(name="module")
def _module():
    return page_code


@pytest.fixture(name="page")
def _page(tmp_path: Path) -> Path:
    (tmp_path / "snippets").mkdir()
    (tmp_path / "snippets" / "demo.py").write_text(SNIPPET)
    page = tmp_path / "page.rst"
    page.write_text(PAGE)
    return page


def test_rst_blocks_skip_options_and_keep_relative_indent(module, page):
    blocks = module.parse_page(page)
    assert [(b.kind, b.language) for b in blocks] == [
        ("code-block", "cpp"),
        ("code-block", "cpp"),
        ("literalinclude", "python"),
        ("code-block", "bash"),
    ]
    assert blocks[0].text == "#include <vector>\nusing namespace std;\nint value = 1;"
    assert blocks[1].text == "int value = 2;\n    // nested indent kept"
    assert blocks[0].line == 4


def test_literalinclude_applies_start_after_and_end_before(module, page):
    include = module.parse_page(page)[2]
    assert include.error == ""
    assert include.text == "print(os.sep)"


def test_missing_marker_is_reported_not_silently_empty(module, page):
    page.write_text(PAGE.replace("# [end-demo]", "# [end-missing]"))
    include = module.parse_page(page)[2]
    assert "end-before" in include.error
    assert include.text == ""


def test_repository_relative_include_resolves_from_git_root(module, tmp_path):
    (tmp_path / ".git").mkdir()
    (tmp_path / "source").mkdir()
    (tmp_path / "source" / "main.py").write_text("print('hi')\n")
    docs = tmp_path / "docs" / "pages"
    docs.mkdir(parents=True)
    page = docs / "page.rst"
    page.write_text(".. literalinclude:: ../../../../../source/main.py\n")
    (block,) = module.parse_page(page)
    assert block.error == ""
    assert block.text.strip() == "print('hi')"


def test_markdown_fences(module, tmp_path):
    page = tmp_path / "README.md"
    page.write_text("# T\n\n```bash\n./run.sh --flag\n```\n\n  ~~~python\n  print(1)\n  ~~~\n")
    blocks = module.parse_page(page)
    assert [(b.language, b.text) for b in blocks] == [("bash", "./run.sh --flag"), ("python", "print(1)")]


def test_cpp_program_puts_page_blocks_in_one_scope(module, page):
    program = module.build_program(module.parse_page(page), "cpp")
    head, main = program.split("int main()")
    assert "#include <vector>" in head and "using namespace std;" in head
    assert main.count("int value") == 2
    assert "#include" not in main


def test_file_scope_blocks_stay_outside_main(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(".. code-block:: cpp\n\n   struct Point { int x; };\n\n.. code-block:: cpp\n\n   Point p{1};\n")
    program = module.build_program(module.parse_page(page), "cpp", file_scope={0})
    head, main = program.split("int main()")
    assert "struct Point" in head and "Point p{1};" in main


def test_other_languages_concatenate_with_preamble(module, page):
    program = module.build_program(module.parse_page(page), "python", preamble="import sys")
    assert program.startswith("import sys")
    assert "print(os.sep)" in program


@pytest.mark.skipif(shutil.which("g++") is None, reason="g++ not on PATH")
def test_whole_page_program_exposes_cross_block_redeclaration(module, page, tmp_path):
    blocks = module.parse_page(page)
    alone = tmp_path / "alone.cpp"
    alone.write_text(module.build_program(blocks[1:2], "cpp"))
    whole = tmp_path / "whole.cpp"
    whole.write_text(module.build_program(blocks, "cpp"))
    compile_alone = subprocess.run(["g++", "-fsyntax-only", str(alone)], capture_output=True, text=True, timeout=60)
    compile_whole = subprocess.run(["g++", "-fsyntax-only", str(whole)], capture_output=True, text=True, timeout=60)
    assert compile_alone.returncode == 0, compile_alone.stderr
    assert compile_whole.returncode != 0
    assert "redeclaration" in compile_whole.stderr or "redefinition" in compile_whole.stderr


def test_cli_inventory_blocks_and_error_exit(page, tmp_path):
    def run(*args):
        return subprocess.run([sys.executable, SCRIPT, *args], capture_output=True, text=True, timeout=30)

    inventory = run("inventory", str(page))
    assert inventory.returncode == 0, inventory.stderr
    rows = inventory.stdout.splitlines()
    assert rows[0].split("\t") == ["page", "line", "kind", "language", "first_line", "error"]
    assert len(rows) == 5

    out = tmp_path / "blocks"
    split = run("blocks", str(page), "--language", "cpp", "--output-dir", str(out))
    assert split.returncode == 0, split.stderr
    assert len(list(out.glob("block_*.cpp"))) == 2

    page.write_text(PAGE.replace("# [end-demo]", "# [end-missing]"))
    failed = run("program", str(page), "--language", "python")
    assert failed.returncode == 1
    assert "end-before" in failed.stderr


def _run(*args):
    return subprocess.run([sys.executable, SCRIPT, *args], capture_output=True, text=True, timeout=30)


def test_literalinclude_start_at_end_at_and_dedent_follow_sphinx(module, tmp_path):
    (tmp_path / "demo.py").write_text("x = 0\ndef f():\n    a = 1\n    return a\ny = 2\n")
    page = tmp_path / "page.rst"
    page.write_text(
        ".. literalinclude:: demo.py\n   :start-at: a = 1\n   :end-at: return a\n   :dedent: 4\n\n"
        ".. literalinclude:: demo.py\n   :start-at: def f\n   :end-at: return a\n"
    )
    first, second = module.parse_page(page)
    assert first.text == "a = 1\nreturn a"
    assert second.text == "def f():\n    a = 1\n    return a"


@pytest.mark.parametrize(
    "options, reason",
    [
        ("   :lines: 1-2\n", "lines"),
        ("   :dedent:\n", "dedent without a value"),
        ("   :start-after: x\n   :start-at: x\n", "start-after with start-at"),
        ("   :tab-width: 4\n", "tab-width"),
        ("   :encoding: latin-1\n", "encoding"),
    ],
)
def test_unsupported_literalinclude_options_are_reported(module, tmp_path, options, reason):
    (tmp_path / "demo.py").write_text("x = 0\n")
    page = tmp_path / "page.rst"
    page.write_text(".. literalinclude:: demo.py\n" + options)
    (block,) = module.parse_page(page)
    assert reason in block.error and block.text == ""


def test_markdown_keeps_nested_indentation(module, tmp_path):
    page = tmp_path / "README.md"
    page.write_text(
        "```python\nfor i in range(2):\n    print(i)\n```\n\n"
        "1. Step\n\n   ```bash\n   cat <<EOF\n     indented\n   EOF\n   ```\n"
    )
    first, second = module.parse_page(page)
    assert first.text == "for i in range(2):\n    print(i)"
    assert second.text == "cat <<EOF\n  indented\nEOF"


GENERATED_TABS = """\
## Run the example

``````{tab-set}
:sync-group: example-workflow

`````{tab-item} Isaac Sim CLI
:sync: cli

~~~text
isaacsim-cli run hello_world.cpp
~~~

`````

`````{tab-item} Source checkout
:sync: source

````{tab-set}
:sync-group: example-platform

```{tab-item} Linux
:sync: linux

~~~bash
./isaacsim-cli.sh build hello_world.cpp
./isaacsim-cli.sh run hello_world.cpp
~~~

```

```{tab-item} Windows
:sync: windows

~~~powershell
.\\isaacsim-cli.bat run hello_world.cpp
~~~

```

````

`````

``````

```{code-block} python
print("after the tabs")
```
"""


def test_myst_containers_expose_the_fences_inside(module, tmp_path):
    page = tmp_path / "hello_world.cpp.md"
    page.write_text(GENERATED_TABS)
    blocks = module.parse_page(page)
    assert [(b.language, b.text.splitlines()[0]) for b in blocks] == [
        ("text", "isaacsim-cli run hello_world.cpp"),
        ("bash", "./isaacsim-cli.sh build hello_world.cpp"),
        ("powershell", ".\\isaacsim-cli.bat run hello_world.cpp"),
        ("python", 'print("after the tabs")'),
    ]
    assert blocks[1].text.count("\n") == 1


def test_myst_literalinclude_is_rejected(module, tmp_path):
    page = tmp_path / "page.md"
    page.write_text("```{literalinclude} demo.py\n```\n")
    (block,) = module.parse_page(page)
    assert "literalinclude" in block.error


def test_tutorial_complete_program_is_not_wrapped(module):
    page = REPOSITORY_ROOT / "docs" / "isaacsim_libraries" / "tutorials" / "use-libraries.rst"
    program = module.build_program(module.parse_page(page), "cpp")
    assert len(re.findall(r"\bmain\s*\(", program)) == 1
    assert "return 0;\n}\n" not in program.split("main", 1)[0]


def test_complete_program_among_fragments_is_rejected(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(".. code-block:: cpp\n\n   int main() { return 0; }\n\n.. code-block:: cpp\n\n   int x = 1;\n")
    with pytest.raises(ValueError, match="define main"):
        module.build_program(module.parse_page(page), "cpp")


@pytest.mark.parametrize("line", ["#ifdef _WIN32", "#  endif", "#define TWICE(x) \\\\"])
def test_preprocessor_groups_are_rejected(module, tmp_path, line):
    page = tmp_path / "page.rst"
    page.write_text(f".. code-block:: cpp\n\n   {line}\n   int x = 1;\n")
    with pytest.raises(ValueError, match="preprocessor"):
        module.build_program(module.parse_page(page), "cpp")


def test_file_scope_blocks_keep_preprocessor_groups_and_raw_strings(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(
        ".. code-block:: cpp\n\n   #ifdef _WIN32\n   int f() { return 1; }\n   #endif\n\n"
        '.. code-block:: cpp\n\n   const char* text = R"(\n   #include <shown.hpp>\n   )";\n'
    )
    program = module.build_program(module.parse_page(page), "cpp", file_scope={0, 1})
    assert "#ifdef _WIN32\nint f() { return 1; }\n#endif" in program
    assert 'R"(\n#include <shown.hpp>\n)";' in program


def test_raw_strings_outside_file_scope_are_rejected(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text('.. code-block:: cpp\n\n   auto text = R"cpp(\n   #include <shown.hpp>\n   )cpp";\n')
    with pytest.raises(ValueError, match="raw string"):
        module.build_program(module.parse_page(page), "cpp")
    page.write_text('.. code-block:: cpp\n\n   auto text = R"json({"a": 1})json";\n')
    assert 'R"json({"a": 1})json";' in module.build_program(module.parse_page(page), "cpp")


def test_markers_only_where_comment_syntax_is_known(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text('.. code-block:: json\n\n   {"a": 1}\n\n.. code-block:: javascript\n\n   let a = 1;\n')
    blocks = module.parse_page(page)
    assert module.build_program(blocks, "json") == '{"a": 1}\n'
    assert module.build_program(blocks, "javascript").startswith("// ---- page.rst:")


def test_cli_empty_selection_and_reused_output_dir_fail(page, tmp_path):
    empty = _run("program", str(page), "--language", "rust")
    assert empty.returncode == 3 and "no rust blocks" in empty.stderr
    out = tmp_path / "blocks"
    out.mkdir()
    (out / "stale.cpp").write_text("int stale;\n")
    reused = _run("blocks", str(page), "--language", "cpp", "--output-dir", str(out))
    assert reused.returncode == 2 and "not empty" in reused.stderr


def test_cli_blocks_use_preamble_and_file_scope(tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(
        ".. code-block:: cpp\n\n   int twice(int x) { return 2 * x; }\n\n.. code-block:: cpp\n\n   int y = 1;\n"
    )
    preamble = tmp_path / "preamble.hpp"
    preamble.write_text("#include <cstdio>")
    out = tmp_path / "blocks"
    result = _run(
        "blocks",
        str(page),
        "--language",
        "cpp",
        "--output-dir",
        str(out),
        "--preamble",
        str(preamble),
        "--file-scope",
        "0",
    )
    assert result.returncode == 0, result.stderr
    first, second = sorted(out.glob("block_*.cpp"))
    assert first.read_text().startswith("#include <cstdio>") and "int main()" not in first.read_text()
    assert second.read_text().startswith("#include <cstdio>") and "int main()" in second.read_text()


def test_end_before_ignores_a_match_on_the_first_line_like_sphinx(module, tmp_path):
    (tmp_path / "demo.py").write_text("# ---\na = 1\n# ---\nb = 2\n")
    page = tmp_path / "page.rst"
    page.write_text(".. literalinclude:: demo.py\n   :start-at: # ---\n   :end-before: # ---\n")
    (block,) = module.parse_page(page)
    assert block.error == "" and block.text == "# ---\na = 1"


def test_myst_include_lists_the_included_blocks(module, tmp_path):
    (tmp_path / "README.md").write_text("# About\n\n```python\nprint(1)\n```\n")
    page = tmp_path / "page.md"
    page.write_text("```{include} README.md\n:parser: myst_parser.sphinx_\n:heading-offset: 1\n```\n")
    (block,) = module.parse_page(page)
    assert (block.page.name, block.line, block.language, block.text) == ("README.md", 3, "python", "print(1)")


BOUNDED_README = (
    "```cpp\nint before = 0;\n```\n# About\n\n```cpp\nint shown = 1;\n```\n## End\n```cpp\nint after = 2;\n```\n"
)


@pytest.mark.parametrize(
    ("page_name", "text"),
    [
        (
            "page.md",
            '```{include} README.md\n:parser: myst_parser.sphinx_\n:start-after: "# About"\n'
            ':end-before: "## End"\n:heading-offset: 1\n```\n',
        ),
        (
            "page.rst",
            ".. include:: README.md\n   :parser: myst_parser.sphinx_\n   :start-after: # About\n"
            "   :end-before: ## End\n",
        ),
    ],
)
def test_include_bounds_select_the_region_with_its_file_lines(module, tmp_path, page_name, text):
    (tmp_path / "README.md").write_text(BOUNDED_README)
    page = tmp_path / page_name
    page.write_text(text)
    (block,) = module.parse_page(page)
    assert (block.page.name, block.line, block.text_line, block.text) == ("README.md", 6, 7, "int shown = 1;")
    assert block.error == ""


REPEATED_MARKERS = (
    "END before the start\n```cpp\nint early = 0;\n```\nSTART\n```cpp\nint first = 1;\n```\n"
    "START again\n```cpp\nint second = 2;\n```\nEND\n```cpp\nint late = 3;\n```\nEND again\n"
)


@pytest.mark.parametrize(
    ("page_name", "text"),
    [
        ("page.md", "```{include} README.md\n:start-after: START\n:end-before: END\n```\n"),
        (
            "page.rst",
            ".. include:: README.md\n   :parser: myst_parser.sphinx_\n   :start-after: START\n" "   :end-before: END\n",
        ),
    ],
)
def test_include_bounds_use_the_first_markers_in_order(module, tmp_path, page_name, text):
    """start-after is the first START; end-before is the first END after it, not one before it or the last."""
    (tmp_path / "README.md").write_text(REPEATED_MARKERS)
    page = tmp_path / page_name
    page.write_text(text)
    blocks = module.parse_page(page)
    assert [(block.line, block.text_line, block.text) for block in blocks] == [
        (6, 7, "int first = 1;"),
        (10, 11, "int second = 2;"),
    ]


def test_include_bounds_cut_the_text_like_docutils(module, tmp_path):
    """Docutils cuts at the marker itself, so the rest of the marker's line starts the region."""
    (tmp_path / "frag.txt").write_text("intro .. code-block:: cpp\n\n   int cut = 1;\n\nEND\n")
    page = tmp_path / "page.rst"
    page.write_text(".. include:: frag.txt\n   :start-after: intro\n   :end-before: END\n")
    (block,) = module.parse_page(page)
    assert (block.line, block.text_line, block.text) == (1, 3, "int cut = 1;")


def test_include_bounds_count_lines_as_the_parser_splits_them(module, tmp_path):
    """A form feed splits a line for the parser, so it moves the region's lines as it moves the whole file's."""
    (tmp_path / "README.md").write_text("x\x0cy\nSTART\n```cpp\nint z = 1;\n```\n")
    whole, bounded = tmp_path / "whole.md", tmp_path / "bounded.md"
    whole.write_text("```{include} README.md\n```\n")
    bounded.write_text("```{include} README.md\n:start-after: START\n```\n")
    (expected,) = module.parse_page(whole)
    (block,) = module.parse_page(bounded)
    assert (block.line, block.text_line) == (expected.line, expected.text_line) == (4, 5)


def test_blocks_a_bounded_region_includes_from_another_file_keep_their_lines(module, tmp_path):
    (tmp_path / "inner.md").write_text("```cpp\nint inner = 1;\n```\n")
    (tmp_path / "outer.md").write_text("one\ntwo\nSTART\n```{include} inner.md\n```\n")
    page = tmp_path / "page.md"
    page.write_text("```{include} outer.md\n:start-after: START\n```\n")
    (block,) = module.parse_page(page)
    assert (block.page.name, block.line, block.text_line) == ("inner.md", 1, 2)


def test_generated_example_page_includes_its_readme_below_any_title(module, tmp_path):
    """The docs build writes the title with json.dumps, which escapes non-ASCII text, quotes and backslashes."""
    from tools.isaacsim_libraries.docs import isaacsim_libraries

    readme = tmp_path / "README.md"
    readme.write_text('```cpp\nint above = 0;\n```\n# Café "quoted" \\ path\n\n```cpp\nint body = 1;\n```\n')
    page = tmp_path / "page.md"
    page.write_text(isaacsim_libraries._markdown_body_include(readme, page) + "\n")
    assert "\\u00e9" in page.read_text()
    (block,) = module.parse_page(page)
    assert (block.line, block.text, block.error) == (6, "int body = 1;", "")


def test_myst_single_quoted_marker_turns_doubled_quotes_into_one(module, tmp_path):
    (tmp_path / "README.md").write_text("```cpp\nint above = 0;\n```\n# It's here\n```cpp\nint body = 1;\n```\n")
    page = tmp_path / "page.md"
    page.write_text("```{include} README.md\n:start-after: '# It''s here'\n```\n")
    (block,) = module.parse_page(page)
    assert (block.line, block.text, block.error) == (5, "int body = 1;", "")


@pytest.mark.parametrize(
    ("page_name", "text", "reason"),
    [
        ("page.md", "```{include} README.md\n:start-after: Missing\n```\n", "start-after text not found: 'Missing'"),
        ("page.md", "```{include} README.md\n---\nend-before: End\n---\n```\n", "YAML form"),
        # RST takes the value as written, quotes included.
        ("page.rst", '.. include:: README.md\n   :end-before: "## End"\n', "end-before text not found"),
        # MyST values that YAML would read differently from the text: a comment, nothing, or a bad escape.
        ("page.md", "```{include} README.md\n:start-after: # About\n```\n", "YAML comment"),
        ("page.md", "```{include} README.md\n:start-after: About # x\n```\n", "YAML comment"),
        ("page.md", "```{include} README.md\n:start-after:\n```\n", "empty"),
        ("page.md", '```{include} README.md\n:start-after: "\\x41"\n```\n', "cannot decode the double-quoted"),
        ("page.md", "```{include} README.md\n:start-after: 'it's'\n```\n", "cannot decode the single-quoted"),
    ],
)
def test_include_bound_problems_are_reported(module, tmp_path, page_name, text, reason):
    (tmp_path / "README.md").write_text(BOUNDED_README)
    page = tmp_path / page_name
    page.write_text(text)
    (block,) = module.parse_page(page)
    assert (block.page, block.line, block.kind, block.text) == (page, 1, "include", "")
    assert reason in block.error


def test_rst_include_resolves_from_the_source_root(module, tmp_path):
    (tmp_path / "shared").mkdir()
    (tmp_path / "shared" / "frag.txt").write_text(".. code-block:: bash\n\n   echo shared\n")
    (tmp_path / "pages").mkdir()
    page = tmp_path / "pages" / "page.rst"
    page.write_text(".. include:: /shared/frag.txt\n")
    (block,) = module.parse_page(page)
    assert (block.language, block.text, block.error) == ("bash", "echo shared", "")


@pytest.mark.parametrize(
    "directive, reason",
    [(".. include:: missing.txt\n", "include not found"), (".. include:: frag.txt\n   :literal:\n", "literal")],
)
def test_include_problems_are_reported(module, tmp_path, directive, reason):
    (tmp_path / "frag.txt").write_text("text\n")
    page = tmp_path / "page.rst"
    page.write_text(directive)
    (block,) = module.parse_page(page)
    assert reason in block.error


@pytest.mark.parametrize(
    ("options", "reason"),
    [(":caption: Demo\n:tab-width: 4\n", "unsupported MyST code-block option"), ("---\ncaption: Demo\n---\n", "YAML")],
)
def test_myst_code_block_options_are_rejected(module, tmp_path, options, reason):
    page = tmp_path / "page.md"
    page.write_text(f"```{{code-block}} cpp\n{options}int value = 1;\n```\n")
    (block,) = module.parse_page(page)
    assert reason in block.error and block.text == ""
    assert block.language == "cpp"


def test_myst_code_block_display_options_are_dropped(module, tmp_path):
    page = tmp_path / "page.md"
    page.write_text(
        "Intro\n\n```{code-block} c++\n:caption: Demo\n:linenos:\n:emphasize-lines: 1\nint value = 1;\n```\n"
    )
    (block,) = module.parse_page(page)
    assert (block.error, block.language, block.text, block.text_line) == ("", "cpp", "int value = 1;", 7)


def test_cli_inventory_fails_when_a_row_has_an_error(tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(".. code-block:: bash\n\n   echo ok\n\n.. literalinclude:: missing.py\n")
    result = _run("inventory", str(page))
    assert result.returncode == 1
    assert len(result.stdout.splitlines()) == 3


@pytest.mark.parametrize("directive", ["include", "literalinclude"])
def test_unresolvable_include_reports_directive(tmp_path: Path, directive: str) -> None:
    """Invalid paths fail on the right line, without losing later examples."""
    page = tmp_path / "page.rst"
    page.write_text(f".. {directive}:: bad\x00path\n\n.. code-block:: python\n\n   print(1)\n")
    result = _run("inventory", str(page))
    assert result.returncode == 1 and "Traceback" not in result.stderr
    _, failure, valid = result.stdout.splitlines()
    assert failure.startswith(f"{page}\t1\t{directive}\t") and failure.split("\t")[-1]
    assert "print(1)" in valid


@pytest.mark.parametrize(
    ("entry", "damage"),
    [
        (entry, damage)
        for entry in ("page", "include", "literalinclude", "preamble", "registry", "config", "module", "targets")
        for damage in (("pipe", "encoding", "toml") if entry in ("registry", "config") else ("pipe", "encoding"))
    ],
)
def test_document_input_failures(tmp_path: Path, entry: str, damage: str) -> None:
    """Check the tools' exit status and diagnostic when an input is not readable."""
    scripts = tmp_path / "tools/isaacsim_libraries/docs"
    scripts.mkdir(parents=True)
    for script in ("page_code.py", "cpp_doc_examples.py", "inline_snippets.py"):
        shutil.copyfile(Path(SCRIPT).with_name(script), scripts / script)
    page = tmp_path / "page.rst"
    target = page
    command = [str(scripts / "page_code.py"), "inventory", str(page)]
    if entry in ("include", "literalinclude"):
        target = tmp_path / "fragment.txt"
        page.write_text(f".. {entry}:: {target.name}\n")
    elif entry == "preamble":
        page.write_text(".. code-block:: cpp\n\n   int x = 1;\n")
        target = tmp_path / "preamble.hpp"
        command = [str(scripts / "page_code.py"), "program", str(page), "--language", "cpp", "--preamble", str(target)]
    elif entry == "registry":
        target = tmp_path / page_code.REGISTRY
        target.parent.mkdir(parents=True)
        command = ["-m", "tools.isaacsim_libraries.docs.inline_snippets"]
    elif entry == "config":
        target = scripts / "cpp_doc_examples.toml"
        command = [str(scripts / "cpp_doc_examples.py"), "check"]
    elif entry in ("module", "targets"):
        module = tmp_path / "source/libraries/isaacsim/demo/widget"
        (module / "docs").mkdir(parents=True)
        (module / "docs/guide.rst").write_text(".. code-block:: cpp\n\n   int x = 1;\n")
        (scripts / "cpp_doc_examples.toml").touch()
        prefix = tmp_path / "prefix"
        target = module / "CMakeLists.txt"
        if entry == "targets":
            target.write_text("isaacsim_add_module(\n    NAME isaacsim.demo.widget\n)\n")
            target = prefix / "lib/cmake/demo/demoTargets.cmake"
            target.parent.mkdir(parents=True)
        command = [
            str(scripts / "cpp_doc_examples.py"),
            "compile",
            "--developer-environment",
            str(prefix),
            "--build-root",
            str(tmp_path / "build"),
        ]
    if damage == "pipe":
        if not hasattr(os, "mkfifo"):
            pytest.skip("Needs POSIX named pipes")
        os.mkfifo(target)
    elif damage == "toml":
        target.write_text("[")
    else:
        target.write_bytes(b"\xff")
    result = subprocess.run([sys.executable, *command], cwd=tmp_path, capture_output=True, text=True, timeout=5)
    assert result.returncode == 1 and "Traceback" not in result.stderr
    assert target.name in result.stderr + result.stdout
    assert not (tmp_path / "build").exists()


ORDER_PAGE = (
    ".. code-block:: cpp\n\n   std::vector<int> values{1, 2};\n\n"
    ".. code-block:: cpp\n\n   #include <vector>\n   values.push_back(3);\n"
)


def test_late_directives_are_noted_and_through_keeps_page_order(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(ORDER_PAGE)
    blocks = module.parse_page(page)
    notes = []
    whole = module.build_program(blocks, "cpp", notes=notes)
    assert whole.index("#include <vector>") < whole.index("int main()")
    assert notes and "#include <vector>" in notes[0]
    first = module.build_program(blocks, "cpp", through=0)
    assert "#include" not in first and "values{1, 2}" in first and "push_back" not in first


@pytest.mark.skipif(shutil.which("g++") is None, reason="g++ not on PATH")
def test_through_exposes_an_include_needed_earlier(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(ORDER_PAGE)
    blocks = module.parse_page(page)
    results = []
    for through in (None, 0):
        source = tmp_path / f"page_{through}.cpp"
        source.write_text(module.build_program(blocks, "cpp", through=through))
        compiled = subprocess.run(["g++", "-fsyntax-only", str(source)], capture_output=True, text=True, timeout=60)
        results.append(compiled.returncode)
    assert results[0] == 0 and results[1] != 0


def test_exclude_leaves_out_alternatives(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(".. code-block:: cpp\n\n   int correct = 1;\n\n.. code-block:: cpp\n\n   int correct = 2;\n")
    program = module.build_program(module.parse_page(page), "cpp", exclude={1})
    assert "correct = 1" in program and "correct = 2" not in program


def test_text_line_names_the_first_code_line_of_inline_blocks(module, page):
    blocks = module.parse_page(page)
    assert [block.text_line for block in blocks] == [7, 15, 0, 25]
    lines = page.read_text().splitlines()
    assert lines[blocks[0].text_line - 1].strip() == "#include <vector>"
    assert lines[blocks[1].text_line - 1].strip() == "int value = 2;"


def test_line_directives_follow_page_lines_through_hoisting(module, page):
    program = module.build_program(
        module.parse_page(page), "cpp", preamble="int extra;", line_directives=True, root=page.parent
    )
    assert program.startswith('#line 1 "preamble"\nint extra;\n')
    head, main = program.split("int main()")
    assert '#line 7 "page.rst"\n#include <vector>\nusing namespace std;\n' in head
    assert '#line 9 "page.rst"\n    int value = 1;' in main
    assert '#line 15 "page.rst"\n    int value = 2;\n        // nested indent kept' in main
    assert "#line" not in module.build_program(module.parse_page(page), "cpp")
    # A directive hoisted from the middle of a block leaves a gap that the next line must name.
    page.write_text(".. code-block:: cpp\n\n   int a = 1;\n   #include <map>\n   int b = 2;\n")
    program = module.build_program(module.parse_page(page), "cpp", line_directives=True, root=page.parent)
    assert '#line 4 "page.rst"\n#include <map>' in program
    assert '#line 3 "page.rst"\n    int a = 1;\n#line 5 "page.rst"\n    int b = 2;' in program


def test_namespace_aliases_go_to_file_scope(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(
        ".. code-block:: cpp\n\n   namespace fs = std::filesystem;\n\n"
        ".. code-block:: cpp\n\n   void f(fs::path) {}\n\n.. code-block:: cpp\n\n   f({});\n"
    )
    program = module.build_program(module.parse_page(page), "cpp", file_scope={1})
    head, main = program.split("int main()")
    assert head.index("namespace fs = std::filesystem;") < head.index("void f(fs::path)")
    assert "namespace fs" not in main


@pytest.mark.skipif(shutil.which("g++") is None, reason="g++ not on PATH")
def test_compiler_diagnostics_name_the_page_line(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(".. code-block:: cpp\n\n   int first = 1;\n\n.. code-block:: cpp\n\n   int second = missing;\n")
    source = tmp_path / "program.cpp"
    source.write_text(module.build_program(module.parse_page(page), "cpp", line_directives=True, root=tmp_path))
    result = subprocess.run(["g++", "-fsyntax-only", str(source)], capture_output=True, text=True, timeout=60)
    assert result.returncode != 0
    assert re.search(r"^page\.rst:7:\d+: error: .missing. was not declared", result.stderr, re.MULTILINE), result.stderr


def test_myst_bounded_include_parses_text_fragment_as_markdown(module, tmp_path):
    page = tmp_path / "page.md"
    page.write_text("```{include} frag.txt\n:start-after: START\n```\n")
    (tmp_path / "frag.txt").write_text("START\n```cpp\nint value;\n```\n")
    (block,) = module.parse_page(page)
    assert (block.text, block.line, block.text_line) == ("int value;", 2, 3)


def test_nested_regions_of_one_file_keep_original_lines(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(".. include:: frag.txt\n   :start-after: OUTER\n")
    (tmp_path / "frag.txt").write_text(
        "INNER\n.. code-block:: cpp\n\n   int value;\n\nEND\nOUTER\n"
        ".. include:: frag.txt\n   :start-after: INNER\n   :end-before: END\n"
    )
    (block,) = module.parse_page(page)
    assert (block.line, block.text_line) == (2, 4)


def test_include_rejects_truncated_marker_and_bad_encoding(module, tmp_path):
    page = tmp_path / "page.rst"
    fragment = tmp_path / "frag.txt"
    fragment.write_text("END\n.. code-block:: cpp\n\n   int value;\nEND\nTITLE\n")
    page.write_text(".. include:: frag.txt\n   :end-before: END\n                TITLE\n")
    (block,) = module.parse_page(page)
    assert "multiline" in block.error
    page.write_text(".. include:: frag.txt\n   :end-before: END\n")
    fragment.write_bytes(b"\xff")
    (block,) = module.parse_page(page)
    assert "UTF-8" in block.error and "frag.txt" in block.error


def test_rst_bounded_fragment_uses_document_parser_and_directory(module, tmp_path):
    page = tmp_path / "page.rst"
    page.write_text(".. include:: sub/outer.md\n   :start-after: BEGIN\n")
    sub = tmp_path / "sub"
    sub.mkdir()
    (sub / "outer.md").write_text("BEGIN\n.. include:: inner.txt\n")
    (sub / "inner.txt").write_text("Unrelated prose.\n")
    inner = tmp_path / "inner.txt"
    inner.write_text(".. code:: cpp\n\n   int value;\n")
    (block,) = module.parse_page(page)
    assert (block.page, block.text, block.text_line) == (inner, "int value;", 3)


def test_whole_file_include_keeps_suffix_selection(module, tmp_path):
    page = tmp_path / "page.md"
    page.write_text("```{include} fragment.txt\n```\n")
    (tmp_path / "fragment.txt").write_text(".. code:: cpp\n\n   int value;\n")
    (block,) = module.parse_page(page)
    assert block.text == "int value;"


def test_confined_include_error_names_the_input_in_a_worktree(module, tmp_path):
    root = tmp_path / "checkout"
    root.mkdir()
    (root / ".git").write_text("gitdir: ../git")
    page = root / "page.rst"
    page.write_text(".. include:: ../outside.txt\n")
    with module.confined_includes(root):
        (block,) = module.parse_page(page)
    assert "../outside.txt" in block.error
    assert "include-outside-the-repository" not in block.error
