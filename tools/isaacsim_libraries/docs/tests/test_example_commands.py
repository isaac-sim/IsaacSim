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

"""Render the real example catalog without building native libraries."""

from __future__ import annotations

import json
import re
import shlex
import shutil
import tomllib
from pathlib import Path, PurePosixPath

from docutils import nodes
from markdown_it import MarkdownIt
from sphinx.testing.util import SphinxTestApp, _clean_up_global_state

from source.cli.core.catalog import _build_catalog, _load_tools
from source.libraries.testing.examples.run_examples_test import (
    _copy_target_dependencies,
    _validate_materialized_roots,
)
from tools.isaacsim_libraries.docs import page_code
from tools.isaacsim_libraries.docs.isaacsim_libraries import (
    _example_command_tabs,
    _generate_examples,
    _generate_tools,
    _powershell_join,
)

REPOSITORY = Path(__file__).resolve().parents[4]
EXAMPLES = REPOSITORY / "source/examples"
BENCHMARKS = REPOSITORY / "source/benchmarks"
APPLICATIONS = REPOSITORY / "source/applications/apps"
SYSTEM_REQUIREMENTS = tomllib.loads((REPOSITORY / "source/libraries/system_requirements.toml").read_text())


def test_python_quickstart(tmp_path: Path) -> None:
    """Check that the installation guide includes the complete Hello World program.

    Args:
        tmp_path: Temporary test directory.
    """
    # Match the generated page layout so relative includes resolve inside this checkout's copy.
    page = tmp_path / "_build/docs/source/isaacsim_libraries/installation/libraries.rst"
    script = tmp_path / "source/examples/libraries/isaacsim_common/logging/hello_world/python/main.py"
    page.parent.mkdir(parents=True)
    script.parent.mkdir(parents=True)
    shutil.copy2(REPOSITORY / "docs/isaacsim_libraries/installation/libraries.rst", page)
    shutil.copy2(REPOSITORY / script.relative_to(tmp_path), script)
    (program,) = (block for block in page_code.parse_page(page) if block.language == "python")
    assert not program.error
    source = script.read_text(encoding="utf-8").partition("SPDX-License-Identifier: Apache-2.0")[2]
    assert program.text.strip() == source.strip()


def test_catalog_readmes_and_commands(tmp_path: Path) -> None:
    """Check catalog readmes and commands.

    Args:
        tmp_path: Temporary test directory.
    """
    parser = MarkdownIt()
    for path in (*EXAMPLES.rglob("README.md"), *BENCHMARKS.rglob("README.md")):
        text = path.read_text(encoding="utf-8")
        tokens = parser.parse(text)
        assert sum(token.type == "heading_open" and token.tag == "h1" for token in tokens) == 1, path
        assert "{example-command}" not in text, path
        for token in tokens:
            if token.type == "fence":
                if path.parent not in (EXAMPLES, BENCHMARKS):
                    assert token.info not in ("bash", "sh", "powershell"), path
                assert re.fullmatch(
                    rf"{re.escape(token.markup[0])}{{{len(token.markup)},}}",
                    text.splitlines()[token.map[1] - 1].strip(),
                ), path
    _validate_materialized_roots(EXAMPLES)

    # Only library identities are needed to validate the real example manifests.
    manifests = [
        tomllib.loads(path.read_text(encoding="utf-8"))
        for path in (
            *EXAMPLES.rglob("isaacsim.toml"),
            *BENCHMARKS.rglob("isaacsim.toml"),
            *APPLICATIONS.glob("*/isaacsim.toml"),
        )
    ]
    owners = sorted({owner for manifest in manifests for owner in manifest["owners"]})
    distributions = sorted({entry["name"] for manifest in manifests for entry in manifest["requirements"]["modules"]})
    identities = tmp_path / "libraries.json"
    identities.write_text(
        json.dumps(
            {
                "schema_version": 1,
                "release_version": "7.0.0",
                "distributions": [
                    {
                        "name": name,
                        "complete": True,
                        "modules": [{"name": owner} for owner in owners],
                    }
                    for name in distributions
                ],
            }
        ),
        encoding="utf-8",
    )
    workspace = tmp_path / "workspace/examples"
    shutil.copytree(EXAMPLES, workspace, ignore=shutil.ignore_patterns("__pycache__"))
    shutil.copytree(BENCHMARKS, workspace.parent / "benchmarks", ignore=shutil.ignore_patterns("__pycache__"))
    shutil.copytree(APPLICATIONS, workspace.parent / "applications/apps", ignore=shutil.ignore_patterns("__pycache__"))
    _copy_target_dependencies(EXAMPLES, workspace)
    catalog = _build_catalog(workspace, identities)
    related = catalog["examples"][-1]
    catalog["examples"][0]["references"] = [
        {"id": related["id"], "title": related["title"]},
        {"id": "tools.migration.audit_7_0", "title": "Isaac Sim 7.0 migration audit"},
    ]
    tools = _load_tools(REPOSITORY / "source/tools", {item["id"]: item["title"] for item in catalog["examples"]})
    tools["tools.migration.audit_6_0"]["references"] = [related["id"]]
    source = tmp_path / "source"
    for entry in catalog["examples"]:
        if entry["group"] == "application":
            guide = source / "applications" / Path(entry["source_path"]).name / "docs/index.rst"
            guide.parent.mkdir(parents=True)
            guide.write_text("Application guide\n=================\n\nCanonical instructions.\n", encoding="utf-8")
    targets = {item["id"]: (item["title"], f"/examples/items/{item['id']}") for item in catalog["examples"]}
    targets.update({item_id: (item["title"], f"/tools/{item_id}") for item_id, item in tools.items()})
    _generate_examples(REPOSITORY, source, catalog, {}, SYSTEM_REQUIREMENTS, targets)
    _generate_tools(source, tools, targets)
    (source / "conf.py").write_text(
        "extensions = ['myst_parser', 'sphinx_design']\nnitpicky = True\nhtml_theme = 'basic'\n",
        encoding="utf-8",
    )
    (source / "index.rst").write_text(
        "Catalog site\n============\n\n.. toctree::\n\n   setup\n   catalog/index\n",
        encoding="utf-8",
    )
    (source / "setup.rst").write_text(
        ".. _isaacsim-libraries-build-libraries:\n\n.. _isaacsim-libraries-run-examples:\n\n.. _isaacsim-libraries-install-python:\n\n"
        ".. _isaacsim-libraries-cli-benchmarks:\n\n"
        ".. _isaacsim-libraries-install-native:\n\n.. _isaacsim-libraries-tutorials:\n\n"
        ".. _isaacsim-libraries-cli:\n\n.. _isaacsim-libraries-cli-install:\n\n"
        ".. _isaacsim-libraries-manual-python:\n\n.. _isaacsim-libraries-install-cmake:\n\n"
        ".. _isaacsim-libraries-source-guide:\n\n.. _isaacsim-libraries-application-guide:\n\n"
        ".. _isaacsim-libraries-cli-dependency-overrides:\n\n"
        ".. _isaacsim-performance-resource-collection:\n\n.. _isaacsim-performance-collector-output:\n\n"
        ".. _isaacsim-performance-collector-tracing:\n\n.. _isaacsim-performance-library:\n\n"
        "Library setup\n=============\n",
        encoding="utf-8",
    )
    shutil.copy2(REPOSITORY / "docs/isaacsim_libraries/benchmarks.rst", source / "benchmarks.rst")
    shutil.copy2(REPOSITORY / "docs/isaacsim_libraries/benchmarks/catalog.rst", source / "benchmarks/catalog.rst")
    # Other suites construct Sphinx directly, leaving global node/role registrations.
    _clean_up_global_state()
    app = SphinxTestApp(srcdir=source)
    try:
        app.build()
        assert not app.warning.getvalue()
        assert app.env.toctree_includes["catalog/index"][:4] == [
            "examples/index",
            "benchmarks",
            "applications/index",
            "tools/index",
        ]
        for tool_id, tool in tools.items():
            assert f"tools/{tool_id}" in app.env.toctree_includes["tools/index"]
            html = (app.outdir / f"tools/{tool_id}.html").read_text(encoding="utf-8")
            assert tool["summary"] in html
            assert tool["path"] in html
        assert 'href="tools.migration.audit_6_0.html"' in (
            app.outdir / "tools/tools.migration.audit_7_0.html"
        ).read_text(encoding="utf-8")
        assert f'href="../examples/items/{related["id"]}.html"' in (
            app.outdir / "tools/tools.migration.audit_6_0.html"
        ).read_text(encoding="utf-8")
        assert 'id="example-catalog"' in (app.outdir / "examples/index.html").read_text(encoding="utf-8")
        assert "benchmarks/catalog" not in app.env.toctree_includes["benchmarks"]
        assert "benchmarks/catalog" not in app.env.toctree_includes["examples/index"]
        benchmark_pages = {
            f"examples/items/{example['id']}" for example in catalog["examples"] if example["group"] == "benchmark"
        }
        assert benchmark_pages
        assert set(app.env.toctree_includes["benchmarks"]) == benchmark_pages
        assert not app.env.toctree_includes.get("benchmarks/catalog")
        benchmark_tree = app.env.get_doctree("benchmarks")
        listings = [
            section for section in benchmark_tree.findall(nodes.section) if "runnable-benchmarks" in section["ids"]
        ]
        assert len(listings) == 1 and len(list(listings[0].findall(nodes.table))) == 1
        benchmark_html = (app.outdir / "benchmarks.html").read_text(encoding="utf-8")
        for suffix in ("", "-kpis", "-run", "-viewer", "-sensor-preparation", "-results", "-nsight", "-authoring"):
            assert f'id="isaacsim-libraries-benchmarking{suffix}"' in benchmark_html
        compatibility_html = (app.outdir / "benchmarks/catalog.html").read_text(encoding="utf-8")
        assert 'id="performance-benchmarks"' in compatibility_html
        assert 'id="isaacsim-libraries-examples-benchmarks"' in compatibility_html
        assert 'href="../benchmarks.html#isaacsim-libraries-benchmarking-entries"' in compatibility_html
        assert not list(app.env.get_doctree("benchmarks/catalog").findall(nodes.table))
        for page in benchmark_pages:
            parents = app.builder.get_doc_context(page, "", "")["parents"]
            assert parents[-1]["title"] == "Benchmarks"
        for index_name in ("language", "api", "topic"):
            assert f'id="examples-by-{index_name}"' in (app.outdir / f"examples/indexes/{index_name}.html").read_text(
                encoding="utf-8"
            )
            tree = app.env.get_and_resolve_doctree(f"examples/indexes/{index_name}", app.builder)
            links = {node.get("refuri", "").split("#")[0] for node in tree.findall(nodes.reference)}
            assert links.intersection(f"../items/{page.rsplit('/', 1)[1]}.html" for page in benchmark_pages)
            assert any("applications.sim_viewer.html" in link for link in links)
            if index_name == "language":
                assert {f"../../tools/{tool_id}.html" for tool_id in tools} <= links
        for example in catalog["examples"]:
            page = f"examples/items/{example['id']}"
            tree = app.env.get_doctree(page)
            text = tree.astext()
            if example["requirements"].get("depends"):
                assert "Target dependencies:" in text
                if example["group"] != "application":
                    assert "Before these commands, follow the dependency setup" in text
                assert all(target in text for target in example["requirements"]["depends"])
            assert text.index("Isaac Sim CLI") < text.index("Source checkout") < text.index("Metadata")
            application = example["group"] == "application"
            native = example["build_adapter"] == "cmake"
            if not application:
                assert ("Direct CMake" if native else "Your Python environment") in text
            else:
                assert "Application guide" in text
                assert "Canonical instructions." not in text
            blocks = [node.astext().strip() for node in tree.findall(nodes.literal_block)]
            assert set(example["runs"]) == {""}
            example_id = example["id"]
            platforms = example["requirements"]["platforms"]
            linux = not platforms or any(p.startswith("linux-") for p in platforms)
            windows = not platforms or "win-64" in platforms
            episode_arguments = {
                "sdg.episode_writer": ["--output", "RECORDING_DIR"],
                "sdg.episode_replay": ["--recording", "RECORDING_DIR"],
            }.get(example_id)
            run = example["runs"][""]
            if episode_arguments is not None:
                assert run["documentation_arguments"] == episode_arguments
                assert not run["arguments"]
                flags = " ".join(episode_arguments)
                assert f"isaacsim-cli run {example_id} -- {flags}" in blocks
                assert any(block.endswith(f"python main.py {flags}") for block in blocks)
                assert "Output directory:" in text
            elif example_id == "benchmarks.cli":
                benchmark_args = run["documentation_arguments"]
                assert benchmark_args[::2] == ["--cli", "--python", "--packaging-wheel", "--output"]
                assert len(benchmark_args) == 8 and all(
                    PurePosixPath(value).is_absolute() for value in benchmark_args[1::2]
                )
                assert f"isaacsim-cli run {example_id} -- {shlex.join(benchmark_args)}" in blocks
                assert any(block.endswith(f"python main.py {shlex.join(benchmark_args)}") for block in blocks)
            elif not run.get("documentation_arguments"):
                assert f"isaacsim-cli run {example_id}" in blocks
            arguments = run.get("documentation_arguments", [])
            for launcher, supported, quote in (
                ("./isaacsim-cli.sh", linux, shlex.join),
                (r".\isaacsim-cli.bat", windows, _powershell_join),
            ):
                suffix = " -- " + quote(arguments) if arguments else ""
                command = f"{launcher} build {example_id}\n{launcher} run {example_id}{suffix}"
                assert (command in blocks) == supported, example_id
                if not supported:
                    assert launcher not in text
            if (
                not application
                and not native
                and run["adapter"] == "python"
                and not example["requirements"]["cpp_packages"]
            ):
                direct = next(block for block in blocks if block.startswith("cd ") and "\npython " in block)
                change_directory, launch = direct.splitlines()
                directory = REPOSITORY / shlex.split(change_directory)[1]
                assert directory == (EXAMPLES / example["source_path"]).resolve()
                assert (directory / shlex.split(launch)[1]).is_file()
                assert "root of a complete Isaac Sim source checkout" in text
            html = (app.outdir / f"{page}.html").read_text(encoding="utf-8")
            assert 'class="sd-tab-set docutils"' in html and 'class="sd-tab-content docutils"' in html
            assert 'data-sync-group="example-workflow"' in html
            assert ('data-sync-group="example-platform"' in html) == (linux and windows)
            if linux and windows:
                assert 'data-sync-id="linux"' in html and 'data-sync-id="windows"' in html
            if example_id == "motion_generation.pink_follow_target":
                assert "Supported platforms: Linux x86-64" in text
                assert 'data-sync-id="windows"' not in html
            assert 'data-sync-id="cli"' in html and 'data-sync-id="source"' in html
            if application:
                guide_name = Path(example["source_path"]).name
                assert f'href="../../applications/{guide_name}/docs/index.html"' in html
            else:
                assert 'data-sync-id="installed"' in html
            if native:
                direct = text.split("Direct CMake", 1)[1].split("Metadata", 1)[0]
                assert "examples.py" not in direct
                assert f"-DISAACSIM_CMAKE_MINIMUM_VERSION={SYSTEM_REQUIREMENTS['cmake_minimum_version']}" in direct
                assert (
                    f"-DISAACSIM_CMAKE_POLICY_MAXIMUM_VERSION={SYSTEM_REQUIREMENTS['cmake_policy_maximum_version']}"
                    in direct
                )
                assert 'cmake --build "$example_build" --config Release' in direct
                run = example["runs"][""]
                if run["adapter"] == "python":
                    assert "$example_build/python" in direct
                    assert "-DPython_EXECUTABLE=" in direct
                else:
                    assert f"$example_build/bin/{run['target']}" in direct
                    assert f"$example_build/bin/{run['target']}.exe" in direct
            for reference in example["references"]:
                target = (
                    f'../../tools/{reference["id"]}.html' if reference["id"] in tools else f'{reference["id"]}.html'
                )
                assert f'href="{target}"' in html
            assert "{example-command}" not in html
        hello = app.env.get_doctree("examples/items/hello_world.python").astext()
        assert "python main.py" in hello.split("Run greet")[0]

    finally:
        app.cleanup()


def test_direct_arguments_and_native_cmake() -> None:
    """Check direct arguments, installed-runner fallback, and native cmake for default runs."""
    example = {
        "id": "demo",
        "source_path": "libraries/demo",
        "build_adapter": "none",
        "requirements": {},
        "runs": {"": {"adapter": "python", "path": "main.py", "arguments": ["--label", "it's spaced"]}},
    }
    rendered = "\n".join(_example_command_tabs(example, SYSTEM_REQUIREMENTS))
    assert "## Run the example" in rendered
    assert "isaacsim-cli run demo\n" in rendered
    assert "./isaacsim-cli.sh run demo\n" in rendered
    assert r".\isaacsim-cli.bat run demo" + "\n" in rendered
    assert "python main.py --label 'it'\"'\"'s spaced'" in rendered
    assert "python main.py --label 'it''s spaced'" in rendered
    assert "cd source/examples/libraries/demo\npython main.py" in rendered
    assert "demo:" not in rendered

    example["runs"][""]["documentation_arguments"] = ["--recording", "two words"]
    rendered = "\n".join(_example_command_tabs(example, SYSTEM_REQUIREMENTS))
    assert "isaacsim-cli run demo -- --recording 'two words'" in rendered
    assert "./isaacsim-cli.sh run demo -- --recording 'two words'" in rendered
    assert r".\isaacsim-cli.bat run demo -- --recording 'two words'" in rendered
    assert "python main.py --label 'it''s spaced' --recording 'two words'" in rendered

    example["requirements"]["platforms"] = ["win-64"]
    windows = "\n".join(_example_command_tabs(example, SYSTEM_REQUIREMENTS))
    assert "isaacsim-cli.sh" not in windows and "~~~bash" not in windows
    assert "isaacsim-cli.bat" in windows and "~~~powershell" in windows
    example["requirements"]["platforms"] = []

    example["runs"] = {"": {"adapter": "command", "path": None, "arguments": []}}
    rendered = "\n".join(_example_command_tabs(example, SYSTEM_REQUIREMENTS))
    assert "install-native" not in rendered

    example["build_adapter"] = "cmake"
    example["requirements"]["capabilities"] = [
        "cmake",
        "cpp",
        "python",
        "python_development",
    ]
    example["runs"] = {"": {"adapter": "python", "path": "main.py", "arguments": ["--label", "it's spaced"]}}
    rendered = "\n".join(_example_command_tabs(example, {**SYSTEM_REQUIREMENTS, "cpp_standard": 20}))
    assert "python main.py --label 'it'\"'\"'s spaced'" in rendered
    assert "python 'main.py' '--label' 'it''s spaced'" in rendered
    assert "-DISAACSIM_CXX_STANDARD=20" in rendered
    assert "-DISAACSIM_PYTHON_VERSION=3.12" in rendered
    assert "\"-DPython_EXECUTABLE=$(python -c 'import sys; print(sys.executable)')\"" in rendered

    example["runs"] = {"": {"adapter": "executable", "target": "inspect_native", "arguments": ["--check"]}}
    rendered = "\n".join(_example_command_tabs(example, {**SYSTEM_REQUIREMENTS, "cpp_standard": 20}))
    assert '"$example_build/bin/inspect_native" --check' in rendered
    assert "& \"$example_build/bin/inspect_native.exe\" '--check'" in rendered
    assert "examples.py" not in rendered
    assert "--workspace" not in rendered
