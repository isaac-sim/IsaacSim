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

"""Exercise standalone documentation orchestration without building native libraries."""

import ast
import shutil
import subprocess
import sys
from pathlib import Path
from unittest import mock

import pytest

from tools.isaacsim_libraries.docs import build_docs


@pytest.fixture
def prepared(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """Create the required prepared documentation inputs."""
    monkeypatch.setattr(build_docs, "OUTPUT_ROOT", tmp_path / "html")
    monkeypatch.setattr(build_docs.inputs, "generate_site", mock.Mock())
    monkeypatch.setattr(build_docs.inputs, "BUILD_ROOT", tmp_path)
    catalog = tmp_path / "library_catalog.json"
    catalog.write_text('{"distributions": []}', encoding="utf-8")
    monkeypatch.setattr(build_docs.inputs, "LIBRARY_CATALOG", catalog)
    monkeypatch.setattr(build_docs.inputs, "SOURCE_ROOT", tmp_path / "source")
    monkeypatch.setattr(build_docs.inputs, "STAGING_PREFIX", tmp_path / "stage")
    monkeypatch.setattr(build_docs.inputs, "PIXI_ENVIRONMENTS", tmp_path / "envs")
    (tmp_path / "envs/runtime/lib/python3.12/site-packages").mkdir(parents=True)
    for filename in ("source/index.rst", "doxygen/xml/index.xml"):
        path = tmp_path / filename
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch()
    (tmp_path / "stage/python").mkdir(parents=True)
    return tmp_path


def test_sphinx_imports_staged_solver_without_runtime_leakage(prepared: Path) -> None:
    """Import staged solver dependencies without exposing another native runtime.

    Args:
        prepared: Prepared documentation inputs and isolated runtime environment.
    """
    runtime = prepared / "envs/runtime/lib/python3.12/site-packages"
    dependencies = prepared / "stage/dependencies/python"
    nested = dependencies / "cmeel.prefix/lib/python3.12/site-packages"
    nested.mkdir(parents=True)
    (dependencies / "pink.py").write_text("import pinocchio\n", encoding="utf-8")
    (nested / "pinocchio.py").write_text("import numpy\n", encoding="utf-8")
    (runtime / "usdex.py").write_text("raise RuntimeError('Duplicate USD runtime')\n", encoding="utf-8")
    (prepared / "stage/python/numpy.py").write_text("ORIGIN = 'staged'\n", encoding="utf-8")
    result = subprocess.run(
        [
            sys.executable,
            "-S",
            "-c",
            "import importlib.util; import pink; "
            "assert pink.pinocchio.numpy.ORIGIN == 'staged'; "
            "assert importlib.util.find_spec('usdex') is None",
        ],
        cwd=prepared,
        env=build_docs.build_environment(),
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.parametrize("mode", ["--sphinx-only", "--no-build"])
def test_prepared_docs_without_runtime(prepared: Path, mode: str) -> None:
    """Reuse staged packages without requiring a separate Pixi runtime.

    Args:
        prepared: Prepared documentation inputs.
        mode: Documentation reuse mode to exercise.
    """
    runtime = prepared / "envs/runtime/lib/python3.12/site-packages"
    files = {
        "pin-pink": {"pink.py": "import pinocchio\n"},
        "pin": {"cmeel.prefix/lib/python3.12/site-packages/pinocchio.py": "STAGED = True\n"},
    }
    for name, contents in files.items():
        metadata = runtime / f"{name.replace('-', '_')}-1.0.dist-info"
        metadata.mkdir()
        dependencies = "Requires-Dist: pin\n" if name == "pin-pink" else ""
        (metadata / "METADATA").write_text(f"Name: {name}\nVersion: 1.0\n{dependencies}", encoding="utf-8")
        for relative, content in contents.items():
            path = runtime / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content, encoding="utf-8")
        records = [*contents, f"{metadata.name}/METADATA", f"{metadata.name}/RECORD"]
        (metadata / "RECORD").write_text("".join(f"{entry},,\n" for entry in records), encoding="utf-8")
    # Use the production distribution staging code, then remove its input runtime.
    build_docs.inputs._stage_distribution_dependencies(runtime, prepared / "stage/dependencies/python", ("pin-pink",))
    shutil.rmtree(prepared / "envs/runtime")
    with (
        mock.patch.object(build_docs.inputs, "prepare"),
        mock.patch.object(build_docs.subprocess, "run", return_value=mock.Mock(returncode=0)) as run,
    ):
        assert build_docs.main([mode]) == 0
    assert run.call_args.args[0][-1] == str(prepared / "html")
    environment = run.call_args.kwargs["env"]
    assert str(prepared / "envs/runtime") not in environment["PYTHONPATH"]
    result = subprocess.run(
        [sys.executable, "-S", "-c", "import pink; assert pink.pinocchio.STAGED"],
        cwd=prepared,
        env=environment,
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_sphinx_warnings_fail_by_default(prepared: Path) -> None:
    """Preserve warnings-as-errors and propagate Sphinx failures."""
    cache = prepared / "doctrees"
    cache.mkdir()
    (cache / "environment.pickle").write_bytes(b"failed build cache")
    with mock.patch.object(build_docs.subprocess, "run", return_value=mock.Mock(returncode=2)) as run:
        assert build_docs.main(["--sphinx-only", "--jobs", "2"]) == 2
    assert not cache.exists()
    build_docs.inputs.generate_site.assert_called_once()
    command = run.call_args.args[0]
    assert "-W" in command
    assert command[command.index("-j") + 1] == "2"
    environment = run.call_args.kwargs["env"]
    assert str(prepared / "stage/python") in environment["PYTHONPATH"]
    assert str(build_docs.inputs.PIXI_BUILD_PREFIX / "lib") in environment["LD_LIBRARY_PATH"]


def test_doxygen_failure_stops_before_sphinx(prepared: Path) -> None:
    """Fail immediately if native reference generation fails."""
    failure = build_docs.subprocess.CalledProcessError(1, "doxygen")
    with (
        mock.patch.object(build_docs.inputs, "prepare") as prepare,
        mock.patch.object(build_docs.subprocess, "run", side_effect=failure) as run,
    ):
        assert build_docs.main(["--no-build"]) == 1
    prepare.assert_called_once_with(build_libraries=False)
    run.assert_called_once()
    assert run.call_args.args[0][0] == "doxygen"


def test_sphinx_only_requires_prepared_inputs(prepared: Path) -> None:
    """Do not render a partial site if required staged inputs are missing."""
    (prepared / "doxygen/xml/index.xml").unlink()
    with mock.patch.object(build_docs.subprocess, "run") as run:
        assert build_docs.main(["--sphinx-only"]) == 1
    run.assert_not_called()


def test_warning_override_is_explicit(prepared: Path) -> None:
    """Allow warnings only when the caller requests diagnostic output."""
    cache = prepared / "doctrees"
    cache.mkdir()
    with mock.patch.object(build_docs.subprocess, "run", return_value=mock.Mock(returncode=0)) as run:
        assert build_docs.main(["--sphinx-only", "--allow-warnings"]) == 0
    assert not cache.exists()
    assert "-W" not in run.call_args.args[0]


def test_linkcheck_keeps_rendered_pages_and_reports_broken_links(prepared: Path) -> None:
    """Check links beside the rendered site and return Sphinx's broken-link status."""
    rendered = prepared / "doctrees"
    rendered.mkdir()
    with mock.patch.object(build_docs.subprocess, "run", return_value=mock.Mock(returncode=1)) as run:
        assert build_docs.main(["--sphinx-only", "--linkcheck"]) == 1
    command = run.call_args.args[0]
    assert command[command.index("-b") + 1] == "linkcheck"
    assert command[command.index("-d") + 1] == str(prepared / "linkcheck-doctrees")
    assert command[-1] == str(prepared / "linkcheck")
    assert "-W" not in command
    assert rendered.exists()


def test_ci_and_local_default_to_parallel_workers(monkeypatch: pytest.MonkeyPatch) -> None:
    """Use the same automatic worker selection in CI and local builds."""
    monkeypatch.setenv("CI", "true")
    assert build_docs.build_parser().parse_args([]).jobs == "auto"
    monkeypatch.delenv("CI")
    assert build_docs.build_parser().parse_args([]).jobs == "auto"


def test_old_catalog_requires_full_build(prepared: Path) -> None:
    """Do not silently omit export macros when restaging an outdated build."""
    build_docs.inputs.LIBRARY_CATALOG.write_text(
        '{"distributions": [{"complete": true, "modules": [{"name": "demo"}]}]}', encoding="utf-8"
    )
    with mock.patch.object(build_docs.inputs, "prepare"), mock.patch.object(build_docs.subprocess, "run") as run:
        assert build_docs.main(["--no-build"]) == 1
    run.assert_not_called()


def test_pixi_work_directory_is_excluded_from_api_docs() -> None:
    """Keep generated environments and recipe sources out of the Sphinx source tree."""
    config = build_docs.CONFIG_ROOT / "conf.py"
    # Inspect the configuration without importing native schema dependencies.
    tree = ast.parse(config.read_text(encoding="utf-8"))
    patterns = next(
        ast.literal_eval(node.value)
        for node in tree.body
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "exclude_patterns" for target in node.targets)
    )
    assert ".pixi" in patterns
