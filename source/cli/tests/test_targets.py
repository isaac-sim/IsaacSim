# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check manifest target dependencies across selection, builds, and delivery."""

import os
import runpy
import shutil
import subprocess
import sys
import threading
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import Mock, patch

import pytest
from isaacsim_cli.core.build import _build_examples, _create_runtime_environment, _find_runnable_examples, _python_roots
from isaacsim_cli.core.catalog import _serialize_listing, _serialize_requirements
from isaacsim_cli.core.execution import _run_selected, _test_selected
from isaacsim_cli.core.manifest import _load_collection, _load_requirements, _read_toml
from isaacsim_cli.core.models import (
    ExampleError,
    ExampleRequest,
    ProcessStillExitingError,
    _RuntimeContext,
    decode_catalog,
)
from isaacsim_cli.core.output import _BUILD_OUTPUT, BuildOutput, _JUnitReport
from isaacsim_cli.core.targets import expand_targets

ROOT = Path(__file__).resolve().parents[3]
_SCHEMA_3_EXAMPLE_KEYS = {
    "id",
    "title",
    "summary",
    "description",
    "path",
    "build_adapter",
    "run_adapter",
    "owners",
    "categories",
    "topics",
    "system_requirements",
    "module_requirements",
    "tests",
}


@pytest.fixture(autouse=True)
def _output_context(tmp_path: Path):
    """Provide the output context normally installed by command dispatch."""
    token = _BUILD_OUTPUT.set(BuildOutput(tmp_path / "logs", mode="plain"))
    try:
        yield
    finally:
        _BUILD_OUTPUT.reset(token)


def _target(root: Path, name: str, dependencies: tuple[str, ...] = ()) -> None:
    """Write a small Python target with one explicit test."""
    directory = root / "libraries" / name
    directory.mkdir(parents=True)
    (directory / "README.md").write_text(f"# {name}\n", encoding="utf-8")
    (directory / "main.py").write_text("print('ready')\n", encoding="utf-8")
    depends = str(list(dependencies)).replace("'", '"')
    (directory / "isaacsim.toml").write_text(
        f'id = "{name}"\ntitle = "{name}"\nsummary = "A test target."\n'
        'owners = ["isaacsim.performance.benchmarking"]\n'
        + '[build]\nadapter = "none"\n[run]\nadapter = "python"\npath = "main.py"\n'
        f'[requirements]\ndepends = {depends}\nsystem = ["python"]\n'
        'modules = [{name = "isaacsim_performance", surfaces = ["python"]}]\n'
        '[[test]]\nname = "check"\npath = "main.py"\n',
        encoding="utf-8",
    )


def test_junit_keeps_neighboring_file(tmp_path: Path) -> None:
    """Keep a pre-existing .tmp file intact across incremental report updates.

    Args:
        tmp_path: Temporary test directory.
    """
    report = tmp_path / "report.xml"
    neighbor = tmp_path / "report.xml.tmp"
    neighbor.write_text("keep me")
    with _JUnitReport(report).case("example", "test"):
        assert ET.parse(report).getroot().get("errors") == "1"
    assert ET.parse(report).getroot().get("errors") == "0"
    assert neighbor.read_text() == "keep me"
    assert set(tmp_path.iterdir()) == {report, neighbor}


def test_junit_failed_replace(tmp_path: Path) -> None:
    """Clean up temporary report data when the destination is a directory.

    Args:
        tmp_path: Temporary test directory.
    """
    report = tmp_path / "report.xml"
    report.mkdir()
    with pytest.raises(OSError):
        _JUnitReport(report)
    assert set(tmp_path.iterdir()) == {report}


@pytest.mark.skipif(os.name == "nt", reason="POSIX named pipe")
@pytest.mark.parametrize("group", ["examples/libraries", "applications/apps"])
def test_manifest_pipe(tmp_path: Path, group: str) -> None:
    """Report a named pipe in place of an example manifest without reading it.

    Args:
        tmp_path: Temporary test directory.
        group: Target collection containing the pipe.
    """
    path = tmp_path / group / "example"
    path.mkdir(parents=True)
    os.mkfifo(path / "isaacsim.toml")
    with patch.object(Path, "read_text", side_effect=AssertionError), pytest.raises(ExampleError, match="regular file"):
        _load_collection(tmp_path / "examples")


def test_recursive_manifest(tmp_path: Path) -> None:
    """Report an excessive nesting error with the offending manifest path.

    Args:
        tmp_path: Temporary test directory.
    """
    manifest = tmp_path / "isaacsim.toml"
    manifest.write_text("value = " + "[" * 4000 + "]" * 4000)
    with pytest.raises(ExampleError, match="Cannot read .*isaacsim.toml"):
        _read_toml(manifest)


def test_npm_source_inventory_after_build(tmp_path: Path) -> None:
    """Keep authored client files while excluding the npm adapter's local install."""
    from isaacsim_cli.core.catalog import _target_source_files

    client = tmp_path / "client"
    dependency = client / "node_modules" / "dependency"
    dependency.mkdir(parents=True)
    generated = (client / "package.json", client / "package-lock.json", dependency / "index.js")
    authored = {client / "build.mjs", tmp_path / "package.json"}
    for path in (*generated, *authored):
        path.write_text("{}", encoding="utf-8")

    example = Mock(root=tmp_path)
    example.build.adapter = "npm"
    example.build.path = client
    assert _target_source_files(example) == authored


def test_order_expands_transitive_shared_targets_once(tmp_path: Path) -> None:
    """Resolve a diamond without changing explicit selections."""
    for name, dependencies in {
        "root": ("left", "right"),
        "left": ("leaf",),
        "right": ("leaf",),
        "leaf": (),
        "unused": (),
    }.items():
        _target(tmp_path, name, dependencies)
    examples, _ = _load_collection(tmp_path)
    selected = tuple(next(item for item in examples if item.id == name) for name in ("root", "right"))
    assert [item.id for item in expand_targets(examples, selected)] == ["leaf", "left", "right", "root"]


@pytest.mark.parametrize(
    "graph, message",
    [
        ({"root": ("missing",)}, "Unknown required target: missing"),
        ({"root": ("root",)}, "Target dependency cycle"),
        ({"root": ("leaf",), "leaf": ("root",)}, "Target dependency cycle"),
    ],
)
def test_invalid_graphs_fail(tmp_path: Path, graph, message) -> None:
    """Reject unknown IDs and direct or indirect cycles."""
    for name, dependencies in graph.items():
        _target(tmp_path, name, dependencies)
    with pytest.raises(ExampleError, match=message):
        _load_collection(tmp_path)


def test_library_independent_and_aggregate_targets_allow_empty_modules() -> None:
    """Accept pure Python tools and aggregates while validating declared requirements."""
    assert _load_requirements({"modules": [], "depends": ["applications.sim_viewer.host"]}, "requirements").depends
    assert not _load_requirements({"modules": []}, "requirements").modules
    with pytest.raises(ExampleError, match="array of tables"):
        _load_requirements({"modules": "invalid"}, "requirements")
    with pytest.raises(ExampleError, match="stable manifest IDs"):
        _load_requirements({"modules": [], "depends": ["../host"]}, "requirements")
    with pytest.raises(ExampleError, match="unknown fields: targets"):
        _load_requirements({"modules": [], "targets": ["applications.sim_viewer.host"]}, "requirements")


def test_parallel_builds_wait_for_dependencies(tmp_path: Path) -> None:
    """Build independent dependencies concurrently before their parent."""
    for name, dependencies in (("root", ("left", "right")), ("left", ()), ("right", ())):
        _target(tmp_path, name, dependencies)
    examples, _ = _load_collection(tmp_path)
    closure = expand_targets(examples, (next(item for item in examples if item.id == "root"),))
    barrier = threading.Barrier(2)
    completed = set()

    def build(example):
        if example.id != "root":
            barrier.wait(timeout=5)
        else:
            assert completed == {"left", "right"}
        completed.add(example.id)

    _build_examples(closure, build, 2, repository_root=tmp_path)
    assert completed == {"root", "left", "right"}


def test_no_build_requires_current_dependencies(tmp_path: Path, monkeypatch) -> None:
    """Reject a stale dependency without launching a process."""
    _target(tmp_path, "root", ("leaf",))
    _target(tmp_path, "leaf")
    examples, _ = _load_collection(tmp_path)
    selected = next(item for item in examples if item.id == "root")
    run = Mock()
    monkeypatch.setattr("isaacsim_cli.core.execution._run_example", run)
    request = ExampleRequest(operation="run", source_root=str(tmp_path), no_build=True)
    with pytest.raises(ExampleError, match="current"):
        _run_selected(
            request,
            selected,
            tmp_path,
            tmp_path / "build",
            _RuntimeContext({}, None, targets=examples),
            Mock(),
            Mock(return_value=["root"]),
            targets=expand_targets(examples, (selected,)),
        )
    run.assert_not_called()


def test_explicit_tests_build_dependencies_without_selecting_their_tests(tmp_path: Path, monkeypatch) -> None:
    """Do not add dependency tests to an explicit test selection."""
    _target(tmp_path, "root", ("leaf",))
    _target(tmp_path, "leaf")
    examples, _ = _load_collection(tmp_path)
    selected = next(item for item in examples if item.id == "root")
    build = Mock()
    test = Mock(return_value=True)
    monkeypatch.setattr("isaacsim_cli.core.execution._test_example", test)
    request = ExampleRequest(operation="test", source_root=str(tmp_path))
    _test_selected(
        request,
        examples,
        ((selected, selected.tests[0]),),
        tmp_path / "build",
        _RuntimeContext({}, None, targets=examples),
        _JUnitReport(None),
        build,
        Mock(),
    )
    assert [call.args[0].id for call in build.call_args_list] == ["leaf", "root"]
    assert test.call_count == 1
    assert test.call_args.args[0].id == "root"


def test_a_test_process_still_exiting_stops_scheduling(tmp_path: Path, monkeypatch) -> None:
    """Start no later test while a killed test process may still hold the GPU, and keep the deadline message."""
    _target(tmp_path, "first")
    _target(tmp_path, "second")
    examples, _ = _load_collection(tmp_path)
    first, second = (next(item for item in examples if item.id == name) for name in ("first", "second"))
    message = "Test command timed out after 7 seconds. The process is still exiting after forced termination"
    test = Mock(side_effect=[ProcessStillExitingError(message), None])
    monkeypatch.setattr("isaacsim_cli.core.execution._test_example", test)
    request = ExampleRequest(operation="test", source_root=str(tmp_path))
    with pytest.raises(ProcessStillExitingError, match="timed out after 7 seconds"):
        _test_selected(
            request,
            examples,
            ((first, first.tests[0]), (second, second.tests[0])),
            tmp_path / "build",
            _RuntimeContext({}, None, targets=examples),
            _JUnitReport(None),
            Mock(),
            Mock(),
        )
    assert test.call_count == 1


def test_no_build_tests_reject_stale_dependencies(tmp_path: Path, monkeypatch) -> None:
    """Do not run a current root test when its dependency is stale."""
    _target(tmp_path, "root", ("leaf",))
    _target(tmp_path, "leaf")
    examples, _ = _load_collection(tmp_path)
    selected = next(item for item in examples if item.id == "root")
    next(item for item in examples if item.id == "leaf").run.path.unlink()
    test = Mock()
    monkeypatch.setattr("isaacsim_cli.core.execution._test_example", test)
    request = ExampleRequest(operation="test", source_root=str(tmp_path), no_build=True)
    status = _test_selected(
        request,
        examples,
        ((selected, selected.tests[0]),),
        tmp_path / "build",
        _RuntimeContext({}, None, targets=examples),
        _JUnitReport(None),
        Mock(),
        lambda candidates: _find_runnable_examples(candidates, tmp_path / "build", "Release"),
    )
    assert status == 1
    test.assert_not_called()


def test_benchmark_inventory_and_requirements_include_only_host_dependency() -> None:
    """Ship the host and its libraries without the Node frontend."""
    examples_dir = ROOT / "source/examples"
    listing = _serialize_listing(examples_dir, packaging=True)
    entry = next(item for item in listing["examples"] if item["id"] == "benchmarks.agent.http")
    assert set(entry) == {"id", "title", "summary", "files", "modules"}
    # Released decoders reject any other key in a schema 3 listing entry.
    document = _serialize_listing(examples_dir)
    assert all(set(item) == _SCHEMA_3_EXAMPLE_KEYS for item in document["examples"])
    assert any(item.id == "benchmarks.agent.http" for item in decode_catalog(document).examples)
    assert "source/applications/apps/sim_viewer/host/host.py" in entry["files"]
    assert "source/applications/apps/sim_viewer/host/scenes/falling_cube.usda" in entry["files"]
    assert not any("sim_viewer/client/" in path for path in entry["files"])
    assert "isaacsim_application" in entry["modules"]
    requirements = _serialize_requirements(examples_dir, ["benchmarks.agent.http"])
    assert requirements["modules"]
    examples, _ = _load_collection(examples_dir)
    closure = expand_targets(examples, (next(item for item in examples if item.id == "benchmarks.agent.http"),))
    assert [item.id for item in closure] == ["applications.sim_viewer.host", "benchmarks.agent.http"]
    assert not any(item.requirements.cpp_packages or item.requirements.npm_packages for item in closure)


def test_cli_benchmark_publishes_and_materializes_its_cli_dependency(tmp_path: Path) -> None:
    """Resolve the library-independent CLI and ship its source with the benchmark."""
    examples_dir = ROOT / "source/examples"
    examples, _ = _load_collection(examples_dir)
    target = next(item for item in examples if item.id == "benchmarks.cli")
    closure = expand_targets(examples, (target,))
    assert [item.id for item in closure] == ["tools.cli", "benchmarks.cli"]
    assert not closure[0].requirements.modules
    listing = _serialize_listing(examples_dir, packaging=True)
    entry = next(item for item in listing["examples"] if item["id"] == target.id)
    assert "source/cli/catalog_build.py" in entry["files"]
    assert "source/cli/isaacsim.toml" in entry["files"]
    assert "source/benchmarks/cli/main.py" in entry["files"]
    for item in listing["examples"]:
        if item["id"] in {target.id, "tools.cli"}:
            assert not any(path.startswith("source/cli/tests/") for path in item["files"])
    assert entry["modules"] == ["isaacsim_performance"]
    integration = runpy.run_path(str(ROOT / "source/libraries/testing/examples/run_examples_test.py"))
    destination = tmp_path / "source/examples"
    destination.mkdir(parents=True)
    shutil.copytree(target.root, tmp_path / "source/benchmarks/cli")
    integration["_copy_target_dependencies"](examples_dir, destination)
    assert (tmp_path / "source/cli/catalog_build.py").is_file()
    loaded, _ = _load_collection(destination)
    assert {item.id for item in loaded} == {"tools.cli", "benchmarks.cli"}


def test_ci_workspace_copies_declared_targets(tmp_path: Path) -> None:
    """Materialize the same dependency closure used by packaging."""
    integration = runpy.run_path(str(ROOT / "source/libraries/testing/examples/run_examples_test.py"))
    destination = tmp_path / "source/examples"
    benchmark = tmp_path / "source/benchmarks/agent/http"
    shutil.copytree(ROOT / "source/benchmarks/agent/http", benchmark)
    destination.mkdir(parents=True)
    integration["_copy_target_dependencies"](ROOT / "source/examples", destination)
    assert (tmp_path / "source/applications/apps/sim_viewer/host/host.py").is_file()
    assert not (tmp_path / "source/applications/apps/sim_viewer/client").exists()
    requirements = integration["_read_required_surfaces"](destination, ["benchmarks.agent.http"])
    assert requirements["isaacsim_application"] == {"python"}
    assert requirements["isaacsim_physics_engines_physx"] == {"python"}
    subprocess.run(
        [
            sys.executable,
            "-c",
            "import runpy, sys; from pathlib import Path; "
            "runpy.run_path(sys.argv[1])['_copy_target_dependencies'](Path(sys.argv[2]), Path(sys.argv[2]))",
            str(ROOT / "source/libraries/testing/examples/run_examples_test.py"),
            str(destination),
        ],
        check=True,
    )


def test_dependency_directories_are_importable_by_default(tmp_path: Path) -> None:
    """Expose each dependency directory once, and fail if one disappears."""
    for name, dependencies in {"root": ("left", "right"), "left": ("leaf",), "right": ("leaf",), "leaf": ()}.items():
        _target(tmp_path, name, dependencies)
    examples, _ = _load_collection(tmp_path)
    by_id = {item.id: item for item in examples}
    assert _python_roots(by_id["root"], examples) == tuple(by_id[name].root for name in ("leaf", "left", "right"))
    shutil.rmtree(by_id["leaf"].root)
    with pytest.raises(ExampleError, match="Invalid dependency import directory"):
        _python_roots(by_id["root"], examples)


def test_openusd_setting_banners_are_opt_in(tmp_path: Path, monkeypatch) -> None:
    """Keep OpenUSD settings banners out of example logs unless the caller requests them."""
    _target(tmp_path, "root")
    example = _load_collection(tmp_path)[0][0]
    key = "TF_ENV_SETTING_ALERTS_ENABLED"
    monkeypatch.delenv(key, raising=False)
    assert _create_runtime_environment(example, tmp_path)[key] == "0"
    assert key not in os.environ
    monkeypatch.setenv(key, "1")
    assert _create_runtime_environment(example, tmp_path)[key] == "1"
    assert _create_runtime_environment(example, tmp_path, overrides={key: "0"})[key] == "0"


def test_python_env_preserves_dependencies_and_test_override(tmp_path: Path, monkeypatch) -> None:
    """Add provider roots after overrides without changing other environment keys."""
    _target(tmp_path, "root")
    example = _load_collection(tmp_path)[0][0]
    provider = tmp_path / "provider"
    dependency = tmp_path / "dependency"
    provider.mkdir()
    dependency.mkdir()
    monkeypatch.setenv("PYTHONPATH", "original")
    overrides = {"PYTHONPATH": str(tmp_path / "test-overlay"), "ONLY_TEST": "yes"}
    baseline = _create_runtime_environment(example, tmp_path / "build", dependency, overrides)
    actual = _create_runtime_environment(example, tmp_path / "build", dependency, overrides, python_roots=(provider,))
    assert actual.pop("PYTHONPATH").split(os.pathsep) == [str(provider), *baseline.pop("PYTHONPATH").split(os.pathsep)]
    assert actual == baseline
    assert os.environ["PYTHONPATH"] == "original"


def test_python_consumers_are_isolated_in_parallel_and_manual_use(tmp_path: Path, monkeypatch) -> None:
    """Run real children with per-consumer roots, including test overrides and manual execution."""
    monkeypatch.delenv("PYTHONPATH", raising=False)
    for name in ("a", "b"):
        _target(tmp_path, f"provider_{name}")
        package = tmp_path / f"libraries/provider_{name}/sharing_{name}"
        package.mkdir(parents=True)
        (package / "__init__.py").write_text("VALUE = 42\n", encoding="utf-8")
        _target(tmp_path, f"consumer_{name}", (f"provider_{name}",))
        script = tmp_path / f"libraries/consumer_{name}/main.py"
        other = "b" if name == "a" else "a"
        script.write_text(
            f"import importlib.util\nfrom sharing_{name} import VALUE\nassert VALUE == 42\n"
            f"assert importlib.util.find_spec('sharing_{other}') is None\nprint('shared imports passed')\n",
            encoding="utf-8",
        )
        manifest = script.parent / "isaacsim.toml"
        with manifest.open("a", encoding="utf-8") as stream:
            stream.write(f'\n[test.environment]\nPYTHONPATH = "{tmp_path.as_posix()}"\n')
    examples, _ = _load_collection(tmp_path)
    consumers = tuple(item for item in examples if item.id.startswith("consumer_"))
    status = _test_selected(
        ExampleRequest(operation="test", source_root=str(tmp_path), test_jobs=2),
        examples,
        tuple((item, item.tests[0]) for item in consumers),
        tmp_path / "build",
        _RuntimeContext({}, None, targets=examples),
        _JUnitReport(None),
        Mock(),
        Mock(),
    )
    assert status == 0
    selected = consumers[0]
    assert (
        _run_selected(
            ExampleRequest(operation="run", source_root=str(tmp_path)),
            selected,
            tmp_path,
            tmp_path / "build",
            _RuntimeContext({}, None, targets=examples),
            Mock(),
            Mock(return_value=[item.id for item in examples]),
            targets=expand_targets(examples, (selected,)),
        )
        == 0
    )
    subprocess.run(
        [sys.executable, str(selected.run.path)],
        cwd=tmp_path.parent,
        env=dict(os.environ, PYTHONPATH=os.pathsep.join(map(str, _python_roots(selected, examples)))),
        check=True,
    )
    manifest = selected.root / "isaacsim.toml"
    manifest.write_text(manifest.read_text().replace('depends = ["provider_a"]', "depends = []"), encoding="utf-8")
    changed = _load_collection(tmp_path)[0]
    assert not _python_roots(next(item for item in changed if item.id == selected.id), changed)


def test_readiness_requires_the_complete_provider_closure(tmp_path: Path, monkeypatch) -> None:
    """A missing provider output blocks its consumers, but not unrelated targets."""
    for name, dependencies in (("root", ("leaf",)), ("leaf", ()), ("unrelated", ())):
        _target(tmp_path, name, dependencies)
    examples, _ = _load_collection(tmp_path)
    monkeypatch.setitem(_find_runnable_examples.__globals__, "_require_python_dependencies", Mock())
    monkeypatch.setitem(_find_runnable_examples.__globals__, "_require_cpp_dependencies", Mock())
    (tmp_path / "libraries/leaf/main.py").unlink()
    assert _find_runnable_examples(examples, tmp_path / "build", "Release") == ["unrelated"]


@pytest.mark.parametrize("dependencies", [("child", "parent"), ("parent", "child")])
def test_nested_ownership_and_ci_overlapping_copies(tmp_path: Path, dependencies: tuple[str, ...]) -> None:
    """Deliver only declared nested targets, and merge parent and child CI copies in either order."""
    source = tmp_path / "authored/source/examples"
    _target(source, "root", dependencies)
    _target(source, "parent")
    _target(source, "child", ("third",))
    _target(source, "third")
    shutil.move(source / "libraries/child", source / "libraries/parent/child")
    (source / "libraries/parent/parent-only.txt").write_text("keep", encoding="utf-8")
    destination = tmp_path / "materialized/source/examples"
    (source / "README.md").write_text("# Collection\n", encoding="utf-8")
    integration = runpy.run_path(str(ROOT / "source/libraries/testing/examples/run_examples_test.py"))
    roots = {"root": "libraries/root", "parent": "libraries/parent", "child": "libraries/parent/child"}
    integration["_materialize_selected_workspace"](
        source,
        ROOT / "source/libraries/system_requirements.toml",
        destination,
        tuple(roots[name] for name in (*dependencies, "root")),
    )
    assert (destination / "libraries/parent/parent-only.txt").read_text() == "keep"
    assert (destination / "libraries/parent/child/isaacsim.toml").is_file()
    assert (destination / "libraries/third/isaacsim.toml").is_file()
    # Parent ownership excludes a nested target unless it appears in the declared closure.
    from isaacsim_cli.core.catalog import _source_files

    assert not any(
        path.is_relative_to(source / "libraries/parent/child") for path in _source_files(source / "libraries/parent")
    )


@pytest.mark.parametrize(
    "checkout",
    ["authored", pytest.param("alias", marks=pytest.mark.skipif(os.name == "nt", reason="Needs symbolic links"))],
)
def test_cross_series_dependency_retains_partial_series_metadata(tmp_path: Path, checkout: str) -> None:
    """Deliver one series step without its sibling, also when the checkout path is a symbolic link."""
    source = tmp_path / "authored/source/examples"
    _target(source, "root", ("step",))
    _target(source, "step")
    _target(source, "sibling")
    series = source / "series/lesson"
    series.mkdir(parents=True)
    for name in ("step", "sibling"):
        shutil.move(source / f"libraries/{name}", series / name)
    (series / "README.md").write_text("# A lesson\n", encoding="utf-8")
    (series / "series.toml").write_text(
        'id = "lesson"\ntitle = "Lesson"\nsummary = "A test lesson."\nkind = "sequence"\n'
        '[[step]]\nexample = "step"\nlevel = "beginner"\n[[step]]\nexample = "sibling"\nlevel = "expert"\n',
        encoding="utf-8",
    )
    destination = tmp_path / "materialized/source/examples"
    shutil.copytree(source / "libraries/root", destination / "libraries/root")
    integration = runpy.run_path(str(ROOT / "source/libraries/testing/examples/run_examples_test.py"))
    if checkout == "alias":
        (tmp_path / checkout).symlink_to(tmp_path / "authored", target_is_directory=True)
    integration["_copy_target_dependencies"](tmp_path / checkout / "source/examples", destination)
    assert (destination / "series/lesson/series.toml").is_file()
    assert not (destination / "series/lesson/sibling").exists()
    selected, _ = _load_collection(destination, allow_partial_series=True)
    assert {item.id for item in selected} == {"root", "step"}
    assert integration["_read_required_surfaces"](destination, ["root"])["isaacsim_performance"] == {"python"}
