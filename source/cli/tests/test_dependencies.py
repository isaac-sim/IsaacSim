# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate transitive capability selection without installing library runtimes."""

from __future__ import annotations

import contextlib
import json
import os
import shutil
from collections.abc import Callable
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import pytest
from isaacsim_cli.core import build as example_build
from isaacsim_cli.core import dependencies as dependency
from isaacsim_cli.core.manifest import _DependencyConfig, _PythonPackageRequirement
from isaacsim_cli.core.models import (
    BackendError,
    ExampleError,
    _DependencyBuildRequiredError,
    _RuntimeContext,
    decode_catalog,
)
from isaacsim_cli.core.wheels import resolve_package_extras


def test_transitive_extras_union_and_cycles() -> None:
    """Retain features requested through several parents without looping on cycles."""
    packages = {
        "isaacsim-app": {
            "dependencies": ["isaacsim-rendering"],
            "optional_dependencies": {"lite-gl": ["isaacsim-rendering[lite-gl]"]},
        },
        "isaacsim-rendering": {
            "dependencies": [],
            "optional_dependencies": {"lite-gl": [], "full-rtx": ["isaacsim-provider"]},
        },
        "isaacsim-provider": {"dependencies": ["isaacsim-rendering[full-rtx]"]},
    }
    modules = [
        {"name": "isaacsim_app", "surfaces": ["python", "native_sdk"], "extras": ["lite-gl"]},
        {"name": "isaacsim_rendering", "surfaces": ["python"], "extras": ["full-rtx"]},
    ]
    assert resolve_package_extras(modules, packages, "python") == {
        "isaacsim-app": ("lite-gl",),
        "isaacsim-rendering": ("full-rtx", "lite-gl"),
        "isaacsim-provider": (),
    }
    assert resolve_package_extras(modules, packages, "native_sdk") == {
        "isaacsim-app": (),
        "isaacsim-rendering": (),
    }
    assert "isaacsim-provider" not in resolve_package_extras(modules[:1], packages, "python")


def test_unknown_extra_fails_before_installation() -> None:
    """Reject an unsupported capability instead of letting pip warn and ignore it."""
    with pytest.raises(BackendError, match="does not declare extras: full-rtx"):
        resolve_package_extras(
            [{"name": "isaacsim_rendering", "surfaces": ["python"], "extras": ["full-rtx"]}],
            {"isaacsim-rendering": {"dependencies": [], "optional_dependencies": {"lite-gl": []}}},
            "python",
        )


def test_catalog_accepts_only_the_feature_aware_schema() -> None:
    """Read feature-aware listings and reject listings from another schema."""
    assert not decode_catalog({"schema_version": 3, "examples": [], "series": []}).examples
    with pytest.raises(BackendError, match="listing schema 3"):
        decode_catalog({"schema_version": 2, "examples": [], "series": []})


DEVELOPER = _DependencyConfig(reuse_environment=True)
# Offline pip without the host configuration or indexes.
OFFLINE_PIP = {name: value for name, value in os.environ.items() if not name.startswith("PIP_")}
OFFLINE_PIP["PIP_CONFIG_FILE"] = os.devnull


def _example(root: Path, name: str, *requirements: _PythonPackageRequirement) -> SimpleNamespace:
    """Return a CMake example that declares external Python packages."""
    return SimpleNamespace(
        id=name,
        root=root / name,
        requirements=SimpleNamespace(python_packages=requirements, cpp_packages=(), system=(), depends=()),
        build=SimpleNamespace(adapter="cmake", targets=()),
        run=SimpleNamespace(adapter="executable"),
    )


@pytest.fixture
def installer(monkeypatch: pytest.MonkeyPatch) -> mock.Mock:
    """Publish dependency directories without pip and return the replaced installer."""
    installer = mock.Mock()
    monkeypatch.setattr(dependency, "_ambient_python_versions", dict)
    monkeypatch.setattr(dependency, "_install_python_dependencies", installer)
    monkeypatch.setattr(dependency, "_validate_installed_python_dependencies", lambda *args, **kwargs: None)
    monkeypatch.setattr(dependency, "_validate_external_distributions", lambda *args, **kwargs: None)
    monkeypatch.setattr(dependency, "_pip_check", lambda *args, **kwargs: 0)
    return installer


def _prepare_dependencies(
    root: Path,
    examples: tuple[SimpleNamespace, ...],
    config: _DependencyConfig = DEVELOPER,
    operation: str = "build",
    **request: bool,
) -> _RuntimeContext:
    """Prepare or check the Python dependencies of a command that selects every example."""
    fields = {"no_build": False, "active_python_dependencies": False, "refresh_python_dependencies": False, **request}
    with contextlib.ExitStack() as resources:
        return dependency._prepare_dependencies(
            SimpleNamespace(operation=operation, **fields), examples, root, config, resources, examples
        )


def test_developer_overlays_follow_requirement_sets(tmp_path: Path, installer: mock.Mock) -> None:
    """Share equal requirement sets, refresh one in place, and never touch dependency-free or installed targets."""
    requirement = _PythonPackageRequirement("example-package", "1.0")
    first, second, empty = (
        _example(tmp_path, name, *packages)
        for name, packages in (
            ("first", (requirement,)),
            ("second", (_PythonPackageRequirement("example-package", "1.0.0"),)),
            ("empty", ()),
        )
    )
    override = _PythonPackageRequirement("transitive-package", "2.0")
    overridden = _DependencyConfig(reuse_environment=True, python_overrides=(override,))
    equivalent_override = _DependencyConfig(
        reuse_environment=True, python_overrides=(_PythonPackageRequirement("transitive-package", "2.0.0"),)
    )
    path = dependency._prepare_python_dependencies((first,), tmp_path, DEVELOPER)
    generation = dependency._python_generation(path)
    assert generation
    assert dependency._prepare_python_dependencies((second,), tmp_path, DEVELOPER) == path
    assert dependency._python_generation(path) == generation
    assert dependency._prepare_python_dependencies((empty,), tmp_path, overridden) is None
    assert dependency._require_python_dependencies((empty,), tmp_path, overridden) is None
    override_path = dependency._prepare_python_dependencies((first,), tmp_path, overridden)
    marker = json.loads((override_path / dependency.DEPENDENCY_STATE_FILE).read_text())
    assert marker["python_override_state"] == dependency._python_override_state(
        (dependency._canonical_python_requirement(override),)
    )
    override_generation = dependency._python_generation(override_path)
    assert dependency._require_python_dependencies((second,), tmp_path, equivalent_override) == override_path
    assert dependency._prepare_python_dependencies((second,), tmp_path, equivalent_override) == override_path
    assert dependency._python_generation(override_path) == override_generation
    installer.reset_mock()
    # A consumer imports its targets' sources, so it shares their requirement set.
    consumer = _example(tmp_path, "consumer")
    consumer.requirements.depends = ("first",)
    runtime = _prepare_dependencies(
        tmp_path, (first, second, empty, consumer), equivalent_override, refresh_python_dependencies=True
    )
    assert runtime.python_dependencies == {
        "first": override_path,
        "second": override_path,
        "empty": None,
        "consumer": override_path,
    }
    installer.assert_called_once()
    assert dependency._python_generation(override_path) != override_generation
    assert dependency._require_python_dependencies((first,), tmp_path, overridden) == override_path
    assert dependency._python_generation(path) == generation
    assert dependency._prepare_python_dependencies((second,), tmp_path, DEVELOPER, refresh=True) == path
    refreshed = dependency._python_generation(path)
    assert refreshed != generation
    assert dependency._require_python_dependencies((first,), tmp_path, DEVELOPER) == path
    installer.side_effect = RuntimeError("installation failed")
    with pytest.raises(RuntimeError, match="installation failed"):
        dependency._prepare_python_dependencies((first,), tmp_path, DEVELOPER, refresh=True)
    assert dependency._python_generation(path) == refreshed
    # A changed direct-pin constraint requires a new publication into the same directory, not a second one.
    constrained = _DependencyConfig(
        reuse_environment=True, python_constraints=(_PythonPackageRequirement("other", "2"),)
    )
    with pytest.raises(_DependencyBuildRequiredError):
        dependency._require_python_dependencies((first,), tmp_path, constrained)
    installer.side_effect = None
    assert dependency._prepare_python_dependencies((first,), tmp_path, constrained) == path
    assert dependency._python_generation(path) != refreshed
    equivalent_constraint = _DependencyConfig(
        reuse_environment=True, python_constraints=(_PythonPackageRequirement("other", "2.0"),)
    )
    assert dependency._require_python_dependencies((second,), tmp_path, equivalent_constraint) == path
    assert len(list((tmp_path / "python-dependency-sets").iterdir())) == 2
    installed = tmp_path / dependency.PYTHON_DEPENDENCY_DIRECTORY
    installed.mkdir()
    assert dependency._prepare_python_dependencies((empty,), tmp_path) is None
    assert not installed.exists() and path.is_dir()


def test_developer_wheel_override_identity(tmp_path: Path) -> None:
    """Keep direct wheel URLs and hashes in the effective target and validation state."""
    example = _example(tmp_path, "first", _PythonPackageRequirement("package", "1.0"))
    wheel = _PythonPackageRequirement("package", "1.0", "https://example.invalid/package.whl", "a" * 64)
    config = _DependencyConfig(reuse_environment=True, python_overrides=(wheel,))
    requirements, path = dependency._python_dependency_target((example,), tmp_path, config)
    assert requirements == (wheel,)
    state = dependency._python_dependency_state(requirements, config)
    installed_config = _DependencyConfig(python_overrides=(_PythonPackageRequirement("package", "1.0.0"),))
    assert dependency._python_dependency_state(requirements, installed_config)["python_override_state"] == (
        dependency._python_override_state(installed_config.python_overrides)
    )
    changed_hash = _PythonPackageRequirement(wheel.name, wheel.version, wheel.url, "b" * 64)
    changed_config = _DependencyConfig(reuse_environment=True, python_overrides=(changed_hash,))
    assert dependency._python_dependency_state(requirements, changed_config) != state
    changed_url = _PythonPackageRequirement(
        wheel.name, wheel.version, "https://other.invalid/package.whl", wheel.sha256
    )
    changed_config = _DependencyConfig(reuse_environment=True, python_overrides=(changed_url,))
    assert dependency._python_dependency_target((example,), tmp_path, changed_config)[1] != path


def test_empty_developer_workload_skips_state_and_preserves_caches(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, installer: mock.Mock
) -> None:
    example = _example(tmp_path, "empty")
    cache = tmp_path / "python-dependencies" / "existing"
    cache.mkdir(parents=True)
    guards = [installer, mock.Mock(), mock.Mock()]
    monkeypatch.setattr(dependency, "_ambient_python_versions", guards[1])
    monkeypatch.setattr(dependency, "_python_dependency_state", guards[2])
    assert dependency._prepare_python_dependencies((example,), tmp_path, DEVELOPER) is None
    assert dependency._require_python_dependencies((example,), tmp_path, DEVELOPER) is None
    for operation in ("build", "run"):
        assert _prepare_dependencies(tmp_path, (example,), operation=operation).python_dependencies == {"empty": None}
    assert cache.is_dir()
    # Empty workloads must not inspect ambient packages or call pip.
    for guard in guards:
        guard.assert_not_called()


@pytest.fixture
def native_builds(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, installer: mock.Mock) -> SimpleNamespace:
    """Build and check CMake examples without running CMake; give ``compiler`` a side effect to fail compilations."""
    compiler = mock.Mock()
    monkeypatch.setattr(example_build, "_create_run_command", lambda *args: [])
    monkeypatch.setattr(example_build, "_source_digest", lambda *args: "source")
    monkeypatch.setattr(example_build, "_run_checked", compiler)
    monkeypatch.setattr(
        example_build,
        "_read_cmake_cache",
        lambda path: {"CMAKE_BUILD_TYPE": "Release", "CMAKE_HOME_DIRECTORY": str(tmp_path / path.parent.name)},
    )
    sdk = SimpleNamespace(library_build_dir=tmp_path / "sdk", artifact_digest="sdk")
    tools = SimpleNamespace(cmake_minimum_version="3.0", cmake_policy_maximum_version="4.0")

    def build(example: SimpleNamespace, overlay: Path | None) -> None:
        runtime = _RuntimeContext({example.id: overlay}, None)
        example_build._build_example(
            example, runtime, tools, tmp_path / "build", "cmake", "Release", None, None, None, None, sdk
        )

    def ready(examples: list[SimpleNamespace], config: _DependencyConfig = DEVELOPER) -> list[str]:
        return example_build._find_runnable_examples(
            tuple(examples), tmp_path / "build", "Release", "sdk", dependency_config=config
        )

    return SimpleNamespace(build=build, ready=ready, compiler=compiler, root=tmp_path / "build")


@pytest.mark.parametrize("config", [DEVELOPER, _DependencyConfig()])
def test_native_consumers_follow_overlay_publication(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, native_builds: SimpleNamespace, config: _DependencyConfig
) -> None:
    """Make every consumer of a refreshed overlay stale, keep readiness through failures, and rebuild one at a time."""
    requirement = _PythonPackageRequirement("fixture-native-dependency", "1.0")
    examples = [_example(tmp_path, name, requirement) for name in ("first", "second")]
    build_root = native_builds.root
    overlay = dependency._prepare_python_dependencies((examples[0],), build_root, config)
    for example in examples:
        native_builds.build(example, overlay)
    assert native_builds.ready(examples, config) == ["first", "second"]
    old_generation = dependency._python_generation(overlay)
    dependency._prepare_python_dependencies((examples[1],), build_root, config, refresh=True)
    assert dependency._python_generation(overlay) != old_generation
    assert native_builds.ready(examples, config) == []
    sentinel = build_root / "first" / "stale-file"
    sentinel.touch()
    native_builds.build(examples[0], overlay)
    assert not sentinel.exists()
    assert native_builds.ready(examples, config) == ["first"]
    # A failed compilation keeps its incremental outputs for the retry, and stays unready meanwhile.
    incremental = build_root / "first" / "incremental"
    incremental.touch()
    native_builds.compiler.side_effect = ExampleError("compilation failed")
    with pytest.raises(ExampleError, match="compilation failed"):
        native_builds.build(examples[0], overlay)
    assert native_builds.ready(examples, config) == []
    native_builds.compiler.side_effect = None
    native_builds.build(examples[0], overlay)
    assert incremental.exists() and native_builds.ready(examples, config) == ["first"]
    current = dependency._python_generation(overlay)
    rename = Path.rename

    def fail_publish(path: Path, target: Path) -> Path:
        if target == overlay and path.name.startswith(".python-dependencies-") and not path.name.endswith("-backup"):
            raise OSError("publication failed")
        return rename(path, target)

    monkeypatch.setattr(Path, "rename", fail_publish)
    with pytest.raises(ExampleError, match="publication failed"):
        dependency._prepare_python_dependencies((examples[0],), build_root, config, refresh=True)
    assert dependency._python_generation(overlay) == current
    assert native_builds.ready(examples, config) == ["first"]


def test_unusable_developer_sets_only_block_their_consumers(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, native_builds: SimpleNamespace
) -> None:
    """Exclude only the users of a missing or invalid set from readiness and ``test --no-build``."""
    first, second, third = (
        _example(tmp_path, name, _PythonPackageRequirement(f"{name}-package", "1"))
        for name in ("first", "second", "third")
    )
    examples = (first, second, third, _example(tmp_path, "empty"))
    directory = {}
    for example in examples:
        directory[example.id] = dependency._prepare_python_dependencies((example,), native_builds.root, DEVELOPER)
        native_builds.build(example, directory[example.id])
    shutil.rmtree(directory["second"])

    def reject_third(path: Path, overrides: tuple[_PythonPackageRequirement, ...] = ()) -> None:
        if path == directory["third"]:
            raise ExampleError("External Python dependency closure contains Isaac Sim distribution")

    monkeypatch.setattr(dependency, "_validate_external_distributions", reject_third)
    assert native_builds.ready(list(examples)) == ["first", "empty"]
    runtime = _prepare_dependencies(native_builds.root, examples, operation="test", no_build=True)
    assert runtime.python_dependencies == {"first": directory["first"], "second": None, "third": None, "empty": None}
    for unusable in (second, third):
        with pytest.raises(_DependencyBuildRequiredError) as error:
            _prepare_dependencies(native_builds.root, (unusable,), operation="run")
    # The last set has an invalid closure rather than a missing directory.
    assert isinstance(error.value.__cause__, ExampleError)


def test_developer_config_takes_indexes_and_pins_from_the_owning_checkout(tmp_path: Path) -> None:
    """Read extra indexes from the checkout's SDK declaration and pin every set to the direct pins of all examples."""
    cli = tmp_path / "source/cli"
    cli.mkdir(parents=True)
    shutil.copy(Path(example_build.__file__).parents[1] / "sdk_config.py", cli)
    (cli / "sdk.toml").write_text('extra_index_urls = ["https://public.invalid/simple"]\n')
    (cli / "sdk.internal.toml").write_text('extra_index_urls = ["https://owner.invalid/simple"]\n')
    examples = tuple(
        _example(tmp_path, name, _PythonPackageRequirement(name, version)) for name, version in (("a", "1"), ("b", "2"))
    )
    override = _PythonPackageRequirement("b", "3")
    config = example_build._developer_dependency_config(
        tmp_path, _DependencyConfig(python_overrides=(override,)), examples
    )
    assert config.reuse_environment and config.extra_index_urls == ("https://owner.invalid/simple",)
    assert config.python_constraints == (_PythonPackageRequirement("a", "1"), override)


def test_developer_resolution_keeps_pip_controls_indexes_and_constraints(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Resolve and install under runtime and catalog pins with explicit extra indexes and inherited pip controls."""
    commands = []

    def run(command: list[str], directory: Path, environment: dict[str, str]) -> None:
        constraints = Path(command[command.index("--constraint") + 1]).read_text()
        commands.append((command, constraints, directory, environment))
        if "--report" in command:
            download = {"url": "https://example.invalid/example.whl", "archive_info": {"hashes": {"sha256": "abc"}}}
            Path(command[command.index("--report") + 1]).write_text(
                json.dumps({"install": [{"metadata": {"name": "example"}, "download_info": download}]})
            )

    monkeypatch.setattr(dependency, "_run_checked", run)
    monkeypatch.setattr(dependency, "_ambient_python_versions", lambda: {"ambient": "3", "example": "1.0"})
    environment = {"PIP_NO_INDEX": "1", "PIP_FIND_LINKS": str(tmp_path)}
    extra_index = "--extra-index-url=https://extra.invalid/simple"
    config = _DependencyConfig(
        reuse_environment=True,
        extra_index_urls=("https://extra.invalid/simple",),
        python_constraints=(_PythonPackageRequirement("other", "2"),),
    )
    # The runtime provides every direct requirement; only a forced resolution still reaches pip.
    dependency._install_python_dependencies(
        (_PythonPackageRequirement("example", "1.0"),), None, tmp_path, environment, config
    )
    (command, constraints, directory, used_environment), *_ = commands
    assert len(commands) == 1 and directory == tmp_path and used_environment == environment
    assert "--dry-run" in command and "--ignore-installed" not in command and "--no-deps" not in command
    assert extra_index in command and "example==1.0" in command
    assert constraints == "ambient==3\nexample==1.0\nother==2\n"
    commands.clear()
    dependency._install_python_dependencies(
        (_PythonPackageRequirement("missing", "1.0"),), tmp_path / "target", tmp_path, environment, config
    )
    resolution, installation = (command for command, *_ in commands)
    assert "--dry-run" in resolution and extra_index in resolution and "missing==1.0" in resolution
    assert "--target" in installation and extra_index in installation and "--no-deps" in installation
    assert "example @ https://example.invalid/example.whl#sha256=abc" in installation


def test_developer_resolver_two_local_indexes_and_sdk_constraint(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, wheel_index: tuple[Path, Callable[..., None]]
) -> None:
    primary, wheel = wheel_index
    secondary = tmp_path / "secondary"
    secondary.mkdir()
    wheel("fixture-sdk-dependency", "1.0", {})
    wheel("fixture-sdk-dependency", "2.0", {})
    wheel("fixture-private-example", "1.0", {}, requires=("fixture_sdk_dependency>=1",))
    shutil.move(str(primary / "fixture-private-example"), secondary)
    monkeypatch.setattr(dependency, "_ambient_python_versions", dict)
    environment = {**OFFLINE_PIP, "PIP_INDEX_URL": primary.as_uri()}
    requirement = (_PythonPackageRequirement("fixture-private-example", "1.0"),)

    def install(extras: tuple[str, ...], pin: str, destination: Path | None) -> None:
        constraint = _PythonPackageRequirement("fixture-sdk-dependency", pin)
        config = _DependencyConfig(reuse_environment=True, extra_index_urls=extras, python_constraints=(constraint,))
        dependency._install_python_dependencies(requirement, destination, tmp_path, environment, config)

    with pytest.raises(ExampleError, match="Command failed"):
        install((), "1.0", None)
    target = tmp_path / "target"
    install((secondary.as_uri(),), "1.0", target)
    assert sorted(path.name for path in target.glob("*.dist-info")) == [
        "fixture_private_example-1.0.dist-info",
        "fixture_sdk_dependency-1.0.dist-info",
    ]
    with pytest.raises(ExampleError, match="Command failed"):
        install((secondary.as_uri(),), "0.1", None)


@pytest.mark.parametrize(("installed", "conflicts"), [("1.0", True), ("2.0+local", False)])
def test_union_resolution_checks_installed_transitives_without_reinstalling_them(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    wheel_index: tuple[Path, Callable[..., None]],
    installed: str,
    conflicts: bool,
) -> None:
    """Report an ambient transitive that conflicts with a requirement, but accept one no index serves."""
    index, wheel = wheel_index
    wheel("fixture-root", "1.0", {}, requires=("fixture-dependency>=2",))
    wheel("fixture-dependency", "1.0", {})
    wheel("fixture-dependency", "2.0", {})
    metadata = tmp_path / "site" / f"fixture_dependency-{installed}.dist-info"
    metadata.mkdir(parents=True)
    (metadata / "METADATA").write_text(f"Metadata-Version: 2.1\nName: fixture-dependency\nVersion: {installed}\n")
    monkeypatch.setattr(
        dependency, "_ambient_python_versions", lambda: {"fixture-root": "1.0", "fixture-dependency": installed}
    )
    environment = {**OFFLINE_PIP, "PIP_INDEX_URL": index.as_uri(), "PYTHONPATH": str(tmp_path / "site")}
    requirement = (_PythonPackageRequirement("fixture-root", "1.0"),)
    with contextlib.ExitStack() as outcome:
        if conflicts:
            outcome.enter_context(pytest.raises(ExampleError, match="Command failed"))
        dependency._install_python_dependencies(requirement, None, tmp_path, environment, DEVELOPER)
