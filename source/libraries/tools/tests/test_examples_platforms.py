# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate platform restrictions before example dependency setup and execution."""

import sysconfig
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import pytest
from test_examples_runner import EXAMPLES_DIR, core, example_request, execute, patch_core


@pytest.fixture
def examples() -> tuple:
    """Load Pink's production manifest alongside an unrestricted example."""
    root = EXAMPLES_DIR
    pink = core.manifest._load_example(root / "series/motion_generation/pink_follow_target")
    other = core.manifest._load_example(root / "series/motion_generation/follow_target")
    return pink, other


@pytest.mark.parametrize("host", ["win-amd64", "linux-aarch64", "linux-x86_64"])
@pytest.mark.parametrize("command", ["build", "test"])
@pytest.mark.parametrize("active_dependencies", [False, True])
def test_collection_filters_before_dependency_setup(
    tmp_path: Path, examples: tuple, host: str, command: str, active_dependencies: bool
) -> None:
    """Exclude Pink from dependency resolution, builds, and test execution off Linux x86_64."""
    pink, other = examples
    supported = host == "linux-x86_64"
    expected = examples if supported else (other,)
    report = tmp_path / "junit.xml"
    argv = [command, "--installed", "--build-root", str(tmp_path / "build")]
    if active_dependencies:
        argv.append("--active-python-dependencies")
    if command == "test":
        argv.extend(["--junit-output", str(report)])
    request = example_request(argv)
    with (
        patch.object(sysconfig, "get_platform", return_value=host),
        patch_core("_load_collection", return_value=(examples, ())),
        patch_core("_prepare_python_dependencies", return_value=None) as prepare,
        patch_core("_validate_installed_python_dependencies") as validate,
        patch_core("_prepare_cpp_dependencies", return_value=None),
        patch_core("_build_example", return_value=tmp_path / "built") as build,
        patch_core("_test_example") as test,
        patch_core("_has_gpu", return_value=True),
    ):
        assert execute(request) == 0
    if active_dependencies:
        prepare.assert_not_called()
        packages = validate.call_args.args[0]
    else:
        assert prepare.call_args.args[0] == expected
        packages = core.manifest._collect_python_packages(prepare.call_args.args[0])
    assert ("pin" in {package.name for package in packages}) == supported
    assert ("pin-pink" in {package.name for package in packages}) == supported
    assert {call.args[0].id for call in build.call_args_list} == {example.id for example in expected}
    if command == "test":
        assert {call.args[0].id for call in test.call_args_list} == {example.id for example in expected}
        skipped = ET.parse(report).findall(".//testcase/skipped")
        assert len(skipped) == (0 if supported else len(pink.tests))
        if skipped:
            assert "Requires platform linux-64" in skipped[0].get("message")


@pytest.mark.parametrize("host", ["win-amd64", "linux-aarch64"])
@pytest.mark.parametrize("no_build", [False, True])
def test_only_unsupported_tests_skip_dependencies(tmp_path: Path, examples: tuple, host: str, no_build: bool) -> None:
    """Report platform skips without requiring shared dependencies from other examples.

    Args:
        tmp_path: Empty build and report directory.
        examples: Restricted and unrestricted examples in the collection.
        host: Unsupported host platform.
        no_build: Whether dependency installation is disabled.
    """
    pink, _ = examples
    report = tmp_path / "junit.xml"
    argv = ["test", "--installed", "--build-root", str(tmp_path / "build")]
    argv.extend(["--junit-output", str(report), pink.id])
    if no_build:
        argv.append("--no-build")
    request = example_request(argv)
    with (
        patch.object(sysconfig, "get_platform", return_value=host),
        patch_core("_load_collection", return_value=(examples, ())),
        patch_core("_prepare_dependencies") as prepare,
        patch_core("_find_runnable_examples") as current_builds,
        patch_core("_build_example") as build,
        patch_core("_test_example") as test,
    ):
        assert execute(request) == 0
    prepare.assert_not_called()
    current_builds.assert_not_called()
    build.assert_not_called()
    test.assert_not_called()
    skipped = ET.parse(report).findall(".//testcase/skipped")
    assert len(skipped) == len(pink.tests)
    assert all("Requires platform linux-64" in item.get("message") for item in skipped)


@pytest.mark.parametrize("host", ["win-amd64", "linux-aarch64"])
def test_explicit_run_rejected_before_dependency_setup(tmp_path: Path, examples: tuple, host: str, capsys) -> None:
    """Explain the platform restriction without attempting to install or import Pink."""
    request = example_request(["run", "--installed", "--build-root", str(tmp_path), examples[0].id])
    with (
        patch.object(sysconfig, "get_platform", return_value=host),
        patch_core("_load_collection", return_value=(examples, ())),
        patch_core("_prepare_dependencies") as prepare,
        patch_core("_run_example") as run,
    ):
        assert execute(request) == 1
    prepare.assert_not_called()
    run.assert_not_called()
    assert "Requires platform linux-64" in capsys.readouterr().err


@pytest.mark.parametrize("host", ["win-amd64", "linux-aarch64", "linux-x86_64"])
def test_frontend_requirements_filter_unsupported_examples(examples: tuple, host: str) -> None:
    """The public entry point receives only usable examples and their dependencies."""
    with (
        patch.object(sysconfig, "get_platform", return_value=host),
        patch_core("_load_collection", return_value=(examples, ())),
    ):
        requirements = core.catalog._serialize_requirements(
            EXAMPLES_DIR, [example.id for example in examples], action="test"
        )
    supported = host == "linux-x86_64"
    assert (examples[0].id in requirements["examples"]) == supported
    assert ("pin==4.0.0" in requirements["python_packages"]) == supported
    assert examples[1].id in requirements["examples"]


@pytest.mark.parametrize("host", ["win-amd64", "linux-aarch64"])
@pytest.mark.parametrize("command", ["build", "run", "test"])
def test_dependency_platform_restrictions_prevent_execution(
    tmp_path: Path, examples: tuple, host: str, command: str
) -> None:
    """Skip or reject a root when a required target cannot run on this host."""
    pink, other = examples
    other = replace(other, requirements=replace(other.requirements, depends=(pink.id,)))
    request = example_request([command, "--installed", "--build-root", str(tmp_path), other.id])
    with (
        patch.object(sysconfig, "get_platform", return_value=host),
        patch_core("_load_collection", return_value=((pink, other), ())),
        patch_core("_prepare_dependencies", return_value=core.models._RuntimeContext({}, None)) as prepare,
        patch_core("_build_example") as build,
        patch_core("_run_example") as run,
        patch_core("_test_example") as test,
    ):
        assert execute(request) == (1 if command == "run" else 0)
    if prepare.called:
        assert prepare.call_args.args[1] == ()
    build.assert_not_called()
    run.assert_not_called()
    test.assert_not_called()


@pytest.mark.parametrize("depth", [0, 1, 2])
@pytest.mark.parametrize("has_gpu", [False, True])
def test_gpu_skip_uses_only_the_selected_dependency_closure(
    tmp_path: Path, examples: tuple, depth: int, has_gpu: bool
) -> None:
    """Skip consumers of GPU targets, but not consumers with unrelated GPU targets."""
    pink, other = examples
    provider = replace(
        pink,
        id="gpu_provider",
        requirements=replace(pink.requirements, platforms=(), system=("gpu", "python"), depends=()),
    )
    bridge = replace(
        other,
        id="cpu_bridge",
        requirements=replace(other.requirements, system=("python",), depends=(provider.id,)),
    )
    dependencies = ((), (provider.id,), (bridge.id,))[depth]
    consumer = replace(other, requirements=replace(other.requirements, system=("python",), depends=dependencies))
    report = tmp_path / "junit.xml"
    request = example_request(
        ["test", "--installed", "--build-root", str(tmp_path / "build"), "--junit-output", str(report), consumer.id]
    )
    with (
        patch.object(sysconfig, "get_platform", return_value="linux-x86_64"),
        patch_core("_load_collection", return_value=((provider, bridge, consumer), ())),
        patch_core("_prepare_dependencies", return_value=core.models._RuntimeContext({}, None)),
        patch_core("_has_gpu", return_value=has_gpu),
        patch_core("_build_example", return_value=tmp_path / "built") as build,
        patch_core("_test_example") as test,
    ):
        assert execute(request) == 0
    skipped = ET.parse(report).findall(".//testcase/skipped")
    if depth and not has_gpu:
        build.assert_not_called()
        test.assert_not_called()
        assert len(skipped) == len(consumer.tests)
        assert all(item.get("message") == "Requires a GPU" for item in skipped)
    else:
        expected = {consumer.id}
        if depth:
            expected.add(provider.id)
        if depth == 2:
            expected.add(bridge.id)
        assert {call.args[0].id for call in build.call_args_list} == expected
        assert {call.args[0].id for call in test.call_args_list} == {consumer.id}
        assert not skipped


@pytest.mark.parametrize("action", ["build", "test", "run"])
def test_requirements_exclude_unavailable_dependency_closures(examples: tuple, action: str) -> None:
    """Never report packages for a root with an unavailable transitive dependency."""
    pink, other = examples
    other = replace(other, requirements=replace(other.requirements, depends=(pink.id,)))
    with (
        patch.object(sysconfig, "get_platform", return_value="win-amd64"),
        patch_core("_load_collection", return_value=((pink, other), ())),
    ):
        if action == "run":
            with pytest.raises(core.models.ExampleError, match=f"Dependency {pink.id}"):
                core.catalog._serialize_requirements(EXAMPLES_DIR, [other.id], action=action)
        else:
            requirements = core.catalog._serialize_requirements(EXAMPLES_DIR, [other.id], action=action)
            assert requirements["examples"] == []
            assert requirements["python_packages"] == []


@pytest.mark.parametrize("platforms", [[], ["windows"], ["linux-64", "linux-64"], "linux-64"])
def test_invalid_platform_requirements_are_rejected(platforms: object) -> None:
    """Reject misspelled, duplicate, empty, and malformed restrictions."""
    with pytest.raises(core.models.ExampleError, match="platforms"):
        core.manifest._load_requirements(
            {"platforms": platforms, "modules": [{"name": "isaacsim_robot_motion", "surfaces": ["python"]}]},
            "requirements",
        )


def test_platform_restriction_defaults_to_unrestricted(examples: tuple) -> None:
    """Existing manifests and unsupported hosts remain usable when no restriction is declared."""
    example = replace(examples[0], requirements=replace(examples[0].requirements, platforms=()))
    with patch.object(sysconfig, "get_platform", return_value="unknown-host"):
        assert core.manifest._platform_unavailable_reason(example) is None


@pytest.mark.parametrize("has_gpu", [False, True])
def test_mixed_renderer_gpu_skip(tmp_path: Path, has_gpu: bool) -> None:
    """Run the software-capable viewport test even when its RTX sibling must skip."""
    viewer = core.manifest._load_example(EXAMPLES_DIR / "series/viewer/viewport_orchestrated")
    report = tmp_path / "junit.xml"
    request = example_request(
        ["test", "--installed", "--build-root", str(tmp_path / "build"), "--junit-output", str(report), viewer.id]
    )
    with (
        patch_core("_load_collection", return_value=((viewer,), ())),
        patch_core("_prepare_dependencies", return_value=core.models._RuntimeContext({}, None)),
        patch_core("_has_gpu", return_value=has_gpu),
        patch_core("_build_example", return_value=tmp_path / "built"),
        patch_core("_test_example") as test,
    ):
        assert execute(request) == 0
    expected = {"lite_gl", "full_rtx"} if has_gpu else {"lite_gl"}
    assert {call.args[1].name for call in test.call_args_list} == expected
    for call in test.call_args_list:
        selected = call.args[1]
        assert selected.arguments[selected.arguments.index("--backend") + 1] == selected.name.replace("_", ".")
    cases = ET.parse(report)
    skipped = cases.findall(".//testcase/skipped")
    assert [case.get("name") for case in cases.findall(".//testcase[skipped]")] == ([] if has_gpu else ["full_rtx"])
    assert [item.get("message") for item in skipped] == ([] if has_gpu else ["Requires a GPU"])
