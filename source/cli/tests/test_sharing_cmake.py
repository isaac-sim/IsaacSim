# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise dependency source composition and consumer freshness with real CMake builds."""

import json
import os
import shutil
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock

import pytest
from isaacsim_cli.core import build, execution
from isaacsim_cli.core.manifest import _load_collection, _SystemRequirements, _TestConfiguration
from isaacsim_cli.core.models import ExampleError, _CppDependencyEnvironment, _RuntimeContext

pytestmark = pytest.mark.skipif(
    sys.platform != "linux" or not shutil.which("cmake") or not shutil.which("c++"),
    reason="Needs the Linux CMake/C++ toolchain",
)


@pytest.fixture
def native_targets(tmp_path: Path):
    """Write a runnable static-library provider and a source-based consumer."""
    workspace = tmp_path / "workspace with spaces"
    for name in ("provider", "consumer"):
        root = workspace / "libraries" / name
        root.mkdir(parents=True)
        target = "provider_demo" if name == "provider" else "demo"
        identifier = "provider.raw" if name == "provider" else name
        (root / "README.md").write_text(f"# {name}\n", encoding="utf-8")
        (root / "isaacsim.toml").write_text(
            f'id = "{identifier}"\ntitle = "{name}"\nsummary = "A native sharing probe."\nowners = ["isaacsim.common.logging"]\n'
            f'[build]\nadapter = "cmake"\ntargets = ["{target}"]\n'
            f'[run]\nadapter = "executable"\ntarget = "{target}"\n'
            '[requirements]\nsystem = ["cmake", "cpp"]\n'
            'modules = [{name = "isaacsim_common", surfaces = ["native_sdk"]}]\n'
            + ('depends = ["provider.raw"]\n' if name == "consumer" else ""),
            encoding="utf-8",
        )
        (root / "Main.cpp").write_text(
            '#include <cstdio>\n#include "answer.h"\nint main() { std::printf("%d\\n", answer()); }\n', encoding="utf-8"
        )
    provider = workspace / "libraries/provider"
    (provider / "answer.h").write_text("int answer();\n", encoding="utf-8")
    (provider / "answer.cpp").write_text('#include "answer.h"\nint answer() { return 42; }\n', encoding="utf-8")
    (provider / "CMakeLists.txt").write_text(
        "cmake_minimum_required(VERSION 3.16)\nproject(Sharing LANGUAGES CXX)\n"
        'add_library(answer STATIC answer.cpp)\ntarget_include_directories(answer INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}")\n'
        "add_executable(provider_demo Main.cpp)\ntarget_link_libraries(provider_demo PRIVATE answer)\n"
        'set_target_properties(provider_demo PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")\n',
        encoding="utf-8",
    )
    (workspace / "libraries/consumer/CMakeLists.txt").write_text(
        "cmake_minimum_required(VERSION 3.16)\nproject(Consumer LANGUAGES CXX)\n"
        "if(DEFINED ISAACSIM_TARGET_SOURCE_DIR_unrelated OR DEFINED ISAACSIM_TARGET_SOURCE_DIR_consumer)\n"
        'message(FATAL_ERROR "Unrelated or own source directory was exposed")\nendif()\n'
        'add_subdirectory("${ISAACSIM_TARGET_SOURCE_DIR_provider.raw}" provider-build EXCLUDE_FROM_ALL)\n'
        "add_executable(demo Main.cpp)\ntarget_link_libraries(demo PRIVATE answer)\n"
        'set_target_properties(demo PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")\n',
        encoding="utf-8",
    )
    return _load_collection(workspace)[0]


def test_source_dependency_freshness_failure_and_relocation(native_targets, tmp_path: Path, monkeypatch) -> None:
    """Rebuild changed sources incrementally, clean after moved dependencies, and reject failed builds."""
    examples = native_targets
    by_id = {item.id: item for item in examples}
    root = tmp_path / "build with spaces"
    runtime = _RuntimeContext({}, None, targets=examples + (replace(by_id["provider.raw"], id="unrelated"),))
    system = _SystemRequirements("3.16", "3.30", 11, 17, "3.12")
    commands = []
    configure_states = []
    original = build._run_checked

    def run(command, *args, **kwargs):
        assert "--fresh" not in command
        if "-S" in command:
            directory = Path(command[command.index("-B") + 1])
            configure_states.append(((directory / "CMakeCache.txt").exists(), (directory / "CMakeFiles").exists()))
        commands.append(command)
        return original(command, *args, **kwargs)

    monkeypatch.setattr(build, "_run_checked", run)
    monkeypatch.setattr(build, "_require_python_dependencies", Mock())
    monkeypatch.setattr(build, "_require_cpp_dependencies", Mock())

    def compile_target(name, destination=root, config="Release"):
        return build._build_example(
            by_id[name], runtime, system, destination, shutil.which("cmake"), config, None, None, None, None
        )

    def runnable(destination=root, config="Release"):
        return build._find_runnable_examples(examples, destination, config)

    def cleaned():
        return any("--clean-first" in command for command in commands)

    demo = root / "consumer/bin/demo"
    compile_target("provider.raw")
    compile_target("consumer")
    assert not cleaned()
    assert set(runnable()) == {"provider.raw", "consumer"}
    assert subprocess.check_output([demo], text=True).strip() == "42"
    for malformed in ("{", "[]", '{"sources": {"provider.raw": 1}}', '{"sources": {"provider.raw": {}}}'):
        (root / "consumer" / build._STATE_FILE).write_text(malformed, encoding="utf-8")
        commands.clear()
        compile_target("consumer")
        assert configure_states[-1] == (False, False)
        assert cleaned()
    (by_id["provider.raw"].root / "answer.cpp").write_text("int answer() { return 43; }\n", encoding="utf-8")
    assert not runnable()
    compile_target("provider.raw")
    assert runnable() == ["provider.raw"]
    commands.clear()
    compile_target("consumer")
    assert configure_states[-1] == (True, True) and not cleaned()
    assert subprocess.check_output([demo], text=True).strip() == "43"
    # A documentation edit invalidates readiness, but CMake finds nothing to compile or link.
    (by_id["provider.raw"].root / "README.md").write_text("# provider\n\nEdited.\n", encoding="utf-8")
    assert not runnable()
    linked = demo.stat().st_mtime_ns
    compile_target("provider.raw")
    compile_target("consumer")
    assert configure_states[-2:] == [(True, True)] * 2 and not cleaned()
    assert demo.stat().st_mtime_ns == linked
    assert set(runnable()) == {"provider.raw", "consumer"}
    relocated = tmp_path / "relocated"
    shutil.copytree(root, relocated)
    compile_target("provider.raw", relocated)
    compile_target("consumer", relocated)
    assert configure_states[-1] == (False, False)
    assert set(runnable(relocated)) == {"provider.raw", "consumer"}
    compile_target("provider.raw", relocated, "Debug")
    compile_target("consumer", relocated, "Debug")
    assert set(runnable(relocated, "Debug")) == {"provider.raw", "consumer"}

    def fail_build(command, *args, **kwargs):
        result = original(command, *args, **kwargs)
        if "--build" in command:
            raise failure
        return result

    # A build that fails or is interrupted late is not runnable. Its retry keeps the cache and objects.
    first = tmp_path / "first"
    monkeypatch.setattr(build, "_run_checked", fail_build)
    for name, destination, failure in (
        ("provider.raw", root, ExampleError("Injected build failure")),
        ("consumer", root, KeyboardInterrupt()),
        ("consumer", first, ExampleError("Injected build failure")),
    ):
        with pytest.raises(type(failure)):
            compile_target(name, destination)
    assert json.loads((root / "provider.raw" / build._STATE_FILE).read_text()) == {"python_generation": None}
    assert not runnable()
    monkeypatch.setattr(build, "_run_checked", run)
    commands.clear()
    compile_target("provider.raw")
    assert runnable() == ["provider.raw"]
    compile_target("consumer")
    compile_target("consumer", first)
    assert configure_states[-3:] == [(True, True)] * 3 and not cleaned()
    assert demo.stat().st_mtime_ns == linked
    assert set(runnable()) == {"provider.raw", "consumer"}

    # A moved dependency replaces every object. Make would reuse an object that is newer than the source in
    # the new directory: one from a failed build of the moved copy, or one that is newer than an old moved file.
    provider = by_id["provider.raw"]
    moved = tmp_path / "moved provider"
    shutil.copytree(provider.root, moved)
    (moved / "answer.cpp").write_text("int answer() { return 44; }\n", encoding="utf-8")
    os.utime(moved / "answer.cpp", (0, 0))
    by_id["provider.raw"] = replace(provider, root=moved)
    runtime = replace(runtime, targets=tuple(by_id.values()))
    monkeypatch.setattr(build, "_run_checked", fail_build)
    with pytest.raises(ExampleError):
        compile_target("consumer")
    monkeypatch.setattr(build, "_run_checked", run)
    for location, output in ((provider.root, "43"), (moved, "44")):
        by_id["provider.raw"] = replace(provider, root=location)
        runtime = replace(runtime, targets=tuple(by_id.values()))
        commands.clear()
        compile_target("consumer")
        assert configure_states[-1] == (False, False) and cleaned()
        assert subprocess.check_output([demo], text=True).strip() == output

    consumer = by_id["consumer"]
    by_id["consumer"] = replace(consumer, requirements=replace(consumer.requirements, depends=()))
    runtime = replace(runtime, targets=tuple(by_id.values()))
    manifest = consumer.root / "isaacsim.toml"
    manifest.write_text(manifest.read_text().replace('depends = ["provider.raw"]\n', ""), encoding="utf-8")
    (consumer.root / "Main.cpp").write_text("int main() { return 0; }\n", encoding="utf-8")
    (consumer.root / "CMakeLists.txt").write_text(
        "cmake_minimum_required(VERSION 3.16)\nproject(Consumer LANGUAGES CXX)\n"
        "if(DEFINED ISAACSIM_TARGET_SOURCE_DIR_provider.raw)\n"
        'message(FATAL_ERROR "Removed dependency is still visible")\nendif()\n'
        'add_executable(demo Main.cpp)\nset_target_properties(demo PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")\n',
        encoding="utf-8",
    )
    commands.clear()
    compile_target("consumer")
    assert configure_states[-1] == (False, False) and cleaned()


def test_npm_readiness_does_not_expect_native_link_fingerprints(native_targets, tmp_path: Path, monkeypatch) -> None:
    """A frontend can depend on a native target without linking it."""
    provider = next(item for item in native_targets if item.id == "provider.raw")
    consumer = next(item for item in native_targets if item.id == "consumer")
    script = consumer.root / "main.py"
    script.write_text("print('ready')\n", encoding="utf-8")
    consumer = replace(
        consumer,
        build=replace(consumer.build, adapter="npm", targets=(), path=consumer.root),
        run=replace(consumer.run, adapter="python", path=script, target=None),
    )
    targets = (provider, consumer)
    runtime = _RuntimeContext({}, None, targets=targets)
    root = tmp_path / "build"
    monkeypatch.setattr(build, "_require_python_dependencies", Mock())
    monkeypatch.setattr(build, "_require_cpp_dependencies", Mock())
    monkeypatch.setattr(build, "_build_npm_example", Mock())
    for target in targets:
        build._build_example(
            target,
            runtime,
            _SystemRequirements("3.16", "3.30", 11, 17, "3.12"),
            root,
            shutil.which("cmake"),
            "Release",
            None,
            None,
            None,
            None,
        )
    assert build._find_runnable_examples(targets, root, "Release") == ["provider.raw", "consumer"]


def test_header_only_dependency(native_targets, tmp_path: Path, monkeypatch) -> None:
    """Compose an interface library without installation or export rules."""
    provider = next(item for item in native_targets if item.id == "provider.raw")
    cmake = provider.root / "CMakeLists.txt"
    cmake.write_text(
        cmake.read_text().replace("answer STATIC answer.cpp", "answer INTERFACE"),
        encoding="utf-8",
    )
    (provider.root / "answer.h").write_text("inline int answer() { return 42; }\n", encoding="utf-8")
    root = tmp_path / "build"
    runtime = _RuntimeContext({}, None, targets=native_targets)
    monkeypatch.setattr(build, "_require_python_dependencies", Mock())
    monkeypatch.setattr(build, "_require_cpp_dependencies", Mock())
    for name in ("provider.raw", "consumer"):
        target = next(item for item in native_targets if item.id == name)
        build._build_example(
            target,
            runtime,
            _SystemRequirements("3.16", "3.30", 11, 17, "3.12"),
            root,
            shutil.which("cmake"),
            "Release",
            None,
            None,
            None,
            None,
        )
    assert subprocess.check_output([root / "consumer/bin/demo"], text=True).strip() == "42"
    assert set(build._find_runnable_examples(native_targets, root, "Release")) == {"provider.raw", "consumer"}


def test_external_cpp_environment_reaches_consumer_build_run_and_test(
    native_targets, tmp_path: Path, monkeypatch
) -> None:
    """Exercise transitive environment activation through a local Pixi transport."""
    provider = next(item for item in native_targets if item.id == "provider.raw")
    consumer = next(item for item in native_targets if item.id == "consumer")
    provider = replace(provider, requirements=replace(provider.requirements, cpp_packages=(("probe", "1"),)))
    targets = (provider, consumer)
    pixi = tmp_path / "pixi"
    log = tmp_path / "wrapped.log"
    pixi.write_text(
        f"#!{sys.executable}\nimport os, sys\n"
        "command = sys.argv[sys.argv.index('--') + 1:]\n"
        f"with open({str(log)!r}, 'a') as stream: stream.write(command[0] + '\\n')\n"
        "os.execv(command[0], command)\n",
        encoding="utf-8",
    )
    pixi.chmod(0o755)
    runtime = _RuntimeContext({}, _CppDependencyEnvironment(pixi, tmp_path / "pixi.toml"), targets=targets)
    root = tmp_path / "build"
    monkeypatch.setattr(build, "_require_python_dependencies", Mock())
    monkeypatch.setattr(build, "_require_cpp_dependencies", Mock())
    for target in targets:
        build._build_example(
            target,
            runtime,
            _SystemRequirements("3.16", "3.30", 11, 17, "3.12"),
            root,
            shutil.which("cmake"),
            "Release",
            None,
            None,
            None,
            None,
        )
    assert execution._run_example(consumer, root / "consumer", (), runtime) == 0
    execution._test_example(
        consumer, _TestConfiguration("environment", None, (), 30, 0, ("42",), (), {}), root / "consumer", runtime
    )
    wrapped = log.read_text().splitlines()
    assert len(wrapped) == 6
    assert wrapped[-2:] == [str(root / "consumer/bin/demo")] * 2
