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

"""Validate process-level preparation of the installed physics engine runtimes."""

from __future__ import annotations

import subprocess
import sys
import textwrap
from collections.abc import Callable
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest


def _run_isolation_script(script: str) -> None:
    result = subprocess.run(
        [sys.executable, "-c", textwrap.dedent(script)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, f"Child process failed.\nstdout:\n{result.stdout}\nstderr:\n{result.stderr}"


def _record_setup(
    monkeypatch: pytest.MonkeyPatch, engines: set[str], register_usd_schemas: Callable[[], None] | None = None
) -> list[str]:
    """Stub the runtime's engine discovery and library loading, recording what setup loads.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
        engines: Engine names (``physx``, ``newton``) reported as installed.
        register_usd_schemas: Replacement for OVNewton's schema registration hook.

    Returns:
        Loaded library names and schema registrations, in order.
    """
    from isaacsim.physics_engines.runtime.impl import runtime

    events: list[str] = []
    ovnewton = ModuleType("ovnewton")
    ovnewton.register_usd_schemas = register_usd_schemas or (lambda: events.append("register_usd_schemas"))
    installed_modules = {f"isaacsim.physics_engines.{engine}" for engine in engines}

    def find_package_directory(package: str) -> Path:
        assert package == "ovphysx" and "physx" in engines, f"Unexpected lookup: {package}"
        return Path(f"/packages/{package}")

    def import_module(module: str) -> None:
        assert module == "isaacsim.usd.ovstage"
        events.append("ovstage_runtime")

    monkeypatch.setattr(runtime, "importlib", SimpleNamespace(import_module=import_module))
    monkeypatch.setattr(runtime, "_done", False)
    monkeypatch.setattr(runtime, "_is_installed", installed_modules.__contains__)
    monkeypatch.setattr(runtime, "find_package_directory", find_package_directory)
    monkeypatch.setattr(runtime, "load_shared_library", lambda path: events.append(path.name))
    monkeypatch.setattr(runtime, "_register_robot_schema", lambda: events.append("register_robot_schema"))
    monkeypatch.setitem(sys.modules, "ovnewton", ovnewton)
    return events


def test_setup_registers_schemas_before_loading_ovphysx(monkeypatch: pytest.MonkeyPatch) -> None:
    """Register the robot and OVNewton schemas exactly once before OvPhysX can read them."""
    from isaacsim.physics_engines.runtime.impl import runtime

    events = _record_setup(monkeypatch, {"physx", "newton"})

    runtime.setup()
    runtime.setup()

    assert events == [
        "ovstage_runtime",
        "register_robot_schema",
        "register_usd_schemas",
        runtime._OVPHYSX_LIBRARY_NAME,
    ]


@pytest.mark.parametrize("engines", [{"physx"}, {"newton"}, set()], ids=["physx-only", "newton-only", "no-engine"])
def test_setup_loads_only_installed_engine_runtimes(monkeypatch: pytest.MonkeyPatch, engines: set[str]) -> None:
    """Configure OVStage for any engine selection, skipping the runtimes of uninstalled engines."""
    from isaacsim.physics_engines.runtime.impl import runtime

    events = _record_setup(monkeypatch, engines)

    runtime.setup()

    expected = ["ovstage_runtime", "register_robot_schema"]
    if "newton" in engines:
        expected.append("register_usd_schemas")
    if "physx" in engines:
        expected.append(runtime._OVPHYSX_LIBRARY_NAME)
    assert events == expected
    assert runtime._done


def test_setup_can_retry_after_schema_registration_failure(monkeypatch: pytest.MonkeyPatch) -> None:
    """Leave setup incomplete when schema registration fails so callers can retry."""
    from isaacsim.physics_engines.runtime.impl import runtime

    attempts = 0

    def register_usd_schemas() -> None:
        nonlocal attempts
        attempts += 1
        if attempts == 1:
            raise RuntimeError("schema registration failed")

    _record_setup(monkeypatch, {"physx", "newton"}, register_usd_schemas)

    with pytest.raises(RuntimeError, match="schema registration failed"):
        runtime.setup()

    assert not runtime._done
    runtime.setup()
    assert runtime._done
    assert attempts == 2


def test_setup_can_retry_after_ovstage_loading_failure(monkeypatch: pytest.MonkeyPatch) -> None:
    """Retry schema registration and engine loading after the USD adapter fails to load."""
    from isaacsim.physics_engines.runtime.impl import runtime

    events = _record_setup(monkeypatch, {"physx", "newton"})
    recording_importlib = runtime.importlib

    def fail_import(module: str) -> None:
        raise RuntimeError("OVStage loading failed")

    monkeypatch.setattr(runtime, "importlib", SimpleNamespace(import_module=fail_import))
    with pytest.raises(RuntimeError, match="OVStage loading failed"):
        runtime.setup()
    assert not runtime._done
    assert not events

    monkeypatch.setattr(runtime, "importlib", recording_importlib)
    runtime.setup()
    assert runtime._done
    assert events == ["ovstage_runtime", "register_robot_schema", "register_usd_schemas", runtime._OVPHYSX_LIBRARY_NAME]


@pytest.mark.parametrize("with_physx", [True, False], ids=["with-physx", "without-physx"])
def test_windows_runtime_registers_only_installed_dll_directories(
    monkeypatch: pytest.MonkeyPatch, with_physx: bool
) -> None:
    """Register engine DLL directories before delegating OVStage loading to the USD adapter."""
    from isaacsim.physics_engines.runtime.impl import runtime

    events = _record_setup(monkeypatch, {"physx"} if with_physx else set())
    monkeypatch.setattr(runtime, "sys", SimpleNamespace(platform="win32"))
    monkeypatch.setattr(runtime, "add_dll_directories", lambda paths: events.extend(str(path) for path in paths))

    runtime.setup()

    expected = [str(Path("/packages/ovphysx") / name) for name in ("lib", "plugins")] if with_physx else []
    expected.extend(["ovstage_runtime", "register_robot_schema"])
    if with_physx:
        expected.append(runtime._OVPHYSX_LIBRARY_NAME)
    assert events == expected


def test_robot_schema_directory_is_found_without_importing_its_package() -> None:
    """Find the robot schema's generated resources without importing ``usd.schema.isaac``, which imports ``pxr``."""
    _run_isolation_script("""
        import sys

        from isaacsim.physics_engines.runtime.impl import runtime

        directory = runtime._find_robot_schema_directory()
        assert (directory / "plugInfo.json").is_file()
        assert (directory / "generatedSchema.usda").is_file()
        assert "usd.schema.isaac" not in sys.modules
        assert not any(name == "pxr" or name.startswith("pxr.") for name in sys.modules)
    """)


def test_missing_robot_schema_is_reported(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Raise ImportError when no ``usd`` package location holds the generated robot schema."""
    from isaacsim.physics_engines.runtime.impl import runtime

    # A source-tree layout has the plugInfo.json without the generated definitions, so it does not count.
    source_tree = tmp_path / runtime._ROBOT_SCHEMA_DIRECTORY
    source_tree.mkdir(parents=True)
    (source_tree / "plugInfo.json").write_text("{}")
    spec = SimpleNamespace(submodule_search_locations=[str(tmp_path)])
    monkeypatch.setattr(runtime.importlib.util, "find_spec", lambda name: spec if name == "usd" else None)
    with pytest.raises(ImportError, match="robot schema"):
        runtime._find_robot_schema_directory()

    monkeypatch.setattr(runtime.importlib.util, "find_spec", lambda name: None)
    with pytest.raises(ImportError, match="robot schema"):
        runtime._find_robot_schema_directory()


def test_engine_discovery_does_not_fail_on_unresolvable_modules(monkeypatch: pytest.MonkeyPatch) -> None:
    """Treat a module without a spec, or with a missing parent package, as not installed."""
    from isaacsim.physics_engines.runtime.impl import runtime

    monkeypatch.setitem(sys.modules, "_isaacsim_specless_module", ModuleType("_isaacsim_specless_module"))
    assert not runtime._is_installed("_isaacsim_specless_module")
    assert not runtime._is_installed("_isaacsim_missing_parent.engine")
    assert runtime._is_installed("isaacsim.physics_engines.runtime")


def test_setup_exposes_registered_schema_fallbacks_without_importing_pxr() -> None:
    """Populate applied Newton and PhysX schemas through OVStage's private USD runtime."""
    _run_isolation_script("""
        import sys

        import numpy as np

        from isaacsim.physics_engines.runtime import setup

        assert not any(name == "pxr" or name.startswith("pxr.") for name in sys.modules)
        setup()
        assert not any(name == "pxr" or name.startswith("pxr.") for name in sys.modules)

        import ovstage

        stage_text = '''#usda 1.0

        def PhysicsScene "Scene" (
            prepend apiSchemas = ["NewtonSceneAPI", "PhysxSceneAPI"]
        )
        {
        }
        '''

        with ovstage.Stage("newton-schema-registration-test") as stage:
            # Select the fallbacks the applied schemas declare, which exist only if setup() registered them.
            population = ovstage.population
            fallbacks = population.Selector(
                prim_predicate=population.PrimPredicate.all(),
                property_predicate=population.PropertyPredicate.declared_by_schema("NewtonSceneAPI", "PhysxSceneAPI"),
            )
            population.open_usd_from_string_with_desc(
                stage, stage_text, ordinal=1, time=0.0, descs=population.Desc(selectors=(fallbacks,))
            )
            stage.advance_write_floor(1).wait()
            with ovstage.PathDictionary(stage) as paths:
                attributes = [
                    paths.intern_token("newton:timeStepsPerSecond"),
                    paths.intern_token("physxScene:timeStepsPerSecond"),
                ]
                with paths.create_path_list_from_strings(["/Scene"]) as prims:
                    with stage.query_from_path_list(prims) as query:
                        assert query.result().total_prim_count == 1
                        with stage.read_attributes(query, attributes, ovstage.OrdinalRange.latest(1)) as read:
                            read.wait()
                            values_by_attribute = {}
                            for group in read.groups():
                                with group:
                                    for column in group.columns:
                                        assert column.tensor_count == 1
                                        values_by_attribute[column.attribute] = np.array(column.array(0), copy=True)

                            assert set(values_by_attribute) == set(attributes)
                            np.testing.assert_array_equal(
                                values_by_attribute[attributes[0]], np.array([1000], dtype=np.int32)
                            )
                            np.testing.assert_array_equal(
                                values_by_attribute[attributes[1]], np.array([60], dtype=np.uint32)
                            )

        assert not any(name == "pxr" or name.startswith("pxr.") for name in sys.modules)
        """)
