# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify Newton startup isolation and application-owned profiling configuration."""

from __future__ import annotations

import os
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest


def test_newton_runs_without_pxr_or_python_collector() -> None:
    """Import and step a populated Newton stage without USD Python bindings or the Python collector package."""
    script = textwrap.dedent('''
        import sys
        from contextlib import closing

        sys.modules["pxr"] = None
        sys.modules["ovperf_collector"] = None

        from isaacsim.physics_engines.newton import NewtonConfig, NewtonStage
        from isaacsim.physics_engines.runtime import setup

        setup()
        import ovnewton
        import ovstage

        scene = """#usda 1.0
        (
            metersPerUnit = 1
            upAxis = "Z"
        )
        def PhysicsScene "Scene" {}
        def Sphere "Body" (
            prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]
        ) {
            double radius = 0.1
            float physics:mass = 1
            double3 xformOp:translate = (0, 0, 2)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
        """

        class InterruptStep(Exception):
            pass

        for attempt in range(2):
            engine = NewtonStage(NewtonConfig(device="cpu"))
            try:
                with ovstage.Stage(f"newton-without-pxr-{attempt}") as stage, closing(engine):
                    ovstage.population.open_usd_from_string_with_desc(
                        stage, scene, ordinal=1, descs=ovnewton.population_desc(), time=0.0
                    )
                    stage.advance_write_floor(1).wait()
                    assert engine.initialize(stage)
                    assert engine.model.body_count == 1
                    assert str(engine.model.device) == "cpu"
                    assert engine.has_attached_stage()
                    assert engine.usd_stage is None
                    initial_height = engine.get_body_position("/Body")[2]
                    for step in range(10):
                        engine.simulate(0.01, step * 0.01)
                        assert not engine.last_step_failed
                    assert engine.step_count == 10
                    assert engine.get_body_position("/Body")[2] < initial_height - 0.01
                    if attempt == 0:
                        raise InterruptStep
            except InterruptStep:
                assert attempt == 0
            else:
                assert attempt == 1
            assert not engine.has_attached_stage()
            assert not engine.initialized
            assert engine.model is None

        assert sys.modules["pxr"] is None
        assert not any(name.startswith("pxr.") for name in sys.modules)
        assert sys.modules["ovperf_collector"] is None
        ''')
    _check_shutdown(script)


def test_repeated_newton_participant_shutdown() -> None:
    """Exercise manager registration and interpreter shutdown after two complete participant lifetimes."""
    # Windows stages a copy of the tests without the sibling documentation directory.
    module = Path(os.environ.get("ISAACSIM_TEST_MODULE_SOURCE_DIR", Path(__file__).resolve().parents[2]))
    snippet = module / "docs/snippets/participant.py"
    script = textwrap.dedent("""
        import runpy
        import sys

        for _ in range(2):
            runpy.run_path(sys.argv[1])
        """)
    _check_shutdown(script, str(snippet))


def _check_shutdown(script: str, *arguments: str, timeout: int = 600) -> None:
    """Require clean process termination, including native binding teardown."""
    result = subprocess.run(
        [sys.executable, "-c", script, *arguments], capture_output=True, text=True, check=False, timeout=timeout
    )
    assert result.returncode == 0, f"Child process failed.\nstdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    assert "nanobind: leaked" not in result.stderr, result.stderr


def test_tensor_registration_is_released_before_interpreter_shutdown() -> None:
    """Importing the tensor adapters leaves no Python callback in the native registry at interpreter exit.

    The registry holds nanobind references to the Python view factories. Without the ``atexit`` unregister, the
    interpreter finalizes with those references alive and nanobind reports leaked functions on stderr.
    """
    _check_shutdown("import isaacsim.physics_engines.newton.impl.tensors", timeout=300)


def test_step_profiling_respects_startup_modes_and_runtime_filters() -> None:
    """Exercise the production step with disabled, trace-only, and dual-mode startup policies."""
    pytest.importorskip("ovperf_collector", reason="requires the optional profiling collector")
    script = textwrap.dedent("""
        import sys
        import ovperf_collector as ovpc

        modes = ovpc.InstrumentationMode
        startup = int(sys.argv[1])
        ovpc.configure(modes=startup)
        from isaacsim.physics_engines.newton import NewtonStage

        engine = NewtonStage()
        assert hasattr(engine.step, "__wrapped__") == bool(startup)
        assert ovpc.init(component="newton-profiling-test", gpu=False, nvtx=True, metrics={"*": False}) == 0
        assert ovpc.start_collection() == 0
        expected = 0
        try:
            choices = [(False, True), (True, False), (True, True), (False, False), (True, False)]
            for steps, (record, nvtx) in enumerate(choices, 1):
                assert ovpc.set_category_filter(modes.RECORD, include=None if record else []) == 0
                assert ovpc.set_category_filter(modes.NVTX, include=None if nvtx else []) == 0
                engine.step(0.01)
                assert engine.step_count == steps
                expected += int(record and bool(startup & modes.RECORD))
                values = next((s["v"] for s in ovpc.run()["series"]
                               if s["name"] == "scope.NewtonStage.step.duration_ms"), [])
                assert len(values) == expected, (startup, record, nvtx, values)
                assert all(value >= 0 for value in values)
        finally:
            engine.close()
            ovpc.stop_collection()
            ovpc.shutdown()
        """)
    for startup in (0, 4, 6):
        result = subprocess.run(
            [sys.executable, "-c", script, str(startup)], capture_output=True, text=True, check=False
        )
        assert result.returncode == 0, f"Startup modes {startup} failed.\n{result.stdout}\n{result.stderr}"
