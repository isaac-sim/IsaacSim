# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Spectator world poses and transform-stack restoration on the native simulation."""

from __future__ import annotations

from contextlib import closing, nullcontext
from types import SimpleNamespace
from typing import Any

import isaacsim.context.usd  # noqa: F401 - a declared dependency; a broken install fails the suite
import numpy as np
import pytest
from isaacsim.application.host.impl.camera import CameraRig
from isaacsim.application.host.impl.external_client import ExternalWrite, validate_writes
from isaacsim.application.host.impl.stage_access import StageAccess
from isaacsim.application.host.impl.world import World
from isaacsim.simulation import RationalRate
from isaacsim.viewports.authoring import OrbitCamera
from isaacsim_test import SIMULATION_STAGE_HEADER

FREE = "/Rig/Free"
STAGE = SIMULATION_STAGE_HEADER + """def Xform "Rig" {
    double3 xformOp:translate = (10, 20, 30)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Camera "Free" {}
}
def Camera "Scene" {}
def RenderProduct "Product" {
    rel camera = </Rig/Free>
}
"""


def make_rig(world: World) -> CameraRig:
    """Create a rig backed by the world's native stage."""
    host = SimpleNamespace(reading=lambda: nullcontext(world), progress=SimpleNamespace(generation=1))
    return CameraRig(host, StageAccess(host), product="/Product", free_camera=FREE)


def record_publications(monkeypatch: pytest.MonkeyPatch, world: World) -> list[tuple[str, np.ndarray]]:
    """Observe columns actually staged by a prepared external_client activation."""
    published: list[tuple[str, np.ndarray]] = []
    submit = world.external_client.write

    def tracked_write(writes: Any, *, prepare: Any, **options: Any) -> Any:
        def tracked_prepare(view: Any, batch: Any) -> Any:
            def write(paths: list[str], attribute: str, values: Any) -> None:
                view.write(paths, attribute, values)
                published.append((attribute, np.asarray(values).copy()))

            return prepare(SimpleNamespace(read=view.read, write=write), batch)

        return submit(writes, prepare=tracked_prepare, **options)

    monkeypatch.setattr(world.external_client, "write", tracked_write)
    return published


def assert_published_pose(world: World, pose: OrbitCamera) -> None:
    """Require matching world/local poses, retained distance, and a healthy simulation."""
    for attribute in ("omni:xform", "omni:fabric:worldMatrix"):
        actual = np.asarray(world.published.read([FREE], attribute)).reshape(-1)
        assert actual == pytest.approx(pose.matrix())
    assert np.asarray(world.published.read([FREE], "focusDistance")).reshape(-1) == pytest.approx([pose.distance])
    assert np.asarray(world.published.read([FREE], "omni:resetXformStack")).reshape(-1).tolist() == [True]
    assert world.simulation.inspect_timing().failure is None


def test_restore_only_writes_reset_flag_when_the_current_world_needs_it(monkeypatch: pytest.MonkeyPatch) -> None:
    """A repeated restore leaves an established reset stack alone; a replacement world restores it."""
    with closing(World.open(STAGE, scene="spectator.usda", rate=RationalRate(60))) as world:
        rig = make_rig(world)
        writes = record_publications(monkeypatch, world)
        rig.restore(world)
        world.step_frame()
        initial = np.asarray(world.published.read([FREE], "omni:xform")).reshape(-1)
        assert [name for name, _ in writes].count("omni:resetXformStack") == 1
        rig.restore(world)
        world.step_frame()
        assert [name for name, _ in writes].count("omni:resetXformStack") == 1
        assert [name for name, _ in writes].count("omni:xform") == 2
        assert np.asarray(world.published.read([FREE], "omni:xform")).reshape(-1) == pytest.approx(initial)
        assert world.simulation.inspect_timing().failure is None

    with closing(World.open(STAGE, scene="spectator.usda", rate=RationalRate(60))) as rebuilt:
        writes = record_publications(monkeypatch, rebuilt)
        rig.restore(rebuilt)
        rebuilt.step_frame()
        resets = [values for name, values in writes if name == "omni:resetXformStack"]
        assert len(resets) == 1 and resets[0].tolist() == [True]
        assert np.asarray(rebuilt.published.read([FREE], "omni:xform")).reshape(-1) == pytest.approx(initial)
        assert rebuilt.simulation.inspect_timing().failure is None


def test_bound_spectator_publication_retains_world_pose_under_a_translated_parent() -> None:
    """Publishing to an inactive spectator preserves its world pose through unbind and world replacement."""
    pose = OrbitCamera((2, 3, 4), 7, 25, 35)
    with closing(World.open(STAGE, scene="spectator.usda", rate=RationalRate(60))) as world:
        rig = make_rig(world)
        rig.restore(world)
        world.step_frame()
        rig.apply({"bind": "/Scene"})
        world.step_frame()
        batch = (
            ExternalWrite((FREE,), "omni:xform", np.asarray(pose.matrix()).reshape(1, 16), "matrix4d"),
            ExternalWrite((FREE,), "focusDistance", np.asarray([pose.distance], dtype=np.float32), "float"),
            ExternalWrite((FREE,), "omni:resetXformStack", np.asarray([True]), "bool"),
        )

        def prepare(view: Any, writes: Any) -> Any:
            validate_writes(view, writes)
            retain_pose = rig.prepare_data_pose(writes)

            def publish() -> None:
                for write in writes:
                    view.write(list(write.paths), write.attribute, write.values)
                retain_pose()

            return publish

        receipt = world.external_client.write(batch, prepare=prepare)
        world.step_frame()
        receipt.result(timeout=1)
        assert rig.bound_camera == "/Scene"
        assert_published_pose(world, pose)
        rig.apply({"bind": None})
        world.step_frame()
        assert rig.bound_camera == ""
        assert_published_pose(world, pose)

    with closing(World.open(STAGE, scene="spectator.usda", rate=RationalRate(60))) as rebuilt:
        rig.restore(rebuilt)
        rebuilt.step_frame()
        assert_published_pose(rebuilt, pose)
