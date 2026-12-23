# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Camera lifecycle and client poses share native write admission and publication."""

from __future__ import annotations

from collections.abc import Callable, Sequence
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

STAGE = SIMULATION_STAGE_HEADER + """def Camera "Free" {}
def Camera "Scene" {}
def RenderProduct "Product" {
    rel camera = </Free>
}
"""


def read_pose(world: World) -> dict[str, Any]:
    """Read the published spectator pose through the native data interface."""
    return {
        name: np.asarray(world.published.read(["/Free"], name)).reshape(-1)
        for name in ("omni:xform", "focusDistance", "omni:resetXformStack")
    }


@pytest.mark.parametrize("lifecycle", ["unbind", "restore"])
def test_lifecycle_and_navigation_publish_in_order_without_failing_simulation(lifecycle: str) -> None:
    """Queue restoration and navigation together and retain the published pose across a rebuild."""
    with closing(World.open(STAGE, scene="camera.usda", rate=RationalRate(60))) as world:
        host = SimpleNamespace(reading=lambda: nullcontext(world), progress=SimpleNamespace(generation=1))
        rig = CameraRig(host, StageAccess(host), product="/Product", free_camera="/Free")
        rig.restore(world)
        world.step_frame()
        world.set_running(True)
        if lifecycle == "unbind":
            rig.apply({"bind": "/Scene"})
            world.step_frame()
            rig.apply({"bind": None})
        else:
            rig.restore(world)
        restored = read_pose(world)
        pose = OrbitCamera((2, 3, 4), 7, 25, 35)
        batch = (
            ExternalWrite(("/Free",), "omni:xform", np.asarray(pose.matrix()).reshape(1, 16), "matrix4d"),
            ExternalWrite(("/Free",), "focusDistance", np.asarray([pose.distance], dtype=np.float32), "float"),
            ExternalWrite(("/Free",), "omni:resetXformStack", np.asarray([True]), "bool"),
        )

        def prepare(view: Any, writes: Sequence[ExternalWrite]) -> Callable[[], None]:
            validate_writes(view, writes)
            retain_pose = rig.prepare_data_pose(writes)

            def publish() -> None:
                for write in writes:
                    view.write(list(write.paths), write.attribute, write.values)
                retain_pose()

            return publish

        # Both requests are pending before either participant gets its next activation.
        navigation = world.external_client.write(batch, prepare=prepare)
        world.step_frame()
        assert world.simulation.inspect_timing().failure is None
        assert not navigation.done(), "The overlapping navigation must wait for a later activation"
        assert read_pose(world)["omni:xform"] == pytest.approx(restored["omni:xform"])
        world.step_frame()
        navigation.result(timeout=1)
        assert world.simulation.inspect_timing().failure is None
        published = read_pose(world)
        assert published["omni:xform"] == pytest.approx(pose.matrix())
        assert published["focusDistance"] == pytest.approx([pose.distance])
        assert published["omni:resetXformStack"].tolist() == [True]
        assert world.sim_time_ns > 0

    # A same-scene replacement starts from USD defaults, then restores the last published client pose.
    with closing(World.open(STAGE, scene="camera.usda", rate=RationalRate(60))) as rebuilt:
        rig.restore(rebuilt)
        rebuilt.step_frame()
        restored = read_pose(rebuilt)
        assert restored["omni:xform"] == pytest.approx(pose.matrix())
        assert restored["focusDistance"] == pytest.approx([pose.distance])
        assert restored["omni:resetXformStack"].tolist() == [True]
        assert rebuilt.simulation.inspect_timing().failure is None
