# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Late navigation refusals over real HTTP leave the shared native simulation usable."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import pytest
from fakes import STAGE, call, opener, session
from isaacsim.application.host.impl.service import AppHost
from isaacsim.application.host.impl.viewports import ViewportSpec
from isaacsim.viewports.authoring import OrbitCamera
from test_worldstate import read_body, resource, simulation_route
from test_worldstate_write import update


def pose_request(path: str, pose: OrbitCamera) -> dict:
    """Build a scene-local matrix write or a complete spectator world-pose write."""
    attributes = ["omni:xform"]
    columns = [{"packed_matrix4d": {"values": [list(pose.matrix())]}}]
    if path == "/Free":
        attributes.extend(["focusDistance", "omni:resetXformStack"])
        columns.extend([{"packed_float": {"values": [pose.distance]}}, {"packed_bool": {"values": [True]}}])
    return update([path], attributes, columns)


@pytest.mark.parametrize("mode", ["playing", "paused"])
@pytest.mark.parametrize(
    "path,race,status,code",
    [
        ("/Scene", "unbind-before-publish", 412, "PRECONDITION_FAILED"),
        ("/Scene", "unbind-before-write", 412, "PRECONDITION_FAILED"),
        ("/Scene", "disconnect", 401, "UNAUTHENTICATED"),
        ("/Free", "disconnect", 401, "UNAUTHENTICATED"),
    ],
)
def test_late_navigation_refusal_preserves_pose_and_shared_simulation(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mode: str, path: str, race: str, status: int, code: str
) -> None:
    """Reject stale navigation before mutation and keep other clients and later writes working."""
    scene = tmp_path / "navigation-races.usda"
    scene.write_text(STAGE + '\ndef Camera "Free" {}\ndef Camera "Scene" {}\n')
    with AppHost(
        open_world=opener,
        scene=str(scene),
        viewports=[ViewportSpec(index=0, product="/Render/Product", camera="/Free")],
    ) as host:
        actor, other = session(host), session(host, "observer")
        owner = host.sessions.get(actor)
        owner.view_indices = (0,)
        host.viewports.assign_view(0, actor)
        host.viewports.set_demand(0, "test", True, owner=actor)
        if path == "/Scene":
            assert call(host, "POST", f"/viewport?session={actor}&view=0", {"camera": path})[0] == 200
        assert call(host, "POST", simulation_route(host) + f":resume?session={actor}", {})[0] == 204
        if mode == "paused":
            assert call(host, "POST", simulation_route(host) + f":pause?session={actor}", {})[0] == 204
        context = "&camera_view=0" if path == "/Scene" else ""
        route = resource(host) + f":write?session={actor}{context}"
        initial = OrbitCamera((1, 2, 3), 12, 15, 20)
        pending = OrbitCamera((4, 5, 6), 8, 25, 30)
        assert call(host, "POST", route, pose_request(path, initial)) == (200, {})
        rig = host.viewports.navigation_camera(actor, 0)
        assert rig is not None
        with host.simulation.data_access() as world:
            before = np.asarray(world.published.read([path], "omni:xform")).reshape(-1).copy()
            submit = world.external_client.write

        injected = 0
        if race == "unbind-before-write":
            prepare_pose = rig.prepare_scene_pose

            def prepare_unbinding_pose(view: Any, write: Any) -> Any:
                publish_pose = prepare_pose(view, write)

                def publish() -> None:
                    nonlocal injected
                    injected += 1
                    # The route has authorized publication, but the rig has not locked its binding yet.
                    rig.apply({"bind": None})
                    publish_pose()

                return publish

            monkeypatch.setattr(rig, "prepare_scene_pose", prepare_unbinding_pose)
        else:
            intercepted = False

            def submit_with_race(writes: Any, *, prepare: Any = None, **kwargs: Any) -> Any:
                nonlocal intercepted
                if prepare is None or intercepted or any(write.paths != (path,) for write in writes):
                    return submit(writes, prepare=prepare, **kwargs)
                # Unbinding queues another prepared spectator write; only intercept this navigation request.
                intercepted = True

                def prepare_race(view: Any, batch: Any) -> Any:
                    publish = prepare(view, batch)

                    def publish_after_change() -> None:
                        nonlocal injected
                        injected += 1
                        if race == "disconnect":
                            owner.active = False
                        else:
                            rig.apply({"bind": None})
                        publish()

                    return publish_after_change

                return submit(writes, prepare=prepare_race, **kwargs)

            monkeypatch.setattr(world.external_client, "write", submit_with_race)

        actual, error = call(host, "POST", route, pose_request(path, pending))
        assert injected == 1
        assert (actual, error.get("code")) == (status, code), error
        assert host.simulation.status()["failure"] is None
        with host.simulation.data_access() as world:
            assert world.simulation.inspect_timing().failure is None
            assert np.asarray(world.published.read([path], "omni:xform")).reshape(-1) == pytest.approx(before)

        # An unrelated session retains data access after the failed navigation request.
        data_route = resource(host)
        at = call(host, "POST", data_route + f":read-simulation-time?session={other}", {})
        assert at[0] == 200, at
        read = call(
            host,
            "POST",
            data_route + f":read?session={other}",
            read_body(at[1]["simulation_time_ns"], ["size"]),
        )
        assert read[0] == 200, read
        assert read[1]["result_sets"][0]["columns"][1]["packed_double"]["values"] == [1.0]

        monkeypatch.undo()
        if race == "disconnect":
            actor = session(host)
            host.sessions.get(actor).view_indices = (0,)
            host.viewports.assign_view(0, actor)
        if path == "/Scene":
            assert call(host, "POST", f"/viewport?session={actor}&view=0", {"camera": path})[0] == 200
        route = resource(host) + f":write?session={actor}{context}"
        assert call(host, "POST", route, pose_request(path, pending)) == (200, {})
        assert host.simulation.status()["failure"] is None
        with host.simulation.data_access() as world:
            assert np.asarray(world.published.read([path], "omni:xform")).reshape(-1) == pytest.approx(pending.matrix())
