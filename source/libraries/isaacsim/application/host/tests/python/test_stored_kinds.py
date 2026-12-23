# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Packed kinds: the server's arm, the kind a read reports and the kind a write requires, in each run state."""

from __future__ import annotations

import re
import time
from collections.abc import Callable
from pathlib import Path

import isaacsim.physics_engines.physx  # noqa: F401 - register physics schemas before the stage populates
import pytest
from fakes import call, session
from isaacsim.application.host.impl.service import AppHost
from isaacsim.application.host.impl.world import NativeParticipant, World
from isaacsim.simulation import RationalRate
from isaacsim.viewports.authoring import AuthoringSession
from test_velocity_edit import body_scene
from test_worldstate import read_body, resource
from test_worldstate_served import set_run_state

KINDS = """    def Xform "Kinds"
    {
        custom double size = 2
        custom float[] arr3 = [1, 2, 3]
        custom float[] one = [5]
        custom float[] none = []
        custom float3 v3 = (1, 2, 3)
        custom int[] ints = [1, 2]
        custom bool flag = 1
        custom matrix4d m = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))
        custom token tok = "box"
        custom asset file = @a.usd@
        custom string label = "abc"
        custom token axis = "Y"
    }
"""

# Each row: prim, attribute, then the raw arm, the read's kind and the writer's kind, each without and with
# authoring. "omitted" is a value the read leaves out; "not editable" a value no write may replace, as the authoring
# session refuses array edits; "no prim" the stage root, which no write addresses. Without authoring, a string is
# an interned identifier: the timed read serves each prim's as one ``uint64``, while the latest arm is an array.
ARRAY = ("float_array", "float_array", "not editable")
VELOCITY = ("/World/Cube", "physics:velocity", ("float3", "omitted", "float3"), ("float3", "omitted", "float3"))
ROWS = [
    ("/World/Kinds", "size", ("double",) * 3, ("double",) * 3),
    ("/World/Kinds", "arr3", ("float_array",) * 3, ARRAY),
    ("/World/Kinds", "one", ("float_array",) * 3, ARRAY),
    ("/World/Kinds", "none", ("float_array",) * 3, ARRAY),
    ("/World/Kinds", "v3", ("float3",) * 3, ("float3",) * 3),
    ("/World/Kinds", "ints", ("int_array",) * 3, ("int_array", "int_array", "not editable")),
    # A name the property pane probes, so it has a metadata row without authoring too; its text alone says string.
    ("/World/Kinds", "axis", ("token",) * 3, ("token",) * 3),
    ("/World/Kinds", "flag", ("bool",) * 3, ("bool",) * 3),
    ("/World/Kinds", "m", ("matrix4d",) * 3, ("matrix4d",) * 3),
    ("/World/Kinds", "tok", ("token",) * 3, ("token",) * 3),
    ("/World/Kinds", "file", ("asset",) * 3, ("asset",) * 3),
    VELOCITY,
    (
        "/World/Kinds",
        "label",
        ("uint64_array", "uint64", "uint64_array"),
        ("uint64_array", "string", "not editable"),
    ),
    ("/", "usd-metadata:upAxis", ("token", "token", "no prim"), ("token", "token", "no prim")),
]


def _read_kind(host: AppHost, at: int, path: str, name: str) -> str:
    status, body = call(host, "POST", resource(host) + ":read", read_body(at, [name], [path]))
    assert status == 200, body
    kinds = [next(iter(result["columns"][1])) for result in body["result_sets"] if name in result["attributes"]]
    assert len(kinds) <= 1, kinds
    return kinds[0].removeprefix("packed_") if kinds else "omitted"


def _write_kind(host: AppHost, actor: str, path: str, name: str) -> str:
    # No row stores an int2, so the writer answers with the kind it requires, before it checks the value.
    update = {"keys": {"packed_string": {"values": [path]}}, "attributes": [name]}
    update["columns"] = [{"packed_int2": {"values": [[0, 0]]}}]
    status, body = call(host, "POST", resource(host) + f":write?session={actor}", {"write": [{"update": update}]})
    assert status == 400, body
    if "absolute prim paths" in body["message"]:
        return "no prim"
    required = re.search(r"requires packed_(\w+)", body["message"])
    assert required or "is not editable" in body["message"], body
    return required[1] if required else "not editable"


@pytest.mark.parametrize("authored", [False, True])
@pytest.mark.parametrize("mode", ["stopped", "paused", "playing"])
def test_reads_and_writes_use_the_stored_kind(tmp_path: Path, mode: str, authored: bool) -> None:
    """Each row's arm, read kind and writer kind, with and without authoring, stopped, paused and playing.

    Args:
        tmp_path: Temporary scene directory.
        mode: Run state of the host.
        authored: Whether the world has an authoring session.
    """
    from isaacsim.physics.manager import make_physics

    scene = body_scene(tmp_path)
    scene.write_text(scene.read_text().replace('    def Xform "Other"', KINDS + '    def Xform "Other"'))
    authoring = AuthoringSession(str(scene)) if authored else None

    def open_world(scene: str, wake: Callable[[], None]) -> World:
        text = Path(scene).read_text()
        world = World.open(
            authoring.compose(text) if authoring else text,
            scene=scene,
            rate=RationalRate(60),
            on_capture_submit=wake,
            participants=lambda: [NativeParticipant("physics", make_physics(), 70, simulation=True)],
        )
        if authoring:
            world.authoring = authoring
            world.authoring_revision = authoring.revision
        return world

    with AppHost(open_world=open_world, scene=str(scene)) as host:
        set_run_state(host, mode)
        deadline = time.monotonic() + 10
        while mode != "stopped" and host.simulation.progress.sim_time_ns == 0 and time.monotonic() < deadline:
            time.sleep(0.01)
        actor = session(host)
        observed, expected, described = [], [], []
        for path, name, plain, with_authoring in ROWS:
            with host.simulation.data_access() as world:
                reads = world._reads  # noqa: SLF001
                arms = reads.listener.arms(reads.simulation_id, [path], [name], time.time_ns() + 2_000_000_000)
                rows = host.stage.prim_metadata(world, [path])["attributes"]
            writer = _write_kind(host, actor, path, name)
            # Each metadata row names the kind a write must carry; without authoring, only schema attributes have
            # rows, such as the omitted velocity.
            kinds = {row["name"]: row["kind"] for row in rows}
            if name in kinds and writer not in ("not editable", "no prim"):
                assert kinds[name] == f"packed_{writer}", (path, name, kinds[name])
            described.append(name in kinds)
            at = call(host, "POST", resource(host) + ":read-simulation-time", {})[1]["simulation_time_ns"]
            arm = arms[path, name].removeprefix("packed_")
            observed.append((path, name, arm, _read_kind(host, at, path, name), writer))
            expected.append((path, name, *(with_authoring if authored else plain)))
        assert observed == expected
        assert {"axis", "physics:velocity"} <= {row[1] for row, has in zip(ROWS, described, strict=True) if has}
