# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Property inspection of live simulation state."""

from __future__ import annotations

import json
import math
import os
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import isaacsim.physics_engines.physx  # noqa: F401 - register physics schemas
import numpy as np
import pytest
from isaacsim.application.host import attach_inspection
from isaacsim.application.host.impl.inspection import PropertyInspection
from isaacsim.application.host.impl.world import NativeParticipant, World
from isaacsim.context.local import LocalContext
from isaacsim.physics.manager import make_physics
from isaacsim.simulation import RationalRate
from pxr import Gf

RESOURCE_ROOT = Path(os.environ.get("ISAACSIM_TEST_RESOURCE_ROOT", Path(__file__).resolve().parents[2]))
SCENE = RESOURCE_ROOT / "resources/tests/falling_cube.usda"


@pytest.mark.parametrize("paths", [["/World/Cube"], ["/World/Cube", "/World/Ground"]], ids=["body", "mixed"])
def test_inspection_samples_live_physics_at_reduced_rate_and_isolates_selections(paths: list[str]) -> None:
    """Verify live body inspection for single and mixed selections, including paused refreshes.

    Args:
        paths: Selected body and optional non-body prim.
    """
    world = World.open(
        SCENE.read_text(),
        scene=str(SCENE),
        rate=RationalRate(60),
        participants=lambda: [NativeParticipant("physics", make_physics(), 70, simulation=True)],
    )
    try:
        attach_inspection(world, wake=lambda: None)
        inspection = world.inspection
        worker = world.command_sources[-1]
        assert world.authoring is None and world.manipulation is None
        world.step_frame()
        starting_height = world.published.read(["/World/Cube"], "omni:fabric:worldMatrix").numpy().reshape(4, 4)[3, 2]
        assert inspection.request("client", paths, ["size"])["state"] == "pending"
        poses, stamps = [], set()
        for _ in range(30):
            world.step_simulation_frame()
            snapshot = inspection.request("client", paths, ["size"])
            assert snapshot["state"] != "error", snapshot
            if snapshot["state"] == "ready":
                poses.append(snapshot["objects"]["/World/Cube"]["pose"]["position"][2])
                stamps.add(snapshot["time_ns"])
        assert snapshot["state"] == "ready", snapshot
        assert set(snapshot["objects"]) == set(paths)
        assert poses[-1] < poses[0] - 0.5
        assert poses[-1] < starting_height - 0.5
        assert snapshot["objects"]["/World/Cube"]["transform"]["position"][2] == pytest.approx(poses[-1])
        # USD initial velocity remains zero while the inspector samples actual falling speed.
        assert snapshot["objects"]["/World/Cube"]["values"]["physics:velocity"][2] < -1
        assert 4 <= len(stamps) <= 6  # 10 Hz sampling during half a second of 60 Hz physics.
        snapshot["objects"]["/World/Cube"]["pose"]["position"][2] = 999
        assert inspection.request("client", paths, ["size"])["objects"]["/World/Cube"]["pose"]["position"][2] != 999
        world.set_running(False)
        paused_time = world.sim_time_ns
        before_refresh = inspection.request("client", paths, ["size"], refresh=True)
        for _ in range(7):
            world.step_frame()
        refreshed = inspection.request("client", paths, ["size"])
        assert refreshed["state"] == "ready", refreshed
        assert set(refreshed["objects"]) == set(paths)
        assert int(refreshed["time_ns"]) > int(before_refresh["time_ns"])
        physical_height = world.published.read(["/World/Cube"], "omni:fabric:worldMatrix").numpy().reshape(4, 4)[3, 2]
        assert refreshed["objects"]["/World/Cube"]["pose"]["position"][2] == pytest.approx(physical_height)
        # The first paused refresh catches up with physics after the last reduced-rate capture.
        inspection.request("client", paths, ["size"], refresh=True)
        for _ in range(7):
            world.step_frame()
        second_refresh = inspection.request("client", paths, ["size"])
        assert second_refresh["state"] == "ready", second_refresh
        assert int(second_refresh["time_ns"]) > int(refreshed["time_ns"])
        assert second_refresh["objects"] == refreshed["objects"]
        assert world.sim_time_ns == paused_time
        assert inspection.request("other", ["/World/Ground"], ["size"])["state"] == "pending"
        assert inspection.request("client", ["/World/Ground"], ["size"])["state"] == "pending"
        world.set_running(False)
        before = world.sim_time_ns
        for _ in range(7):
            world.step_frame()
        snapshot = inspection.request("client", ["/World/Ground"], ["size"])
        assert set(snapshot["objects"]) == {"/World/Ground"}
        assert world.sim_time_ns == before
        assert worker.failure is None
        assert inspection.request("client", [], []) == {"state": "idle"}
        with pytest.raises(ValueError):
            inspection.request("client", ["relative"], [])
    finally:
        world.close()


@pytest.mark.parametrize("body_paths", [None, ("/World/Cube",), ()], ids=["discover", "explicit", "disabled"])
def test_inspection_body_path_override_controls_live_physics_sampling(body_paths: tuple[str, ...] | None) -> None:
    """Verify body overrides control velocity sampling while all selections retain live poses.

    Args:
        body_paths: Body selection supplied to inspection setup.
    """
    world = World.open(
        SCENE.read_text(),
        scene=str(SCENE),
        rate=RationalRate(60),
        participants=lambda: [NativeParticipant("physics", make_physics(), 70, simulation=True)],
    )
    try:
        attach_inspection(world, wake=lambda: None, body_paths=body_paths)
        assert world.authoring is None and world.manipulation is None
        inspection = world.inspection
        world.step_frame()
        starting_height = world.published.read(["/World/Cube"], "omni:fabric:worldMatrix").numpy().reshape(4, 4)[3, 2]
        inspection.request("client", ["/World/Cube"], [])
        for _ in range(30):
            world.step_simulation_frame()
        snapshot = inspection.request("client", ["/World/Cube"], [])
        assert snapshot["state"] == "ready", snapshot
        inspected = snapshot["objects"]["/World/Cube"]
        physical_height = world.published.read(["/World/Cube"], "omni:fabric:worldMatrix").numpy().reshape(4, 4)[3, 2]
        assert physical_height < starting_height - 0.5
        assert inspected["pose"]["position"][2] < starting_height - 0.5
        if body_paths == ():
            assert "physics:velocity" not in inspected["values"]
            assert "physics:angularVelocity" not in inspected["values"]
        else:
            assert inspected["values"]["physics:velocity"][2] < -1
            assert inspected["values"]["physics:angularVelocity"] == pytest.approx([0.0, 0.0, 0.0])
        # Refresh while paused so the reduced-rate snapshot catches up to the final physics pose.
        world.set_running(False)
        inspection.request("client", ["/World/Cube"], [], refresh=True)
        for _ in range(7):
            world.step_frame()
        refreshed = inspection.request("client", ["/World/Cube"], [])
        assert refreshed["state"] == "ready", refreshed
        assert refreshed["objects"]["/World/Cube"]["pose"]["position"][2] == pytest.approx(physical_height)
    finally:
        world.close()


def test_inspection_batches_columns_and_serializes_numpy_scalars(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify inspection batches columns and serializes numpy scalars.

    Args:
        monkeypatch: Fixture for temporary environment and module overrides.
    """
    monkeypatch.setattr("isaacsim.application.host.impl.inspection.world_matrix", lambda *args: np.eye(4))
    worker = SimpleNamespace(add_reader=lambda *args: None, submit=lambda *args: Future())
    inspection = PropertyInspection(worker, set(), Mock(spec=LocalContext), clock=lambda: 0)
    paths = [f"/object_{index}" for index in range(32)]
    names = ["size", "doubleSided"]
    inspection.request("one", paths, names)
    inspection.request("two", paths[::-1], names[::-1])
    reads = []

    def read(objects: Any, name: str) -> Any:
        """Provide read for the test.

        Args:
            objects: Test fixture or input value.
            name: Renderer or output name.

        Returns:
            Value supplied by the test helper.
        """
        reads.append((objects, name))
        return np.ones(len(objects), dtype=bool if name == "doubleSided" else float)

    assert inspection.capture(SimpleNamespace(read=read, current_time=100)) == {"selections": 1}
    for name in names:
        assert sum(attribute == name for _, attribute in reads) == 1
    snapshot = inspection.request("one", paths, names)
    assert snapshot["state"] == "ready", snapshot
    assert snapshot["objects"][paths[0]]["values"]["doubleSided"] is True
    json.dumps(snapshot, allow_nan=False)


@pytest.mark.parametrize("reset", [False, True])
def test_inspection_preserves_raw_world_transform(monkeypatch: pytest.MonkeyPatch, reset: bool) -> None:
    """Expose the raw world matrix alongside readable transform components.

    Args:
        monkeypatch: Fixture for capture matrix substitution.
        reset: Whether the selected child ignores its parent's transform.
    """
    parent = Gf.Transform()
    parent.SetTranslation(Gf.Vec3d(10, 20, 30))
    parent.SetRotation(Gf.Rotation(Gf.Vec3d.ZAxis(), 60))
    parent.SetScale(Gf.Vec3d(2, 2, 2))
    local = Gf.Transform()
    local.SetTranslation(Gf.Vec3d(1, 2, 3))
    local.SetRotation(Gf.Rotation(Gf.Vec3d.YAxis(), 35))
    local.SetScale(Gf.Vec3d(3, 4, 5))
    matrices = {
        "/Parent": np.asarray(parent.GetMatrix()),
        "/Parent/Body": np.asarray(local.GetMatrix() if reset else local.GetMatrix() * parent.GetMatrix()),
    }
    monkeypatch.setattr(
        "isaacsim.application.host.impl.inspection.world_matrix", lambda view, path, bodies: matrices[path]
    )
    worker = SimpleNamespace(add_reader=lambda *args: None, submit=lambda *args: Future())
    inspection = PropertyInspection(worker, set(), Mock(spec=LocalContext), clock=lambda: 0)
    inspection.request("client", ["/Parent/Body"], [])
    view = SimpleNamespace(
        current_time=1,
        read=lambda paths, name: [["!resetXformStack!"] if reset else []] if name == "xformOpOrder" else ["Cube"],
    )
    inspection.capture(view)
    snapshot = inspection.request("client", ["/Parent/Body"], [])
    assert snapshot["state"] == "ready", snapshot
    transform = snapshot["objects"]["/Parent/Body"]["transform"]
    expected = matrices["/Parent/Body"]
    assert transform["matrix"] == pytest.approx(expected.reshape(-1).tolist())
    assert transform["position"] == pytest.approx(expected[3, :3])
    if reset:
        assert transform["rotation"] == pytest.approx([0, 35, 0])
        assert transform["scale"] == pytest.approx([3, 4, 5])
    else:
        assert transform["scale"] == pytest.approx([6, 8, 10])


def test_failed_selection_does_not_block_other_inspectors_or_retry(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify failed selection does not block other inspectors or retry.

    Args:
        monkeypatch: Fixture for temporary environment and module overrides.
    """
    wakes = []
    worker = SimpleNamespace(add_reader=lambda *args: None, submit=lambda *args: wakes.append(args) or Future())
    inspection = PropertyInspection(worker, set(), Mock(spec=LocalContext), clock=lambda: 0)
    inspection.request("bad", ["/bad"], [])
    inspection.request("good", ["/good"], [])

    def sample(view: Any, demand: Any) -> Any:
        """Provide sample for the test.

        Args:
            view: Simulation view or viewport being inspected.
            demand: Current property inspection demand.

        Returns:
            Value supplied by the test helper.
        """
        if demand.paths == ["/bad"]:
            raise TypeError("Unsupported adapter value")
        return {"state": "ready", "time_ns": "1", "objects": {}}

    monkeypatch.setattr(inspection, "_capture_selection", sample)
    assert inspection.capture(None) == {"selections": 2}
    assert inspection.request("good", ["/good"], [])["state"] == "ready"
    assert inspection.request("bad", ["/bad"], [], refresh=True)["state"] == "error"
    assert len(wakes) == 3


def _inspection(bodies: set[str] | None = None) -> PropertyInspection:
    """Build an inspection around a worker that only records wakes, with an identity world matrix."""
    worker = SimpleNamespace(add_reader=lambda *args: None, submit=lambda *args: Future())
    return PropertyInspection(worker, bodies or set(), Mock(spec=LocalContext), clock=lambda: 0)


def _sample(inspection: PropertyInspection, view: Any, paths: list[str], names: list[str]) -> dict[str, Any]:
    """Request a selection, capture it once on ``view`` and return the published snapshot."""
    inspection.request("client", paths, names)
    inspection.capture(view)
    return inspection.request("client", paths, names)


class _View:
    """Orchestration view answering reads from a table; missing keys raise ``KeyError``."""

    current_time = 7

    def __init__(self, table: dict[str, Any]) -> None:
        self.table = table

    def read(self, paths: list[str], name: str) -> Any:
        """Return the tabulated column, or the prim type of every path."""
        if name == "usd-prim-type":
            return [self.table.get("types", {})[path] for path in paths]
        return self.table[name]


@pytest.mark.parametrize(
    "names",
    ["size", ["size"] * 257, [""], [3], ["x" * 257]],
    ids=["not-a-list", "too-many", "empty-name", "non-string", "long-name"],
)
def test_inspection_rejects_malformed_attribute_names(names: Any) -> None:
    """Attribute name lists that are unbounded or malformed are refused before any demand is registered."""
    inspection = _inspection()
    with pytest.raises(ValueError, match="attribute names"):
        inspection.request("client", ["/World/Cube"], names)
    assert inspection.request("client", [], []) == {"state": "idle"}


def test_inspection_serializes_tensor_columns_and_nonfinite_values(monkeypatch: pytest.MonkeyPatch) -> None:
    """Tensor, scalar, vector, long, relationship and non-finite samples become JSON-safe values."""
    monkeypatch.setattr("isaacsim.application.host.impl.inspection.world_matrix", lambda *args: np.eye(4))
    paths = ["/a", "/b"]
    view = _View(
        {
            "types": {"/a": "Cube", "/b": "Cube"},
            "size": SimpleNamespace(numpy=lambda: np.array([1.5, np.nan])),
            "extent": np.array([[0.0, np.inf, 1.0], [0.0, 0.0, -np.inf]]),
            "points": np.zeros((2, 20)),
            "camera": [["/World/Camera"], []],
            "count": [np.asarray(3), np.asarray(4)],
        }
    )
    snapshot = _sample(_inspection(), view, paths, ["size", "extent", "points", "camera", "count"])
    assert snapshot["state"] == "ready", snapshot
    first, second = (snapshot["objects"][path]["values"] for path in paths)
    assert (first["size"], second["size"]) == (1.5, "nan")
    assert first["extent"] == [0.0, "inf", 1.0] and second["extent"] == [0.0, 0.0, "-inf"]
    assert first["points"] == {"elided": True, "length": 20, "head": [0.0] * 16}
    assert (first["camera"], second["camera"]) == ("/World/Camera", "")
    assert (first["count"], second["count"]) == (3, 4)
    assert snapshot["time_ns"] == "7"
    json.dumps(snapshot, allow_nan=False)


def test_inspection_falls_back_to_per_object_reads_when_a_column_fails(monkeypatch: pytest.MonkeyPatch) -> None:
    """A column that cannot be read in bulk keeps the objects that can still supply it."""
    monkeypatch.setattr("isaacsim.application.host.impl.inspection.world_matrix", lambda *args: np.eye(4))

    def read_one(view: Any, path: str, name: str) -> Any:
        """Supply the value of one object, failing for the prim without it."""
        if path == "/missing":
            raise KeyError(path)
        return np.asarray(2.0)

    monkeypatch.setattr("isaacsim.application.host.impl.inspection.read_capture_value", read_one)
    view = _View({"types": {"/a": "Cube", "/missing": "Cube"}})  # the bulk read of "size" raises KeyError
    snapshot = _sample(_inspection(), view, ["/a", "/missing"], ["size"])
    assert snapshot["state"] == "ready", snapshot
    assert snapshot["objects"]["/a"]["values"] == {"size": 2.0}
    assert snapshot["objects"]["/missing"]["values"] == {}


def test_inspection_reports_live_body_velocity_in_degrees_and_reuses_entities(monkeypatch: pytest.MonkeyPatch) -> None:
    """Rigid bodies report engine velocities, angular in degrees per second, from one cached entity per path."""
    monkeypatch.setattr("isaacsim.application.host.impl.inspection.world_matrix", lambda *args: np.eye(4))
    created: list[list[str]] = []
    failing = {"value": False}

    class FakeBody:
        """Rigid body view returning fixed tensors, or failing when told to."""

        def __init__(self, context: Any, paths: list[str]) -> None:
            created.append(list(paths))

        def get_velocities(self) -> tuple[Any, Any]:
            """Return linear and angular velocity tensors."""
            if failing["value"]:
                raise RuntimeError("physics is not ready")
            return (
                SimpleNamespace(numpy=lambda: np.array([[0.0, 0.0, -3.0]])),
                SimpleNamespace(numpy=lambda: np.array([[0.0, 0.0, math.pi]])),
            )

    monkeypatch.setattr("isaacsim.client.prims.physics.RigidBody", FakeBody)
    inspection = _inspection({"/body"})
    view = _View({"types": {"/body": "Cube", "/other": "Cube"}})
    values = _sample(inspection, view, ["/body"], [])["objects"]["/body"]["values"]
    assert values["physics:velocity"] == [0.0, 0.0, -3.0]
    assert values["physics:angularVelocity"] == pytest.approx([0.0, 0.0, 180.0])
    assert _sample(inspection, view, ["/body"], [])["state"] == "ready"
    assert created == [["/body"]]
    # Deselecting the body drops its entity, so a later selection builds a new one.
    _sample(inspection, view, ["/other"], [])
    _sample(inspection, view, ["/body"], [])
    assert created == [["/body"], ["/body"]]
    failing["value"] = True
    values = _sample(inspection, view, ["/body"], [])["objects"]["/body"]["values"]
    assert values["physics:velocity"] is None and values["physics:angularVelocity"] is None


def test_inspection_reports_no_pose_for_prims_that_do_not_exist(monkeypatch: pytest.MonkeyPatch) -> None:
    """A path whose type cannot be read has neither a pose nor a transform, and does not fail the selection."""
    monkeypatch.setattr("isaacsim.application.host.impl.inspection.world_matrix", lambda *args: np.eye(4))
    view = _View({"types": {"/here": "Cube"}})
    snapshot = _sample(_inspection(), view, ["/here", "/gone"], [])
    assert snapshot["state"] == "ready", snapshot
    assert snapshot["objects"]["/here"]["pose"] is not None
    assert snapshot["objects"]["/gone"]["pose"] is None and snapshot["objects"]["/gone"]["transform"] is None
    # Hosts without an inspection participant read the same pose directly.
    from isaacsim.application.host import PropertyInspection

    assert PropertyInspection.read_pose(view, "/gone") == (None, None)
    pose, transform = PropertyInspection.read_pose(view, "/here")
    assert pose["position"] == [0.0, 0.0, 0.0] and transform["scale"] == pytest.approx([1.0, 1.0, 1.0])


def test_inspection_decodes_interned_text(tmp_path: Path) -> None:
    """Live string values match world-state reads instead of showing OVStage's interned identifiers.

    Identifiers resolve in the runtime stage, so runtime updates read as current text, and long text arrays keep the
    bounded array summary.

    Args:
        tmp_path: Temporary scene directory.
    """
    from isaacsim.viewports.authoring import AuthoringSession

    scene = tmp_path / "strings.usda"
    scene.write_text(
        SCENE.read_text().replace(
            "double size = 1\n",
            'double size = 1\n        custom string label = "hello"\n        custom string[] labels = ["a", "b"]\n'
            '        custom string animated.timeSamples = {0: "start", 10: "later"}\n'
            "        custom uint64 count = 7\n"
            f"        custom string[] many = {json.dumps([str(index) for index in range(20)])}\n",
            1,
        )
    )
    authoring = AuthoringSession(str(scene))
    world = World.open(
        authoring.compose(scene.read_text()),
        scene=str(scene),
        rate=RationalRate(60),
        participants=lambda: [NativeParticipant("physics", make_physics(), 70, simulation=True)],
    )
    try:
        attach_inspection(world, wake=lambda: None)
        # Editing attaches after inspection; inspection still finds the session.
        world.authoring = authoring
        names = ["label", "labels", "animated", "count", "size", "many"]
        world.step_frame()
        inspection = world.inspection

        def sample() -> dict[str, Any]:
            """Inspect the prim until a capture is ready.

            Returns:
                The prim's captured values.
            """
            inspection.request("client", ["/World/Ground"], names)
            for _ in range(30):
                world.step_simulation_frame()
            snapshot = inspection.request("client", ["/World/Ground"], names)
            assert snapshot["state"] == "ready", snapshot
            json.dumps(snapshot, allow_nan=False)
            return snapshot["objects"]["/World/Ground"]["values"]

        assert sample() == {
            "label": "hello",
            "labels": ["a", "b"],
            "animated": "start",
            "count": 7,
            "size": 1.0,
            "many": {"elided": True, "length": 20, "head": [str(index) for index in range(16)]},
        }
        # A runtime-only update, which the authored stage does not have, reads as the runtime's text.
        world.local_context.write(["/World/Ground"], "label", np.array([intern(world, "updated")], np.uint64))
        assert sample()["label"] == "updated"
    finally:
        world.close()


def intern(world: World, text: str) -> int:
    """Intern text in a world's runtime stage, as OVStage population does for string values.

    Args:
        world: Open world.
        text: Text to intern.

    Returns:
        The identifier the runtime stores for the text.
    """
    import ovstage
    from isaacsim.usd.ovstage import borrow_stage

    with borrow_stage(world.local_context.stage_pointer) as stage, ovstage.PathDictionary(stage) as paths:
        return paths.intern_token(text).raw_id
