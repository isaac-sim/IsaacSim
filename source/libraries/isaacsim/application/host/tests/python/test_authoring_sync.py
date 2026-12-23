# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Stopped authoring refreshes bodies independently of live manipulation eligibility."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from isaacsim.application.host.impl.authoring_sync import AuthoringSync
from isaacsim.application.host.impl.editing_routes import EditingRoutes
from isaacsim.application.host.impl.manipulation import RigidBodyPoseBackend
from isaacsim.application.host.impl.transport import ServiceError
from isaacsim.viewports.authoring import AuthoringSession
from pxr import Usd, UsdGeom, UsdPhysics


def test_stopped_parent_edit_refreshes_excluded_bodies_and_preserves_camera_navigation(tmp_path: Path) -> None:
    """Verify stopped parent edit refreshes excluded bodies and preserves camera navigation.

    Args:
        tmp_path: Temporary directory for the test.
    """
    path = tmp_path / "bodies.usda"
    stage = Usd.Stage.CreateNew(str(path))
    parent = UsdGeom.Xform.Define(stage, "/Parent")
    parent.AddTranslateOp().Set((0, 0, 0))
    for name in ("Dynamic", "Kinematic", "Jointed", "Articulated", "Disabled"):
        cube = UsdGeom.Cube.Define(stage, f"/Parent/{name}")
        cube.AddTranslateOp().Set((1, 2, 3))
        api = UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
        if name == "Kinematic":
            api.CreateKinematicEnabledAttr(True)
        elif name == "Articulated":
            UsdPhysics.ArticulationRootAPI.Apply(cube.GetPrim())
        elif name == "Disabled":
            api.CreateRigidBodyEnabledAttr(False)
    joint = UsdPhysics.FixedJoint.Define(stage, "/Joint")
    joint.CreateBody1Rel().SetTargets(["/Parent/Jointed"])
    UsdGeom.Camera.Define(stage, "/Parent/Jointed/Camera")
    UsdPhysics.RigidBodyAPI.Apply(UsdGeom.Cube.Define(stage, "/Outside").GetPrim())
    stage.GetRootLayer().Save()
    session = AuthoringSession(str(path))
    sync = AuthoringSync(session.stage)
    backend = RigidBodyPoseBackend.from_stage(session.stage, SimpleNamespace())
    assert backend.paths == {"/Parent/Dynamic", "/Outside"}
    # Runtime camera piloting can differ from the authored local pose.
    piloted = np.eye(4).reshape(1, 16)
    piloted[0, 12] = 7
    writes = {}
    resets = {}

    class View:
        """Provide View for the test."""

        def read(self, paths: list[str], name: str) -> Any:
            """Provide read for the test.

            Args:
                paths: Test fixture or input value.
                name: Renderer or output name.

            Returns:
                Value supplied by the test helper.
            """
            if name == "omni:resetXformStack":
                return np.array([resets.get(path, False) for path in paths])
            assert paths == ["/Parent/Jointed/Camera"] and name == "omni:xform"
            return piloted

        def write(self, paths: list[str], name: str, values: Any) -> None:
            """Provide write for the test.

            Args:
                paths: Test fixture or input value.
                name: Renderer or output name.
                values: Test fixture or input value.
            """
            if name == "omni:resetXformStack":
                resets.update(zip(paths, np.asarray(values, dtype=bool).tolist(), strict=True))
            writes.setdefault(name, []).append((paths, np.asarray(values).copy()))

    view = View()
    gesture = {"path": "/Parent", "gesture": "parent", "sequence": 0, "action": "begin"}
    pose = session.transform("client", gesture)
    session.transform(
        "client",
        gesture | {"action": "update", "sequence": 1, "position": [10, 0, 0], "orientation": pose["orientation"]},
        apply=lambda path, local: sync.publish_transform(view, path, local),
    )
    # Bodies publish their world poses as physics does: local transforms below a reset transform stack.
    bodies = {f"/Parent/{name}" for name in ("Dynamic", "Kinematic", "Jointed", "Articulated", "Disabled")}
    assert "omni:fabric:worldMatrix" not in writes
    assert resets == dict.fromkeys(bodies, True)
    (parent_paths, _), (paths, matrices), (camera_paths, camera_matrices) = writes["omni:xform"]
    assert parent_paths == ["/Parent"]
    assert set(paths) == bodies
    np.testing.assert_allclose(matrices.reshape(-1, 4, 4)[:, 3, :3], [[11, 2, 3]] * 5)
    assert camera_paths == ["/Parent/Jointed/Camera"]
    np.testing.assert_array_equal(camera_matrices, piloted)
    session.transform(
        "client",
        gesture | {"action": "cancel", "sequence": 2},
        apply=lambda path, local: sync.publish_transform(view, path, local),
    )
    # The resets stay in place, so the cancellation writes only the poses.
    assert len(writes["omni:resetXformStack"]) == 1
    np.testing.assert_allclose(writes["omni:xform"][-2][1].reshape(-1, 4, 4)[:, 3, :3], [[1, 2, 3]] * 5)


@pytest.mark.parametrize("action", ["undo", "redo"])
def test_removed_history_commands_are_rejected(action: str) -> None:
    """Verify removed history commands are rejected.

    Args:
        action: Test fixture or input value.
    """
    request = SimpleNamespace(json=lambda: {"action": action, "command_id": "old-client", "at_ns": None})
    with pytest.raises(ServiceError, match="Expected save"):
        EditingRoutes(SimpleNamespace()).author(request)


def test_publish_transform_writes_each_operation_once_with_quaternions_as_xyzw() -> None:
    """Publish each authored op once with quaternions as xyzw, followed by the op order and local matrix."""
    from pxr import Gf, Vt

    stage = Usd.Stage.CreateInMemory()
    prim = UsdGeom.Xform.Define(stage, "/Thing").GetPrim()
    UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(1, 2, 3))
    UsdGeom.Xformable(prim).AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(0.5, Gf.Vec3d(0.1, 0.2, 0.3)))
    order = ["xformOp:translate", "xformOp:orient", "xformOp:translate"]  # The same operation may be applied twice.
    prim.GetAttribute("xformOpOrder").Set(Vt.TokenArray(order))
    writes: list[tuple[list[str], str, Any]] = []
    view = SimpleNamespace(write=lambda paths, name, values: writes.append((paths, name, values)))
    local = np.arange(16, dtype=float).reshape(4, 4)
    AuthoringSync(stage).publish_transform(view, "/Thing", local)
    names = [name for _, name, _ in writes]
    assert names == ["xformOp:translate", "xformOp:orient", "xformOpOrder", "omni:xform"]
    values = {name: values for _, name, values in writes}
    np.testing.assert_allclose(values["xformOp:translate"], [[1, 2, 3]])
    np.testing.assert_allclose(values["xformOp:orient"], [[0.1, 0.2, 0.3, 0.5]])
    assert values["xformOpOrder"] == [order]
    np.testing.assert_array_equal(values["omni:xform"], local.reshape(1, 16))
    assert all(paths == ["/Thing"] for paths, _, _ in writes)


def test_publish_transform_skips_operations_without_a_value() -> None:
    """Skip a declared operation that has no value instead of publishing ``None``."""
    stage = Usd.Stage.CreateInMemory()
    prim = UsdGeom.Xform.Define(stage, "/Thing").GetPrim()
    xform = UsdGeom.Xformable(prim)
    xform.AddTranslateOp().Set((0, 0, 3))
    xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)  # Declared, never given a value.
    assert prim.GetAttribute("xformOp:orient").Get() is None
    writes: list[tuple[list[str], str, Any]] = []
    view = SimpleNamespace(write=lambda paths, name, values: writes.append((paths, name, values)))
    AuthoringSync(stage).publish_transform(view, "/Thing", np.eye(4))
    assert [name for _, name, _ in writes] == ["xformOp:translate", "xformOpOrder", "omni:xform"]
    assert writes[1][2] == [["xformOp:translate", "xformOp:orient"]]


def test_publish_transform_publishes_an_unauthored_operation_order_as_empty() -> None:
    """Publish an empty operation order for a prim without transform operations."""
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Cube.Define(stage, "/Cube")
    assert stage.GetPrimAtPath("/Cube").GetAttribute("xformOpOrder").Get() is None
    writes: list[tuple[list[str], str, Any]] = []
    view = SimpleNamespace(write=lambda paths, name, values: writes.append((paths, name, values)))
    AuthoringSync(stage).publish_transform(view, "/Cube", np.eye(4))
    assert [name for _, name, _ in writes] == ["xformOpOrder", "omni:xform"]
    assert writes[0][2] == [[]]


def test_cancelling_a_gesture_restores_a_stack_with_a_valueless_operation(tmp_path: Path) -> None:
    """Cancel a stopped gizmo drag on a prim whose xform stack declares an operation without a value.

    Args:
        tmp_path: Temporary directory for the test.
    """
    path = tmp_path / "cube.usda"
    path.write_text(
        '#usda 1.0\ndef Cube "Cube"\n{\n    quatd xformOp:orient\n    double3 xformOp:scale = (1, 1, 1)\n'
        "    double3 xformOp:translate = (0, 0, 3)\n"
        '    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]\n}\n'
    )
    session = AuthoringSession(str(path))
    sync = AuthoringSync(session.stage)
    writes: list[tuple[str, Any]] = []

    def write(paths: list[str], name: str, values: Any) -> None:
        # The native value conversion rejects object arrays, which is what ``None`` becomes.
        assert not isinstance(values, np.ndarray) or values.dtype != object, name
        writes.append((name, values))

    view = SimpleNamespace(write=write)
    publish = lambda target, local: sync.publish_transform(view, target, local)  # noqa: E731
    gesture = {"path": "/Cube", "gesture": "drag", "sequence": 0, "action": "begin"}
    pose = session.transform("client", gesture)
    session.transform(
        "client",
        gesture | {"action": "update", "sequence": 1, "position": [2, 0, 3], "orientation": pose["orientation"]},
        apply=publish,
    )
    writes.clear()
    session.transform("client", gesture | {"action": "cancel", "sequence": 2}, apply=publish)
    names = [name for name, _ in writes]
    assert names == ["xformOp:translate", "xformOp:scale", "xformOpOrder", "omni:xform"]
    assert writes[2][1] == [["xformOp:translate", "xformOp:orient", "xformOp:scale"]]
    np.testing.assert_allclose(writes[0][1], [[0, 0, 3]])
