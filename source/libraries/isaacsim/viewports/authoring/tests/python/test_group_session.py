# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Shared pivots, hierarchy rules, and rollback across selected prims."""

from pathlib import Path

import numpy as np
import pytest
from isaacsim.viewports.authoring import AuthoringSession, SelectionFrame, TransformPose, scale_factors
from pxr import Usd, UsdGeom


@pytest.fixture
def session(tmp_path: Path) -> AuthoringSession:
    """Create two separated cubes with independently editable transforms."""
    stage = Usd.Stage.CreateNew(str(tmp_path / "group.usda"))
    for path, x in [("/A", -2), ("/B", 2)]:
        cube = UsdGeom.Cube.Define(stage, path)
        cube.CreateSizeAttr(2)
        cube.AddTranslateOp().Set((x, 0, 0))
    stage.GetRootLayer().Save()
    return AuthoringSession(stage.GetRootLayer().identifier)


@pytest.mark.parametrize("operation", ["translate", "rotate", "scale"])
def test_group_transforms_use_a_shared_pivot_and_cancel_exactly(session: AuthoringSession, operation: str) -> None:
    """Transform offsets as well as shapes, then restore the original authored layer."""
    before = session.layer.ExportToString()
    command = {"paths": ["/A", "/B"], "gesture": "group", "action": "begin", "sequence": 0}
    pose = session.transform("owner", command)
    np.testing.assert_allclose(pose["position"], [0, 0, 0])
    update = {**command, "action": "update", "sequence": 1, **pose}
    if operation == "translate":
        update["position"] = [1, 2, 3]
        expected = [[-1, 2, 3], [3, 2, 3]]
    elif operation == "rotate":
        update["orientation"] = [0, 0, 2**-0.5, 2**-0.5]
        expected = [[0, -2, 0], [0, 2, 0]]
    else:
        update["scale"] = [2, 3, 1]
        expected = [[-4, 0, 0], [4, 0, 0]]
    session.transform("owner", update)
    cache = UsdGeom.XformCache()
    matrices = [
        np.asarray(cache.GetLocalToWorldTransform(session.stage.GetPrimAtPath(path))) for path in command["paths"]
    ]
    np.testing.assert_allclose([matrix[3, :3] for matrix in matrices], expected, atol=1e-6)
    if operation == "scale":
        np.testing.assert_allclose(matrices[0][:3, :3], np.diag([2, 3, 1]))
    assert session.revision == 1
    session.transform("owner", {**command, "action": "cancel", "sequence": 2})
    assert session.layer.ExportToString() == before


def test_parent_and_child_are_not_transformed_twice(session: AuthoringSession) -> None:
    """A selected child inherits its selected parent's delta unless it resets the stack."""
    child = UsdGeom.Cube.Define(session.stage, "/A/Child")
    child.AddTranslateOp().Set((1, 0, 0))
    frame = session.selection_frame(["/A", "/A/Child"])
    assert frame["roots"] == ["/A"]
    command = {"paths": frame["paths"], "gesture": "parent", "action": "begin", "sequence": 0}
    pose = session.transform("owner", command)
    session.transform(
        "owner",
        {
            **command,
            "action": "update",
            "sequence": 1,
            "position": (np.asarray(pose["position"]) + [3, 0, 0]).tolist(),
            "orientation": pose["orientation"],
        },
    )
    cache = UsdGeom.XformCache()
    np.testing.assert_allclose(np.asarray(cache.GetLocalToWorldTransform(child.GetPrim()))[3, :3], [2, 0, 0])
    assert list(child.GetXformOpOrderAttr().Get()) == ["xformOp:translate"]
    session.transform("owner", {**command, "action": "end", "sequence": 2})
    child.SetResetXformStack(True)
    assert session.selection_frame(["/A", "/A/Child"])["roots"] == ["/A", "/A/Child"]


def test_pivot_uses_bounds_and_active_axes(session: AuthoringSession) -> None:
    """Unequal geometry sizes affect the pivot; the last prim supplies local orientation."""
    cube = UsdGeom.Cube(session.stage.GetPrimAtPath("/B"))
    cube.GetSizeAttr().Set(4)
    cube.AddRotateZOp().Set(90)
    matrix = np.asarray(session.selection_frame(["/A", "/B"])["matrix"]).reshape(4, 4)
    np.testing.assert_allclose(matrix[3, :3], [0.5, 0, 0], atol=1e-6)
    np.testing.assert_allclose(matrix[0, :3], [0, 1, 0], atol=1e-6)


def test_group_rejects_unsupported_members_before_authoring(session: AuthoringSession) -> None:
    """An invalid member must not turn a group drag into a partial edit."""
    before = session.layer.ExportToString()
    with pytest.raises(ValueError, match="Every selected"):
        session.transform("owner", {"paths": ["/A", "/Missing"], "gesture": "bad", "action": "begin", "sequence": 0})
    assert session.layer.ExportToString() == before
    session.require_idle()


def test_batch_values_commit_once_and_rollback_all_opinions(session: AuthoringSession) -> None:
    """A rejected target or runtime callback restores the whole authoring batch."""
    session.edit_many([("/A", "size", 4), ("/B", "size", 5)])
    assert session.revision == 1
    before = session.layer.ExportToString()
    with pytest.raises(ValueError):
        session.edit_many([("/A", "size", 6), ("/B", "visibility", "banana")])
    assert session.layer.ExportToString() == before

    def refuse() -> None:
        raise RuntimeError("runtime failed")

    with pytest.raises(RuntimeError, match="runtime failed"):
        session.edit_many([("/A", "size", 6), ("/B", "size", 7)], apply=refuse)
    assert session.layer.ExportToString() == before
    assert session.revision == 1


def test_selection_frame_uses_supplied_world_matrices(session: AuthoringSession) -> None:
    """Frame-matched matrices replace the authored transforms, and every selected path needs one."""
    moved = np.eye(4)
    moved[3, :3] = [10, 0, 0]
    stage_frame = session.selection_frame(["/A"])
    frame = session.selection_frame(["/A"], {"/A": moved.reshape(-1).tolist()})
    assert stage_frame["matrix"][12:15] == [-2.0, 0.0, 0.0]
    assert frame["matrix"][12:15] == [10.0, 0.0, 0.0]
    assert frame["pivot_key"] == "/A"
    with pytest.raises(KeyError):
        session.selection_frame(["/A", "/B"], {"/A": moved.reshape(-1).tolist()})


@pytest.mark.parametrize(
    ("matrix", "match"),
    [
        (np.diag([1.0, 1.0, float("nan"), 1.0]), "finite"),
        (np.diag([-1.0, 1.0, 1.0, 1.0]), "Mirrored or singular"),
        (np.diag([1.0, 1.0, 0.0, 1.0]), "Mirrored or singular"),
    ],
)
def test_selection_frame_rejects_unusable_world_matrices(
    session: AuthoringSession, matrix: np.ndarray, match: str
) -> None:
    """A non-finite, mirrored or singular world transform has no pivot axes.

    Args:
        session: Authoring session with two cubes.
        matrix: World transform of ``/A``.
        match: Expected message fragment.
    """
    with pytest.raises(ValueError, match=match):
        session.selection_frame(["/A"], {"/A": matrix.reshape(-1).tolist()})


def test_selection_frame_bounds_the_selection_size(session: AuthoringSession) -> None:
    """A selection is deduplicated and holds 1 to 128 prims."""
    for index in range(128):
        UsdGeom.Xform.Define(session.stage, f"/Many/X{index}")
    paths = [f"/Many/X{index}" for index in range(128)]
    frame = session.selection_frame(paths + paths[:3])
    assert frame["paths"] == paths and frame["pivot_key"].startswith("selection:")
    with pytest.raises(ValueError, match="1 to 128"):
        session.selection_frame([*paths, "/A"])
    with pytest.raises(ValueError, match="1 to 128"):
        session.selection_frame([])


def test_scale_factors_accept_only_three_bounded_finite_values() -> None:
    """Scale factors are three finite values from 0.001 to 1000."""
    np.testing.assert_array_equal(scale_factors([0.001, 1, 1000]), [0.001, 1.0, 1000.0])
    for invalid in ([1, 1], [1, 1, 0], [1, 1, 1001], [1, 1, float("nan")], [[1, 1, 1]]):
        with pytest.raises(ValueError, match="Scale requires"):
            scale_factors(invalid)


def test_results_have_the_keys_of_their_typed_dictionaries(session: AuthoringSession) -> None:
    """``selection_frame`` and every ``transform`` action return exactly the documented keys, as copies."""
    assert set(session.selection_frame(["/A", "/B"])) == set(SelectionFrame.__annotations__)
    command = {"paths": ["/A", "/B"], "gesture": "group", "action": "begin", "sequence": 0}
    pose = session.transform("owner", command)
    results = [pose]
    for sequence, action in enumerate(("update", "heartbeat"), start=1):
        results.append(session.transform("owner", {**command, **pose, "action": action, "sequence": sequence}))
    # Changing a returned pose does not change the gesture's later results.
    results[-1]["position"][0] = 99.0
    results.append(session.transform("owner", {**command, "action": "end", "sequence": 3}))
    assert results[-1]["position"][0] == pose["position"][0]
    assert all(set(result) == set(TransformPose.__annotations__) for result in results)
