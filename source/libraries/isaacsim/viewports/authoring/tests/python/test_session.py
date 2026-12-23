# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Authoring preserves USD types, metadata, and a scene independent of live poses."""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from isaacsim.viewports.authoring import AttributeInfo, AuthoringSession
from pxr import Gf, Sdf, Usd, UsdGeom


@pytest.mark.parametrize("edited", [False, True])
def test_compose_preserves_scene_layers_and_relative_assets(tmp_path: Path, edited: bool) -> None:
    """Merge small layers with correct precedence while leaving referenced geometry and assets in place.

    Args:
        tmp_path: Temporary scene and asset directory.
        edited: Whether the session overrides the viewer wrapper's opinion.
    """
    assets = tmp_path / "assets"
    assets.mkdir()
    texture = assets / "albedo.png"
    texture.touch()
    model = Usd.Stage.CreateNew(str(assets / "model.usda"))
    UsdGeom.Xform.Define(model, "/Model")
    cube = UsdGeom.Cube.Define(model, "/Model/Cube")
    cube.CreateSizeAttr(2.0)
    cube.GetPrim().CreateAttribute("texture", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath("albedo.png"))
    model.GetRootLayer().Save()

    source = Usd.Stage.CreateNew(str(tmp_path / "scene.usda"))
    source.DefinePrim("/World").GetReferences().AddReference("assets/model.usda", "/Model")
    source.GetRootLayer().Save()
    session = AuthoringSession(source.GetRootLayer().identifier)
    if edited:
        session.edit("/World/Cube", "size", 4.0)
    edits_before = session.layer.ExportToString()

    wrapper = Usd.Stage.CreateInMemory()
    root = wrapper.GetRootLayer()
    root.subLayerPaths = [source.GetRootLayer().identifier]
    root.subLayerOffsets[0] = Sdf.LayerOffset(2, 3)
    wrapper.GetPrimAtPath("/World/Cube").GetAttribute("size").Set(3.0)
    UsdGeom.Camera.Define(wrapper, "/ViewerCamera")
    composed = Sdf.Layer.CreateAnonymous()
    assert composed.ImportFromString(session.compose(root.ExportToString()))

    assert list(composed.subLayerPaths) == list(root.subLayerPaths)
    assert list(composed.subLayerOffsets) == list(root.subLayerOffsets)
    assert composed.GetPrimAtPath("/World/Cube").specifier == Sdf.SpecifierOver
    assert composed.GetAttributeAtPath("/World/Cube.texture") is None
    reopened = Usd.Stage.Open(composed)
    restored = reopened.GetPrimAtPath("/World/Cube")
    assert restored.GetTypeName() == "Cube"
    assert restored.GetAttribute("size").Get() == (4.0 if edited else 3.0)
    assert restored.GetAttribute("texture").Get().resolvedPath == str(texture)
    assert reopened.GetPrimAtPath("/ViewerCamera").IsA(UsdGeom.Camera)
    assert source.GetPrimAtPath("/World/Cube").GetAttribute("size").Get() == 2.0
    assert session.layer.ExportToString() == edits_before


def test_compose_empty_layer_finishes_active_gesture(tmp_path: Path) -> None:
    """Return the wrapper unchanged while allowing new edits and gestures immediately.

    Args:
        tmp_path: Temporary scene directory.
    """
    path = tmp_path / "scene.usda"
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.Cube.Define(stage, "/Cube")
    stage.GetRootLayer().Save()
    session = AuthoringSession(str(path))
    gesture = {"path": "/Cube", "gesture": "first", "sequence": 0, "action": "begin"}
    session.transform("owner", gesture)
    assert session.layer.empty
    with pytest.raises(ValueError, match="Finish the transform"):
        session.require_idle()

    wrapper = Sdf.Layer.CreateAnonymous("viewer.usda")
    wrapper.subLayerPaths = [str(path)]
    text = wrapper.ExportToString()
    assert session.compose(text) == text
    assert session.layer.empty
    session.edit("/Cube", "size", 2.0)
    assert session.stage.GetPrimAtPath("/Cube").GetAttribute("size").Get() == 2.0
    session.transform("owner", gesture | {"gesture": "second"})


def test_edit_metadata_and_save(tmp_path: Path) -> None:
    """Edit metadata and save.

    Args:
        tmp_path: Temporary scene directory.
    """
    path = tmp_path / "source.usda"
    stage = Usd.Stage.CreateNew(str(path))
    cube = UsdGeom.Cube.Define(stage, "/Cube")
    cube.AddTranslateOp().Set((1, 2, 3))
    stage.GetRootLayer().Save()
    session = AuthoringSession(str(path))
    metadata = session.attributes("/Cube")
    assert metadata["xformOp:translate"]["type_name"] == "double3"
    assert metadata["visibility"]["allowed_values"] == ["inherited", "invisible"]
    session.edit("/Cube", "xformOp:translate", [4, 5, 6])
    assert session.revision == 1
    saved = tmp_path / "saved.usda"
    session.export(str(saved))
    reopened = Usd.Stage.Open(str(saved))
    assert tuple(reopened.GetPrimAtPath("/Cube").GetAttribute("xformOp:translate").Get()) == (4, 5, 6)
    assert tuple(stage.GetPrimAtPath("/Cube").GetAttribute("xformOp:translate").Get()) == (1, 2, 3)
    with pytest.raises(ValueError, match="existing"):
        session.export(str(path))
    with pytest.raises(ValueError, match="Expected one"):
        session.edit("/Cube", "visibility", "banana")


def test_world_space_drag_under_transformed_parent_cancels(tmp_path: Path) -> None:
    """A world-axis drag preserves scale and returns exactly to the authored operation stack.

    Args:
        tmp_path: Temporary scene directory.
    """
    path = tmp_path / "nested.usda"
    stage = Usd.Stage.CreateNew(str(path))
    parent = UsdGeom.Xform.Define(stage, "/Parent")
    parent.AddTranslateOp().Set((10, 20, 30))
    parent.AddRotateZOp().Set(45)
    cube = UsdGeom.Cube.Define(stage, "/Parent/Cube")
    cube.AddTranslateOp().Set((1, 2, 3))
    cube.AddScaleOp().Set((2, 3, 4))
    stage.GetRootLayer().Save()
    session = AuthoringSession(str(path))
    before = session.layer.ExportToString()

    gesture = {"path": "/Parent/Cube", "gesture": "nested", "sequence": 0, "action": "begin"}
    pose = session.transform("owner", gesture)
    with pytest.raises(ValueError, match="Finish the transform"):
        session.edit("/Parent", "xformOp:translate", [0, 0, 0])
    target = np.asarray(pose["position"]) + [5, 0, 0]
    session.transform(
        "owner",
        gesture
        | {
            "action": "update",
            "sequence": 1,
            "position": target,
            "orientation": pose["orientation"],
            "scale": [1.5, 1, 2],
        },
    )
    world = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(session.stage.GetPrimAtPath("/Parent/Cube")))
    np.testing.assert_allclose(world[3, :3], target, atol=1e-5)
    np.testing.assert_allclose(np.linalg.svd(world[:3, :3])[1], [8, 3, 3], atol=1e-5)
    session.transform("owner", gesture | {"action": "cancel", "sequence": 2})
    assert session.layer.ExportToString() == before


def test_failed_runtime_attribute_edit_restores_authored_value(tmp_path: Path) -> None:
    """Failed runtime attribute edit restores authored value.

    Args:
        tmp_path: Temporary scene directory.
    """
    path = tmp_path / "source.usda"
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.Cube.Define(stage, "/Cube").AddTranslateOp().Set((1, 2, 3))
    stage.GetRootLayer().Save()
    session = AuthoringSession(str(path))
    before = session.layer.ExportToString()

    def reject() -> None:
        """Reject."""
        raise RuntimeError("Runtime write failed")

    with pytest.raises(RuntimeError, match="Runtime write failed"):
        session.edit("/Cube", "xformOp:translate", [4, 5, 6], apply=reject)
    assert session.layer.ExportToString() == before
    assert session.revision == 0


@pytest.mark.parametrize("invalid", [{"orientation": [0, 0, 0, 0]}, {"scale": [0, 1, 1]}, {"action": "unknown"}])
def test_rejected_update_does_not_consume_sequence(tmp_path: Path, invalid: dict) -> None:
    """Rejected update does not consume sequence.

    Args:
        tmp_path: Temporary scene directory.
        invalid: Rejected command fields.
    """
    path = tmp_path / "source.usda"
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.Cube.Define(stage, "/Cube")
    stage.GetRootLayer().Save()
    session = AuthoringSession(str(path))
    gesture = {"path": "/Cube", "gesture": "move", "sequence": 0, "action": "begin"}
    pose = session.transform("owner", gesture)
    update = gesture | {"action": "update", "sequence": 1, "position": [1, 2, 3], "orientation": pose["orientation"]}
    before = session.layer.ExportToString()
    with pytest.raises(ValueError):
        session.transform("owner", update | invalid)
    assert session.layer.ExportToString() == before
    assert session.revision == 0
    assert session.transform("owner", update)["position"] == [1, 2, 3]
    assert session.transform("owner", gesture | {"action": "heartbeat", "sequence": 2})["position"] == [1, 2, 3]
    assert session.revision == 1


@pytest.mark.parametrize("action", ["update", "cancel"])
def test_failed_transform_publication_restores_last_authored_state(tmp_path: Path, action: str) -> None:
    """A runtime failure must not commit an unreported authored transform.

    Args:
        tmp_path: Temporary scene directory.
        action: Transform operation whose publication fails.
    """
    path = tmp_path / "source.usda"
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.Cube.Define(stage, "/Cube").AddTranslateOp().Set((1, 2, 3))
    stage.GetRootLayer().Save()
    session = AuthoringSession(str(path))
    gesture = {"path": "/Cube", "gesture": "move", "sequence": 0, "action": "begin"}
    pose = session.transform("owner", gesture)
    update = gesture | {"action": "update", "sequence": 1, "position": [4, 5, 6], "orientation": pose["orientation"]}
    session.transform("owner", update)
    before, revision = session.layer.ExportToString(), session.revision

    def reject(path: str, local: np.ndarray) -> None:
        raise RuntimeError("Runtime publication failed")

    with pytest.raises(RuntimeError, match="Runtime publication failed"):
        session.transform("owner", update | {"action": action, "sequence": 2, "position": [7, 8, 9]}, apply=reject)
    assert session.layer.ExportToString() == before
    assert session.revision == revision
    session.require_idle()


def _typed_scene(tmp_path: Path) -> str:
    """Save a scene with a cube carrying custom attributes of several value types.

    Args:
        tmp_path: Temporary scene directory.

    Returns:
        Path of the saved scene.
    """
    path = tmp_path / "typed.usda"
    stage = Usd.Stage.CreateNew(str(path))
    prim = UsdGeom.Cube.Define(stage, "/Cube").GetPrim()
    for name, kind in [
        ("custom:count", Sdf.ValueTypeNames.Int),
        ("custom:flag", Sdf.ValueTypeNames.Bool),
        ("custom:label", Sdf.ValueTypeNames.String),
        ("custom:offset", Sdf.ValueTypeNames.Double3),
        ("custom:pose", Sdf.ValueTypeNames.Matrix4d),
        ("custom:byte", Sdf.ValueTypeNames.UChar),
        ("custom:cell", Sdf.ValueTypeNames.Int3),
        ("custom:scale", Sdf.ValueTypeNames.Float3),
        ("custom:weight", Sdf.ValueTypeNames.Half),
        ("custom:time", Sdf.ValueTypeNames.TimeCode),
    ]:
        prim.CreateAttribute(name, kind)
    stage.GetRootLayer().Save()
    return str(path)


def _cube_scene(tmp_path: Path) -> str:
    """Save a scene with a translated cube and a custom matrix attribute.

    Args:
        tmp_path: Temporary scene directory.

    Returns:
        Path of the saved scene.
    """
    path = tmp_path / "cube.usda"
    stage = Usd.Stage.CreateNew(str(path))
    cube = UsdGeom.Cube.Define(stage, "/Cube")
    cube.AddTranslateOp().Set((1, 2, 3))
    cube.GetPrim().CreateAttribute("custom:pose", Sdf.ValueTypeNames.Matrix4d)
    stage.GetRootLayer().Save()
    return str(path)


def test_open_failure_without_a_usd_error_raises_value_error(monkeypatch: pytest.MonkeyPatch) -> None:
    """A stage that USD does not open and does not report is rejected.

    Args:
        monkeypatch: Replaces USD's stage opening.
    """
    monkeypatch.setattr(Usd.Stage, "Open", staticmethod(lambda path: None))
    with pytest.raises(ValueError, match="Cannot open"):
        AuthoringSession("missing.usda")


def test_attributes_of_a_missing_prim_are_empty(tmp_path: Path) -> None:
    """Inspecting a prim that does not exist returns no attributes.

    Args:
        tmp_path: Temporary scene directory.
    """
    session = AuthoringSession(_cube_scene(tmp_path))
    assert session.attributes("/Missing") == {}
    described = session.attributes("/Cube")
    assert set(described["size"]) == set(AttributeInfo.__annotations__)
    assert described["xformOpOrder"]["writable"] is False and described["xformOpOrder"]["write_reason"]
    assert described["size"]["writable"] is True and described["size"]["group"] == "general"


@pytest.mark.parametrize(
    ("path", "name"), [("/Missing", "size"), ("/Cube", "missing"), ("/Cube", ""), ("/Cube", "xformOpOrder")]
)
def test_edit_rejects_attributes_without_durable_authoring(tmp_path: Path, path: str, name: str) -> None:
    """Missing prims and attributes, and read-only attributes, are rejected before anything is authored.

    Args:
        tmp_path: Temporary scene directory.
        path: Edited prim.
        name: Edited attribute.
    """
    session = AuthoringSession(_cube_scene(tmp_path))
    with pytest.raises(ValueError, match="does not support durable authoring"):
        session.edit(path, name, 1.0)
    assert session.layer.empty and session.revision == 0


def test_edit_authors_a_matrix_from_row_major_values(tmp_path: Path) -> None:
    """A matrix attribute accepts 16 row-major values.

    Args:
        tmp_path: Temporary scene directory.
    """
    session = AuthoringSession(_cube_scene(tmp_path))
    values = np.arange(16, dtype=float).reshape(4, 4)
    session.edit("/Cube", "custom:pose", values)
    authored = session.stage.GetPrimAtPath("/Cube").GetAttribute("custom:pose").Get()
    np.testing.assert_array_equal(np.asarray(authored), values)
    assert session.revision == 1
    # An edit that does not change the layer does not advance the revision.
    session.edit("/Cube", "custom:pose", values)
    assert session.revision == 1


def test_export_rejects_unsupported_extensions_and_unreported_failures(tmp_path: Path) -> None:
    """Only USD extensions are exported, and a failed export that USD does not report raises ValueError.

    Args:
        tmp_path: Temporary scene directory.
    """
    session = AuthoringSession(_cube_scene(tmp_path))
    with pytest.raises(ValueError, match=r"\.usd, \.usda, or \.usdc"):
        session.export(str(tmp_path / "scene.txt"))
    session.stage = SimpleNamespace(Export=lambda path: False)
    with pytest.raises(ValueError, match="could not save"):
        session.export(str(tmp_path / "copy.usda"))


def test_can_transform_rejects_missing_and_non_transformable_prims(tmp_path: Path) -> None:
    """Only existing transformable prims outside instances support direct transform authoring.

    Args:
        tmp_path: Temporary scene directory.
    """
    session = AuthoringSession(_cube_scene(tmp_path))
    session.stage.DefinePrim("/Scope", "Scope")
    assert session.can_transform("/Cube")
    assert not session.can_transform("/Missing")
    assert not session.can_transform("")
    assert not session.can_transform("/Scope")


@pytest.mark.parametrize(
    ("change", "match"),
    [
        ({"sequence": -1}, "nonnegative integer"),
        ({"sequence": 1.0}, "nonnegative integer"),
        ({"sequence": True}, "nonnegative integer"),
        ({"sequence": 0}, "must increase"),
        ({"gesture": "other"}, "another client"),
        ({"owner": "other"}, "another client"),
        ({"path": "/Missing"}, "another client"),
    ],
)
def test_transform_rejects_stale_and_foreign_commands(tmp_path: Path, change: dict, match: str) -> None:
    """A command for another owner, gesture or selection, or with a stale sequence, is rejected.

    Args:
        tmp_path: Temporary scene directory.
        change: Fields of the heartbeat that make it invalid; ``owner`` changes the submitting owner.
        match: Expected message fragment.
    """
    session = AuthoringSession(_cube_scene(tmp_path))
    gesture = {"path": "/Cube", "gesture": "move", "sequence": 0, "action": "begin"}
    session.transform("owner", gesture)
    heartbeat = gesture | {"action": "heartbeat", "sequence": 1} | change
    with pytest.raises(ValueError, match=match):
        session.transform(heartbeat.pop("owner", "owner"), heartbeat)
    with pytest.raises(ValueError, match="Finish the transform"):
        session.require_idle()
    session.transform("owner", gesture | {"action": "end", "sequence": 1})
    session.require_idle()


@pytest.mark.parametrize("missing", ["action", "sequence", "gesture", "path"])
def test_transform_raises_key_error_for_a_missing_field(tmp_path: Path, missing: str) -> None:
    """A command without a required field raises KeyError.

    Args:
        tmp_path: Temporary scene directory.
        missing: Field removed from a valid begin command.
    """
    session = AuthoringSession(_cube_scene(tmp_path))
    gesture = {"path": "/Cube", "gesture": "move", "sequence": 0, "action": "begin"}
    del gesture[missing]
    with pytest.raises(KeyError):
        session.transform("owner", gesture)
    session.require_idle()


def test_an_expired_gesture_releases_the_session(tmp_path: Path) -> None:
    """A gesture idle for 3 seconds on the session's clock stops blocking edits, and its later commands fail.

    Args:
        tmp_path: Temporary scene directory.
    """
    now = [100.0]
    session = AuthoringSession(_cube_scene(tmp_path), clock=lambda: now[0])
    gesture = {"path": "/Cube", "gesture": "move", "sequence": 0, "action": "begin"}
    pose = session.transform("owner", gesture)
    now[0] = 102.9
    session.transform("owner", gesture | {"action": "heartbeat", "sequence": 1})
    now[0] = 105.8
    with pytest.raises(ValueError, match="Finish the transform"):
        session.edit("/Cube", "size", 3.0)
    now[0] = 105.9
    session.edit("/Cube", "size", 3.0)
    update = gesture | {"action": "update", "sequence": 2, "position": [0, 0, 0], "orientation": pose["orientation"]}
    with pytest.raises(ValueError, match="expired"):
        session.transform("owner", update)
    now[0] = 110.0
    session.transform("owner", gesture | {"gesture": "next"})
    now[0] = 113.0
    with pytest.raises(ValueError, match="expired"):
        session.transform("owner", gesture | {"gesture": "next", "action": "end", "sequence": 1})


@pytest.mark.parametrize(("reading", "error"), [(math.nan, ValueError), (math.inf, ValueError), (True, TypeError)])
def test_a_clock_reading_that_is_not_a_finite_number_leaves_the_session_unchanged(
    tmp_path: Path, reading: object, error: type[Exception]
) -> None:
    """A NaN, infinite or non-number reading is rejected before the gesture starts, so it cannot hold a lease forever.

    Args:
        tmp_path: Temporary scene directory.
        reading: Clock result.
        error: Expected exception type.
    """
    now: list[object] = [reading]
    session = AuthoringSession(_cube_scene(tmp_path), clock=lambda: now[0])
    gesture = {"path": "/Cube", "gesture": "move", "sequence": 0, "action": "begin"}
    with pytest.raises(error, match="clock must return"):
        session.transform("owner", gesture)
    now[0] = 100.0
    session.require_idle()
    session.transform("owner", gesture)
    with pytest.raises(ValueError, match="Finish the transform"):
        session.require_idle()


def test_transform_reads_the_clock_once_before_changing_the_session(tmp_path: Path) -> None:
    """One clock reading serves the expiry check and the renewal, so a clock failure cannot follow an authored update.

    Args:
        tmp_path: Temporary scene directory.
    """
    readings: list[float] = []

    def clock() -> float:
        readings.append(100.0)
        return 100.0

    session = AuthoringSession(_cube_scene(tmp_path), clock=clock)
    gesture = {"path": "/Cube", "gesture": "move", "sequence": 0, "action": "begin"}
    pose = session.transform("owner", gesture)
    assert len(readings) == 1
    session.transform(
        "owner",
        gesture | {"action": "update", "sequence": 1, "position": [1.0, 0.0, 0.0], "orientation": pose["orientation"]},
    )
    assert len(readings) == 2


@pytest.mark.parametrize(
    ("change", "match"),
    [
        ({"action": ["begin"]}, "action"),
        ({"action": "jump"}, "action"),
        ({"gesture": ["g"]}, "gesture identifier"),
        ({"gesture": ""}, "gesture identifier"),
        ({"path": None}, "paths a list of strings"),
        ({"path": 5}, "paths a list of strings"),
        ({"paths": 5}, "paths a list of strings"),
        ({"paths": "/Cube"}, "paths a list of strings"),
        ({"paths": ["/Cube", 7]}, "paths a list of strings"),
        ({"space": "local"}, "'Local' or 'World'"),
        ({"space": 5}, "'Local' or 'World'"),
        ({"space": ["World"]}, "'Local' or 'World'"),
    ],
)
def test_transform_rejects_malformed_fields_before_beginning(tmp_path: Path, change: dict, match: str) -> None:
    """A malformed field raises ValueError and does not start a gesture.

    Args:
        tmp_path: Temporary scene directory.
        change: Fields replacing those of a valid begin command; ``paths`` replaces ``path``.
        match: Expected message fragment.
    """
    session = AuthoringSession(_cube_scene(tmp_path))
    gesture = {"path": "/Cube", "gesture": "move", "sequence": 0, "action": "begin"} | change
    if "paths" in change:
        del gesture["path"]
    with pytest.raises(ValueError, match=match):
        session.transform("owner", gesture)
    session.require_idle()


def test_transform_rejects_an_owner_that_is_not_a_string(tmp_path: Path) -> None:
    """The owner argument must be a string.

    Args:
        tmp_path: Temporary scene directory.
    """
    session = AuthoringSession(_cube_scene(tmp_path))
    with pytest.raises(TypeError, match="owner"):
        session.transform(7, {"path": "/Cube", "gesture": "move", "sequence": 0, "action": "begin"})
    session.require_idle()


def test_transform_reads_space_only_at_begin(tmp_path: Path) -> None:
    """``begin`` takes a ``space`` of ``"World"`` or ``"Local"``; later commands ignore the field.

    Args:
        tmp_path: Temporary scene directory.
    """
    session = AuthoringSession(_cube_scene(tmp_path))
    for index, space in enumerate(("World", "Local")):
        gesture = {"path": "/Cube", "gesture": f"g{index}", "sequence": 0, "action": "begin", "space": space}
        session.transform("owner", gesture)
        session.transform("owner", gesture | {"action": "heartbeat", "sequence": 1, "space": "local"})
        session.transform("owner", gesture | {"action": "end", "sequence": 2, "space": 5})


@pytest.mark.parametrize(
    ("name", "value"),
    [
        ("size", "big"),
        ("size", None),
        ("size", "x"),
        ("custom:count", "2.0"),
        ("custom:count", 1.5),
        ("custom:flag", "1"),
        ("custom:label", 5),
        ("custom:offset", "abc"),
        ("custom:offset", [1, "a", 3]),
        ("custom:pose", "identity"),
        ("custom:cell", [1.5, 2, 3]),
        ("custom:count", float("nan")),
        ("custom:offset", {"x": 1}),
        ("custom:offset", [1, 2, None]),
    ],
)
def test_edit_rejects_values_of_the_wrong_type(tmp_path: Path, name: str, value: Any) -> None:
    """A value of the wrong type for its attribute raises TypeError before anything is authored.

    Args:
        tmp_path: Temporary scene directory.
        name: Edited attribute.
        value: Value of the wrong type.
    """
    session = AuthoringSession(_typed_scene(tmp_path))
    with pytest.raises(TypeError):
        session.edit("/Cube", name, value)
    assert session.layer.empty and session.revision == 0


@pytest.mark.parametrize(
    ("name", "value", "match"),
    [
        ("custom:offset", [1, 2], "takes 3 values"),
        ("custom:pose", list(range(9)), "takes 16 values"),
        ("size", [1.0, 2.0, 3.0], "takes 1 values"),
        ("custom:byte", 300, "USD rejected"),
        ("custom:byte", 2**70, "USD rejected"),
        ("custom:cell", [2**40, 0, 0], "does not fit"),
        ("custom:cell", [2**70, 0, 0], "does not fit"),
        ("custom:cell", np.array([np.int8(1), 2**70, 0], dtype=object), "does not fit"),
        ("custom:flag", 2, "true or false"),
        ("custom:flag", [0.5], "true or false"),
        ("custom:flag", float("nan"), "true or false"),
        ("custom:cell", [[1, 2], [3, 4]], "takes 3 values"),
        ("size", 10**400, "does not fit"),
        ("custom:offset", [10**400, 0, 0], "does not fit"),
    ],
)
def test_edit_rejects_values_that_do_not_fit(tmp_path: Path, name: str, value: Any, match: str) -> None:
    """A value with the wrong number of components or outside the type's range raises ValueError.

    Args:
        tmp_path: Temporary scene directory.
        name: Edited attribute.
        value: Value that does not fit.
        match: Expected message fragment.
    """
    session = AuthoringSession(_typed_scene(tmp_path))
    with pytest.raises(ValueError, match=match):
        session.edit("/Cube", name, value)
    assert session.layer.empty and session.revision == 0


def test_edit_converts_values_to_the_attribute_type(tmp_path: Path) -> None:
    """Numbers, one-element sequences, NumPy values, and sequences become the attribute's USD type.

    Args:
        tmp_path: Temporary scene directory.
    """
    session = AuthoringSession(_typed_scene(tmp_path))
    session.edit_many(
        [
            ("/Cube", "size", 3),
            ("/Cube", "custom:count", np.int64(4)),
            ("/Cube", "custom:flag", np.bool_(True)),
            ("/Cube", "custom:label", "text"),
            ("/Cube", "custom:offset", np.array([1.0, 2.0, 3.0])),
            ("/Cube", "custom:byte", [7]),
            ("/Cube", "custom:cell", np.array([1, 2, 3], dtype=np.uint64)),
            ("/Cube", "custom:scale", (0.5, 1, 2)),
            ("/Cube", "custom:weight", 1),
            ("/Cube", "custom:pose", np.eye(4)),
        ]
    )
    prim = session.stage.GetPrimAtPath("/Cube")
    assert prim.GetAttribute("size").Get() == 3.0
    assert prim.GetAttribute("custom:count").Get() == 4
    assert prim.GetAttribute("custom:flag").Get() is True
    assert prim.GetAttribute("custom:label").Get() == "text"
    assert tuple(prim.GetAttribute("custom:offset").Get()) == (1.0, 2.0, 3.0)
    assert prim.GetAttribute("custom:byte").Get() == 7
    assert tuple(prim.GetAttribute("custom:cell").Get()) == (1, 2, 3)
    assert tuple(prim.GetAttribute("custom:scale").Get()) == (0.5, 1.0, 2.0)
    assert prim.GetAttribute("custom:weight").Get() == 1.0
    # A Python int beyond 64 bits is a valid double.
    session.edit("/Cube", "size", 2**70)
    assert prim.GetAttribute("size").Get() == float(2**70)
    session.edit("/Cube", "custom:offset", [2**70, 0, 1])
    assert tuple(prim.GetAttribute("custom:offset").Get()) == (float(2**70), 0.0, 1.0)
    session.edit_many(
        [
            # One-element sequences, whole floats for integers, and a USD path.
            ("/Cube", "custom:flag", [False]),
            ("/Cube", "custom:count", 2.0),
            ("/Cube", "custom:cell", [4.0, 5.0, 6.0]),
            (Sdf.Path("/Cube"), "custom:byte", np.array([9])),
        ]
    )
    assert prim.GetAttribute("custom:flag").Get() is False
    assert prim.GetAttribute("custom:count").Get() == 2
    assert tuple(prim.GetAttribute("custom:cell").Get()) == (4, 5, 6)
    assert prim.GetAttribute("custom:byte").Get() == 9
    for flag in ((True,), np.array([True]), 1, [1], 1.0, np.int64(1)):
        session.edit("/Cube", "custom:flag", flag)
        assert prim.GetAttribute("custom:flag").Get() is True
        session.edit("/Cube", "custom:flag", 0)
        assert prim.GetAttribute("custom:flag").Get() is False
    # Bools are 0 and 1 for numbers, alone or in sequences, like the application host's encoding.
    session.edit_many(
        [
            ("/Cube", "size", True),
            ("/Cube", "custom:count", [True]),
            ("/Cube", "custom:offset", [True, True, True]),
            ("/Cube", "custom:cell", [True, 2, 3]),
        ]
    )
    assert prim.GetAttribute("size").Get() == 1.0 and prim.GetAttribute("custom:count").Get() == 1
    assert tuple(prim.GetAttribute("custom:offset").Get()) == (1.0, 1.0, 1.0)
    assert tuple(prim.GetAttribute("custom:cell").Get()) == (1, 2, 3)
    # Numeric text, nested sequences of uneven length, and time codes, alone or in a one-element sequence.
    session.edit_many([("/Cube", "custom:count", "3"), ("/Cube", "custom:scale", ["1", "2.5", "3"])])
    assert prim.GetAttribute("custom:count").Get() == 3
    assert tuple(prim.GetAttribute("custom:scale").Get()) == (1.0, 2.5, 3.0)
    session.edit("/Cube", "custom:cell", [[1, 2], [3]])
    assert tuple(prim.GetAttribute("custom:cell").Get()) == (1, 2, 3)
    for time, expected in ((3, 3.0), ([1], 1.0), ((2.0,), 2.0), (Sdf.TimeCode(4), 4.0)):
        session.edit("/Cube", "custom:time", time)
        assert prim.GetAttribute("custom:time").Get().GetValue() == expected


def test_edit_authors_asset_paths_and_passes_other_types_to_usd(tmp_path: Path) -> None:
    """Asset attributes take text or ``Sdf.AssetPath``; values of other USD types reach USD unchanged.

    Args:
        tmp_path: Temporary scene directory.
    """
    path = tmp_path / "assets.usda"
    stage = Usd.Stage.CreateNew(str(path))
    prim = UsdGeom.Cube.Define(stage, "/Cube").GetPrim()
    prim.CreateAttribute("custom:texture", Sdf.ValueTypeNames.Asset)
    prim.CreateAttribute("custom:filter", Sdf.ValueTypeNames.PathExpression)
    stage.GetRootLayer().Save()
    session = AuthoringSession(str(path))
    prim = session.stage.GetPrimAtPath("/Cube")
    session.edit("/Cube", "custom:texture", "textures/a.png")
    assert prim.GetAttribute("custom:texture").Get() == Sdf.AssetPath("textures/a.png")
    session.edit("/Cube", "custom:texture", Sdf.AssetPath("textures/b.png"))
    assert prim.GetAttribute("custom:texture").Get() == Sdf.AssetPath("textures/b.png")
    with pytest.raises(TypeError, match="asset"):
        session.edit("/Cube", "custom:texture", 5)
    session.edit("/Cube", "custom:filter", Sdf.PathExpression("/World/*"))
    assert prim.GetAttribute("custom:filter").Get() == Sdf.PathExpression("/World/*")


@pytest.mark.parametrize(("path", "name"), [(5, "size"), ("/Cube", 5), (None, "size"), ("/Cube", Sdf.Path("size"))])
def test_edit_rejects_a_path_that_is_not_a_string_or_sdf_path_and_a_name_that_is_not_a_string(
    tmp_path: Path, path: Any, name: Any
) -> None:
    """A path that is not a string or ``Sdf.Path``, or a name that is not a string, raises TypeError.

    Args:
        tmp_path: Temporary scene directory.
        path: Edited prim.
        name: Edited attribute.
    """
    session = AuthoringSession(_typed_scene(tmp_path))
    with pytest.raises(TypeError):
        session.edit(path, name, 1.0)
    with pytest.raises(TypeError):
        session.edit_many([("/Cube", "size", 2.0), (path, name, 1.0)])
    assert session.layer.empty and session.revision == 0


def test_edit_stores_numbers_beyond_the_precision_as_usd_does(tmp_path: Path) -> None:
    """A finite number beyond a ``half`` or ``float`` attribute's range is stored as infinity, like the runtime write.

    Args:
        tmp_path: Temporary scene directory.
    """
    session = AuthoringSession(_typed_scene(tmp_path))
    prim = session.stage.GetPrimAtPath("/Cube")
    session.edit_many(
        [
            ("/Cube", "custom:weight", 1e6),
            ("/Cube", "custom:scale", [1e300, 0, 0]),
            ("/Cube", "size", 1e300),
        ]
    )
    assert prim.GetAttribute("custom:weight").Get() == float("inf")
    assert prim.GetAttribute("custom:scale").Get()[0] == float("inf")
    assert prim.GetAttribute("size").Get() == 1e300
    session.edit("/Cube", "custom:scale", Gf.Vec3d(-1e300, 0, 0))
    assert prim.GetAttribute("custom:scale").Get()[0] == float("-inf")


def test_edit_authors_explicit_non_finite_values(tmp_path: Path) -> None:
    """Explicit NaN and infinity are authored as given, in scalars, vectors and USD vector instances.

    Args:
        tmp_path: Temporary scene directory.
    """
    session = AuthoringSession(_typed_scene(tmp_path))
    prim = session.stage.GetPrimAtPath("/Cube")
    session.edit_many(
        [
            ("/Cube", "size", float("inf")),
            ("/Cube", "custom:weight", float("nan")),
            ("/Cube", "custom:scale", [9.0, 2.0, float("nan")]),
            ("/Cube", "custom:offset", Gf.Vec3d(float("inf"), 0, 0)),
        ]
    )
    assert prim.GetAttribute("size").Get() == float("inf")
    assert np.isnan(prim.GetAttribute("custom:weight").Get())
    scale = prim.GetAttribute("custom:scale").Get()
    assert tuple(scale)[:2] == (9.0, 2.0) and np.isnan(scale[2])
    assert prim.GetAttribute("custom:offset").Get()[0] == float("inf")


def test_edit_reports_a_value_usd_rejects_and_restores_the_batch(tmp_path: Path) -> None:
    """A value that USD refuses to author raises ValueError and the whole batch is rolled back.

    Args:
        tmp_path: Temporary scene directory.
    """
    session = AuthoringSession(_typed_scene(tmp_path))
    session.layer.SetPermissionToEdit(False)
    with pytest.raises(ValueError, match="USD rejected"):
        session.edit("/Cube", "size", 4.0)
    session.layer.SetPermissionToEdit(True)
    assert session.layer.empty and session.revision == 0
