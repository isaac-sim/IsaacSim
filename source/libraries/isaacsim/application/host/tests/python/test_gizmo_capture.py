# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Overlays must describe the displayed image, not the latest camera or prim state."""

from unittest.mock import Mock

import numpy as np
import pytest
from isaacsim.application.host.impl.gizmo_capture import GizmoCapture
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.viewports.manager import ViewportFrame


@pytest.fixture(autouse=True)
def read_fake_capture(monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep calibration policy tests independent of the scene storage binding.

    Args:
        monkeypatch: Scoped test replacements.
    """
    monkeypatch.setattr(
        "isaacsim.viewports.authoring.impl.transforms.read_capture_value",
        lambda view, path, name: view.read([path], name)[0],
    )
    monkeypatch.setattr(
        "isaacsim.application.host.impl.gizmo_capture.read_capture_value",
        lambda view, path, name: view.read([path], name)[0],
    )


class View:
    """A fixed participant snapshot for overlay calibration tests."""

    current_time = 100

    def __init__(self) -> None:
        self.values = {
            ("/Product", "camera"): ["/Camera"],
            ("/Product", "resolution"): [640, 480],
            ("/Product", "orderedVars"): ["/Color"],
            ("/Color", "sourceName"): "LdrColor",
            ("/Camera", "projection"): "perspective",
            ("/Camera", "focalLength"): 20,
            ("/Camera", "horizontalAperture"): 20,
            ("/Camera", "clippingRange"): [0.1, 1000],
            ("/Camera", "omni:xform"): np.eye(4).reshape(-1),
            ("/Cube", "omni:fabric:worldMatrix"): np.eye(4).reshape(-1),
        }

    def read(self, paths: list[str], name: str) -> list:
        """Read one attribute from the test snapshot.

        Args:
            paths: Prim paths; this fixture reads the first one.
            name: Attribute name.

        Returns:
            A one-row attribute value.
        """
        key = paths[0], name
        if key not in self.values:
            raise StatusError("missing optional attribute", StatusCode.NOT_FOUND)
        return [self.values[key]]


def test_gizmo_capture_matches_exact_frame_time_and_freezes_poses() -> None:
    """Keep calibration tied to the captured frame."""
    view = View()
    capture = GizmoCapture(["/Product"], {"/Cube"}, 1)
    capture.select(["/Cube"])
    capture.capture(view)
    view.values[("/Cube", "omni:fabric:worldMatrix")][12] = 5
    view.values[("/Camera", "omni:xform")][12] = 10
    view.current_time = 200
    capture.capture(view)
    frame = capture.attach(ViewportFrame(None, 1, time_ns=100), "/Product")
    assert frame.camera.view[0][3] == 0
    assert frame.transforms[0][1][12] == 0
    newer = capture.attach(ViewportFrame(None, 2, time_ns=200), "/Product")
    assert newer.camera.view[0][3] == -10
    assert newer.transforms[0][1][12] == 5
    assert capture.attach(ViewportFrame(None, 3, time_ns=300), "/Product").camera is None
    assert capture.attach(ViewportFrame(None, 3, time_ns=100), "/Other").camera is None
    assert capture.attach(ViewportFrame(None, 3, time_ns=100), "/Product", "/Depth").transforms == ()


def test_unsupported_crop_disables_calibration_without_changing_production() -> None:
    """Omit overlays when calibration cannot describe the image."""
    view = View()
    view.values[("/Product", "dataWindowNDC")] = [0.2, 0.2, 0.8, 0.8]
    capture = GizmoCapture(["/Product"], {"/Cube"}, 1)
    capture.capture(view)
    assert capture.attach(ViewportFrame(None, 1, time_ns=100), "/Product").camera is None


def test_disabled_product_skips_reads_and_recovers_calibration() -> None:
    """Hidden products need no calibration; reenabling uses the current activation."""
    view = View()
    capture = GizmoCapture(["/Product"], set(), 1)
    capture.set_product_enabled("/Product", False)
    capture.capture(view)
    assert capture.attach(ViewportFrame(None, 1, time_ns=100), "/Product").camera is None
    view.current_time = 200
    capture.set_product_enabled("/Product", True)
    capture.capture(view)
    assert capture.attach(ViewportFrame(None, 2, time_ns=200), "/Product").camera is not None


def test_two_clients_capture_their_targets_in_the_same_sensor_frame() -> None:
    """Retain both client targets while sharing one sensor image."""
    view = View()
    view.values[("/Other", "omni:fabric:worldMatrix")] = np.eye(4).reshape(-1)
    capture = GizmoCapture(["/Product"], {"/Cube", "/Other"}, 1)
    capture.select(["/Cube"], owner="a")
    capture.select(["/Other"], owner="b")
    capture.capture(view)
    assert {path for path, _ in capture.attach(ViewportFrame(None, 1, time_ns=100), "/Product").transforms} == {
        "/Cube",
        "/Other",
    }
    capture.select([], owner="a")
    view.current_time = 200
    capture.capture(view)
    assert [path for path, _ in capture.attach(ViewportFrame(None, 2, time_ns=200), "/Product").transforms] == [
        "/Other"
    ]


def test_hidden_products_skip_stage_reads_and_resume_with_current_calibration() -> None:
    """A hidden pane retains its product but adds no calibration work until shown."""
    view = View()
    view.read = Mock(wraps=view.read)
    capture = GizmoCapture([], {"/Cube"}, 1)
    capture.add_product("/Product")
    capture.add_product("/Hidden")
    capture.select(["/Cube"])
    capture.set_product_enabled("/Product", True)
    capture.capture(view)
    assert all(call.args[0] != ["/Hidden"] for call in view.read.call_args_list)
    assert capture.attach(ViewportFrame(None, 1, time_ns=100), "/Product").camera is not None

    capture.set_product_enabled("/Product", False)
    view.read.reset_mock()
    view.current_time = 200
    capture.capture(view)
    view.read.assert_not_called()
    assert capture.attach(ViewportFrame(None, 2, time_ns=200), "/Product").camera is None

    capture.set_product_enabled("/Product", True)
    view.values[("/Camera", "omni:xform")][12] = 10
    view.values[("/Cube", "omni:fabric:worldMatrix")][12] = 7
    view.current_time = 300
    capture.capture(view)
    frame = capture.attach(ViewportFrame(None, 3, time_ns=300), "/Product")
    assert frame.camera.view[0][3] == -10
    assert frame.transforms[0][1][12] == 7


def test_closed_products_are_removed_from_calibration() -> None:
    """Closing a pane removes its product instead of retaining hidden calibration work."""
    view = View()
    view.read = Mock(wraps=view.read)
    capture = GizmoCapture([], {"/Cube"}, 1)
    capture.add_product("/Product")
    capture.set_product_enabled("/Product", True)
    capture.capture(view)
    assert capture.attach(ViewportFrame(None, 1, time_ns=100), "/Product").camera is not None
    capture.remove_product("/Product")
    assert capture.products == []
    view.current_time = 200
    view.read.reset_mock()
    capture.capture(view)
    view.read.assert_not_called()
    assert capture.attach(ViewportFrame(None, 2, time_ns=200), "/Product").camera is None


@pytest.mark.parametrize("code", [StatusCode.NOT_FOUND, StatusCode.OUT_OF_RANGE])
def test_optional_ancestor_transform_keeps_camera_calibration(code: StatusCode) -> None:
    """Scopes or attributes unavailable at this ordinal contribute identity, not missing calibration."""
    view = View()
    view.values[("/Product", "camera")] = ["/Scope/Camera"]
    for (path, name), value in list(view.values.items()):
        if path == "/Camera":
            view.values[("/Scope/Camera", name)] = value
    original = view.read

    def read(paths, name):
        if paths == ["/Scope"]:
            raise StatusError("optional ancestor attribute", code)
        return original(paths, name)

    view.read = read
    capture = GizmoCapture(["/Product"], set(), 1)
    capture.capture(view)
    assert capture.attach(ViewportFrame(None, 1, time_ns=100), "/Product").camera is not None


def test_ancestor_storage_failure_is_not_silently_uncalibrated() -> None:
    """Report a broken ancestor read to the owner rather than quietly dropping camera metadata."""
    view = View()
    for (path, name), value in list(view.values.items()):
        if path == "/Product":
            view.values[("/Broken", name)] = value
    view.values[("/Broken", "camera")] = ["/Bad/Camera"]
    original = view.read

    def read(paths, name):
        if paths == ["/Bad"]:
            raise StatusError("ancestor storage failed", StatusCode.INTERNAL_ERROR)
        return original(paths, name)

    view.read = read
    capture = GizmoCapture(["/Broken", "/Product"], set(), 1)
    payload = capture.capture(view)
    assert "ancestor storage failed" in payload["errors"]["products"]["/Broken"]
    assert capture.attach(ViewportFrame(None, 1, time_ns=100), "/Broken").camera is None
    assert capture.attach(ViewportFrame(None, 1, time_ns=100), "/Product").camera is not None


def test_calibration_logs_changed_errors_and_separates_paths_from_products(monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep failures visible without logging on every frame or overwriting a same-named product."""
    logger = Mock()
    monkeypatch.setattr("isaacsim.application.host.impl.gizmo_capture._LOGGER", logger)
    view = View()
    capture = GizmoCapture(["/Product"], set(), 1)
    capture.select(["/Product"])
    read = view.read

    def unsupported(paths, name):
        if name == "omni:xform":
            raise StatusError("Unsupported transform", StatusCode.NOT_SUPPORTED)
        return read(paths, name)

    view.read = unsupported
    first = capture.capture(view)
    assert set(first["errors"]) == {"paths", "products"}
    assert set(first["errors"]["paths"]) == set(first["errors"]["products"]) == {"/Product"}
    assert logger.warning.call_count == 2
    capture.capture(view)
    assert logger.warning.call_count == 2
    view.read = read
    assert capture.capture(view) == {}
    view.read = unsupported
    capture.capture(view)
    assert logger.warning.call_count == 4


def test_shared_camera_calibration_reads_once_per_frame() -> None:
    """Products share lens/pose reads while keeping distinct sizes and fresh frames."""
    view = View()
    for (path, name), value in list(view.values.items()):
        if path == "/Product":
            view.values[("/Other", name)] = value
    view.values[("/Other", "resolution")] = [320, 240]
    view.read = Mock(wraps=view.read)
    capture = GizmoCapture(["/Product", "/Other"], set(), 1)
    for at, offset in ((100, 0), (200, 10)):
        view.current_time = at
        view.values[("/Camera", "omni:xform")][12] = offset
        view.read.reset_mock()
        capture.capture(view)
        for key in (
            ("/Camera", "focalLength"),
            ("/Camera", "horizontalApertureOffset"),
            ("/Camera", "omni:xform"),
            ("/Color", "sourceName"),
        ):
            assert sum(call.args == ([key[0]], key[1]) for call in view.read.call_args_list) == 1
        for product, size in (("/Product", (640, 480)), ("/Other", (320, 240))):
            frame = capture.attach(ViewportFrame(None, 1, time_ns=at), product)
            assert frame.camera.view[0][3] == -offset
            assert (frame.camera.width, frame.camera.height) == size
    assert capture.attach(ViewportFrame(None, 1, time_ns=100), "/Other").camera.view[0][3] == 0


@pytest.mark.parametrize(
    "override",
    [
        {("/Camera", "projection"): "fisheye"},
        {("/Camera", "focalLength"): 0},
        {("/Camera", "horizontalAperture"): -1},
        {("/Product", "resolution"): [0, 480]},
        {("/Camera", "horizontalApertureOffset"): 0.5},
        {("/Camera", "verticalApertureOffset"): -0.5},
        {("/Camera", "clippingRange"): [10, 1]},
        {("/Camera", "clippingRange"): [0, 100]},
    ],
    ids=["projection", "focal", "aperture", "resolution", "horizontal-offset", "vertical-offset", "inverted", "near"],
)
def test_unsupported_lens_omits_calibration_without_reporting_errors(override: dict) -> None:
    """A camera the overlay cannot describe produces no calibration and is not an error.

    Args:
        override: Camera or product values replaced in the snapshot.
    """
    view = View()
    view.values.update(override)
    capture = GizmoCapture(["/Product"], set(), 1)
    assert capture.capture(view) == {}
    assert capture.attach(ViewportFrame(None, 1, time_ns=100), "/Product").camera is None


def test_full_data_window_and_non_color_vars_keep_only_rgb_overlays() -> None:
    """A full-frame data window keeps calibration, and only LdrColor render vars receive overlays."""
    view = View()
    view.values[("/Product", "dataWindowNDC")] = [0, 0, 1, 1]
    view.values[("/Product", "orderedVars")] = ["/Depth", "/Color"]
    view.values[("/Depth", "sourceName")] = "DistanceToCamera"
    capture = GizmoCapture(["/Product"], {"/Cube"}, 1)
    capture.select(["/Cube"])
    capture.capture(view)
    frame = ViewportFrame(None, 1, time_ns=100)
    assert capture.attach(frame, "/Product", "/Color").transforms[0][0] == "/Cube"
    assert capture.attach(frame, "/Product", "/Depth").transforms == ()
    assert capture.attach(frame, "/Product", "/Depth").camera is not None


def test_group_selection_adds_the_authoring_pivot_frame() -> None:
    """Multi-prim selections contribute the authoring session's pivot, skipping singles and failures."""
    view = View()
    for path in ("/Other", "/Third"):
        view.values[(path, "omni:fabric:worldMatrix")] = np.eye(4).reshape(-1)
    authoring = Mock()
    authoring.selection_frame.side_effect = [
        {"pivot_key": "pivot:a", "matrix": np.arange(16.0)},
        ValueError("degenerate group"),
    ]
    capture = GizmoCapture(["/Product"], {"/Cube", "/Other", "/Third"}, 1, authoring)
    capture.select(["/Cube"], owner="single")
    capture.select(["/Cube", "/Other"], owner="a")
    capture.select(["/Other", "/Third"], owner="b")
    assert capture.capture(view) == {}
    assert authoring.selection_frame.call_count == 2
    first_call = authoring.selection_frame.call_args_list[0]
    assert first_call.args[0] == ["/Cube", "/Other"]
    assert set(first_call.args[1]) == {"/Cube", "/Other", "/Third"}
    transforms = dict(capture.attach(ViewportFrame(None, 1, time_ns=100), "/Product").transforms)
    assert set(transforms) == {"/Cube", "/Other", "/Third", "pivot:a"}
    assert transforms["pivot:a"] == tuple(float(value) for value in range(16))


def test_selection_and_product_registration_edges() -> None:
    """Oversized selections clear the owner's target, and product registration is idempotent."""
    capture = GizmoCapture(["/Product"], set(), 1)
    capture.select(["/Cube"], owner="a")
    capture.select([f"/Prim{index}" for index in range(129)], owner="a")
    assert capture._selections == {}
    capture.add_product("/Product")
    assert capture.products == ["/Product"]
    assert capture._disabled_products == {"/Product"}
    capture.remove_product("/Missing")
    assert capture.products == ["/Product"]


def test_capture_history_is_bounded_to_the_newest_activations() -> None:
    """Only the newest 128 activations stay available for frame attachment."""
    view = View()
    capture = GizmoCapture(["/Product"], set(), 1)
    for at in range(130):
        view.current_time = at
        capture.capture(view)
    assert capture.attach(ViewportFrame(None, 1, time_ns=0), "/Product").camera is None
    assert capture.attach(ViewportFrame(None, 1, time_ns=1), "/Product").camera is None
    assert capture.attach(ViewportFrame(None, 1, time_ns=2), "/Product").camera is not None
    assert capture.attach(ViewportFrame(None, 1, time_ns=129), "/Product").camera is not None


def test_wrapped_output_attaches_calibration_and_forwards_controls() -> None:
    """Wrapped renderer outputs annotate frames, pass missing frames through and delegate other attributes."""
    view = View()
    capture = GizmoCapture(["/Product"], {"/Cube"}, 1)
    capture.select(["/Cube"])
    capture.capture(view)
    output = Mock()
    output.read_frame.side_effect = [ViewportFrame(None, 1, time_ns=100), None]
    output.presentation = "controls"
    wrapped = capture.wrap(output, "/Product", "/Color")
    frame = wrapped.read_frame()
    assert frame.camera is not None and frame.transforms[0][0] == "/Cube"
    assert wrapped.read_frame() is None
    assert wrapped.presentation == "controls"
    assert capture.attach(None, "/Product") is None
