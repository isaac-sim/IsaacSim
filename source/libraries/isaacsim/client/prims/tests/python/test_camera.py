# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Test camera behavior."""

from typing import Any

import hypothesis
import hypothesis.extra.numpy
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Camera
from isaacsim.context.usd import UsdContext

from .fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from .fixtures import get_test_prims

"""
Utility functions.
"""


def _get_prims(context: UsdContext, populate: bool) -> Camera:
    return get_test_prims(context, Camera, "Camera", populate)


"""
Test cases.
"""


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.float32,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_focal_lengths(context: UsdContext, populate: bool, values: Any) -> None:
    """Test focal lengths.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_focal_lengths()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_focal_lengths(values)
    output = prims.get_focal_lengths()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(values, output)
    # a single value is broadcast to every camera
    prims.set_focal_lengths(np.array([2.5], dtype=np.float32))
    isaacsim_test.check_allclose(np.full((5, 1), 2.5), prims.get_focal_lengths())


@pytest.mark.parametrize("populate", [True, False])
def test_fields_of_view(context: UsdContext, populate: bool) -> None:
    """Test fields of view.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    # round-trip values
    values = np.array([[20.0], [45.0], [60.0], [90.0], [120.0]], dtype=np.float32)
    prims.set_fields_of_view(values)
    output = prims.get_fields_of_view()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(values, output, rtol=1e-4)
    # the angle follows from the focal length and aperture, so a half-width aperture ratio fixes the focal length
    apertures = prims.get_apertures()[0].numpy()
    focal_lengths = prims.get_focal_lengths().numpy()
    isaacsim_test.check_allclose(apertures / (2.0 * np.tan(np.radians(values) / 2.0)), focal_lengths, rtol=1e-4)
    # a single value is broadcast to every camera
    prims.set_fields_of_view(np.array([60.0], dtype=np.float32))
    isaacsim_test.check_allclose(np.full((5, 1), 60.0), prims.get_fields_of_view(), rtol=1e-4)
    # indices select the cameras to change
    prims.set_fields_of_view(np.array([[30.0]], dtype=np.float32), indices=wp.array([1], dtype=wp.uint32))
    expected = np.full((5, 1), 60.0)
    expected[1] = 30.0
    isaacsim_test.check_allclose(expected, prims.get_fields_of_view(), rtol=1e-4)
    # a wider aperture with the same focal length widens the angle
    prims.set_apertures(horizontal_apertures=np.array([[40.0]], dtype=np.float32))
    assert np.all(prims.get_fields_of_view().numpy() > expected)
    # the default aperture and 60 degrees give the focal length that the examples relied on
    prims.set_apertures(horizontal_apertures=np.array([[2.0955]], dtype=np.float32))
    prims.set_fields_of_view([60.0])
    isaacsim_test.check_allclose(np.full((5, 1), 1.8147562), prims.get_focal_lengths())
    # each camera pairs its own aperture with its own angle, in the order of the indices
    prims.set_apertures(horizontal_apertures=np.array([[1.0], [2.0], [3.0], [4.0], [5.0]], dtype=np.float32))
    prims.set_fields_of_view(np.array([[10.0], [100.0]], dtype=np.float32), indices=wp.array([3, 0], dtype=wp.uint32))
    angles = prims.get_fields_of_view().numpy()
    apertures = prims.get_apertures()[0].numpy()
    isaacsim_test.check_allclose(angles[[3, 0]], np.array([[10.0], [100.0]]), rtol=1e-4)
    isaacsim_test.check_allclose(
        prims.get_fields_of_view(indices=wp.array([3, 0], dtype=wp.uint32)), np.array([[10.0], [100.0]]), rtol=1e-4
    )
    isaacsim_test.check_allclose(
        angles[[1, 2, 4]],
        np.degrees(2.0 * np.arctan(apertures[[1, 2, 4]] / (2.0 * prims.get_focal_lengths().numpy()[[1, 2, 4]]))),
        rtol=1e-4,
    )
    # an empty selection writes nothing
    before = prims.get_focal_lengths().numpy().copy()
    prims.set_fields_of_view([45.0], indices=wp.array([], dtype=wp.uint32))
    isaacsim_test.check_allclose(before, prims.get_focal_lengths())
    # a non-positive aperture is rejected and leaves the focal lengths unchanged
    prims.set_apertures(horizontal_apertures=np.array([[0.0]], dtype=np.float32))
    with pytest.raises(ValueError):
        prims.set_fields_of_view([60.0])
    isaacsim_test.check_allclose(before, prims.get_focal_lengths())
    # invalid values are rejected
    for invalid in (0.0, 180.0, -10.0, float("nan")):
        with pytest.raises(ValueError):
            prims.set_fields_of_view(np.array([invalid], dtype=np.float32))
    with pytest.raises(ValueError):
        prims.set_fields_of_view(np.full((3, 1), 60.0, dtype=np.float32))
    # stored focal lengths are not validated, so the getter reports what they imply
    prims.set_apertures(horizontal_apertures=np.array([[2.0]], dtype=np.float32))
    prims.set_focal_lengths(np.array([[0.0], [-1.0], [1.0], [1.0], [1.0]], dtype=np.float32))
    angles = prims.get_fields_of_view().numpy()
    assert angles[0, 0] == pytest.approx(180.0)
    assert angles[1, 0] == pytest.approx(-90.0)
    prims.set_apertures(
        horizontal_apertures=np.array([[0.0]], dtype=np.float32), indices=wp.array([0], dtype=wp.uint32)
    )
    assert np.isnan(prims.get_fields_of_view(indices=wp.array([0], dtype=wp.uint32)).numpy()[0, 0])


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_focus_distances(context: UsdContext, populate: bool, values: Any) -> None:
    """Test focus distances.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_focus_distances()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_focus_distances(values)
    output = prims.get_focus_distances()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_fstops(context: UsdContext, populate: bool, values: Any) -> None:
    """Test fstops.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_fstops()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_fstops(values)
    output = prims.get_fstops()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    values=hypothesis.strategies.lists(
        hypothesis.strategies.sampled_from(["mono", "left", "right"]), min_size=5, max_size=5
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_stereo_roles(context: UsdContext, populate: bool, values: Any) -> None:
    """Test stereo roles.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_stereo_roles()
    assert isinstance(output, list) and len(output) == 5
    # round-trip values
    prims.set_stereo_roles(values)
    output = prims.get_stereo_roles()
    isaacsim_test.check_equal(output, values)


@hypothesis.given(
    horizontal=hypothesis.extra.numpy.arrays(
        dtype=np.float32,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(),
    ),
    vertical=hypothesis.extra.numpy.arrays(
        dtype=np.float32,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_apertures(context: UsdContext, populate: bool, horizontal: Any, vertical: Any) -> None:
    """Test apertures.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        horizontal: Horizontal values.
        vertical: Vertical values.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_apertures()
    isaacsim_test.check_array(list(output), shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_apertures(horizontal, vertical)
    output = prims.get_apertures()
    isaacsim_test.check_array(list(output), shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose([horizontal, vertical], list(output))


@hypothesis.given(
    horizontal=hypothesis.extra.numpy.arrays(
        dtype=np.float32,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(),
    ),
    vertical=hypothesis.extra.numpy.arrays(
        dtype=np.float32,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_aperture_offsets(context: UsdContext, populate: bool, horizontal: Any, vertical: Any) -> None:
    """Test aperture offsets.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        horizontal: Horizontal values.
        vertical: Vertical values.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_aperture_offsets()
    isaacsim_test.check_array(list(output), shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_aperture_offsets(horizontal, vertical)
    output = prims.get_aperture_offsets()
    isaacsim_test.check_array(list(output), shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose([horizontal, vertical], list(output))


@hypothesis.given(
    projections=hypothesis.strategies.lists(
        hypothesis.strategies.sampled_from(["perspective", "orthographic"]), min_size=5, max_size=5
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_projections(context: UsdContext, populate: bool, projections: Any) -> None:
    """Test projections.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        projections: Projections values.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_projections()
    assert isinstance(output, list) and len(output) == 5
    # round-trip values
    prims.set_projections(projections)
    output = prims.get_projections()
    isaacsim_test.check_equal(output, projections)


@hypothesis.given(
    near=hypothesis.extra.numpy.arrays(
        dtype=np.float32,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(min_value=0.01, max_value=1.0),
    ),
    far=hypothesis.extra.numpy.arrays(
        dtype=np.float32,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(min_value=10.0, max_value=10000.0),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_clipping_ranges(context: UsdContext, populate: bool, near: Any, far: Any) -> None:
    """Test clipping ranges.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        near: Near values.
        far: Far values.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_clipping_ranges()
    isaacsim_test.check_array(list(output), shape=(5, 1), dtype=wp.float64)
    # round-trip values
    prims.set_clipping_ranges(near, far)
    output = prims.get_clipping_ranges()
    isaacsim_test.check_array(list(output), shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose([near, far], list(output))


@hypothesis.given(
    open_times=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
    close_times=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_shutter_times(context: UsdContext, populate: bool, open_times: Any, close_times: Any) -> None:
    """Test shutter times.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        open_times: Open times in seconds.
        close_times: Close times in seconds.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_shutter_times()
    isaacsim_test.check_array(list(output), shape=(5, 1), dtype=wp.float64)
    # round-trip values
    prims.set_shutter_times(open_times, close_times)
    output = prims.get_shutter_times()
    isaacsim_test.check_array(list(output), shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose([open_times, close_times], list(output))


@pytest.mark.parametrize("populate", [True, False])
@pytest.mark.parametrize("mode", ["horizontal", "vertical"])
def test_enforce_square_pixels(context: UsdContext, populate: bool, mode: Any) -> None:
    """Test enforce square pixels.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        mode: Operating mode.
    """
    prims = _get_prims(context, populate)
    # 1920x1080, as (width, height) like render product resolutions - aspect ratio width/height = 16/9
    prims.set_apertures(np.full((5, 1), 36.0), np.full((5, 1), 24.0))
    prims.enforce_square_pixels(np.full((5, 2), [1920.0, 1080.0]), modes=mode)
    horizontal, vertical = prims.get_apertures()
    if mode == "horizontal":
        # vertical adjusted: horizontal / aspect = 36 / (16/9) = 20.25
        isaacsim_test.check_allclose(horizontal.numpy(), np.full((5, 1), 36.0))
        isaacsim_test.check_allclose(vertical.numpy(), np.full((5, 1), 20.25))
    else:
        # horizontal adjusted: vertical * aspect = 24 * (16/9) ≈ 42.667
        isaacsim_test.check_allclose(vertical.numpy(), np.full((5, 1), 24.0))
        isaacsim_test.check_allclose(horizontal.numpy(), np.full((5, 1), 128.0 / 3.0))


def test_enforce_square_pixels_validation(context: UsdContext) -> None:
    """Test that invalid modes are rejected before any aperture changes, and that only the selected cameras change.

    Args:
        context: Simulation context used by the test.
    """
    prims = Camera.define(context, [f"/World/Prim{index}" for index in range(5)])
    prims.set_apertures(np.full((5, 1), 36.0), np.full((5, 1), 24.0))
    # a single pair applies to every selected camera, with one mode per camera
    prims.enforce_square_pixels([1920.0, 1080.0], modes=["horizontal", "vertical"], indices=[1, 3])
    horizontal, vertical = prims.get_apertures()
    isaacsim_test.check_allclose(horizontal.numpy().ravel(), np.array([36.0, 36.0, 36.0, 128.0 / 3.0, 36.0]))
    isaacsim_test.check_allclose(vertical.numpy().ravel(), np.array([24.0, 20.25, 24.0, 24.0, 24.0]))
    # invalid modes, or mode counts, change no aperture
    with pytest.raises(ValueError, match="'diagonal'"):
        prims.enforce_square_pixels([1080.0, 1080.0], modes=["horizontal", "diagonal"] + ["vertical"] * 3)
    with pytest.raises(ValueError):
        prims.enforce_square_pixels([1080.0, 1080.0], modes=["horizontal", "vertical"])
    with pytest.raises(ValueError):
        prims.enforce_square_pixels([1080.0, 1080.0], modes=[])
    isaacsim_test.check_allclose(horizontal, prims.get_apertures()[0])
    isaacsim_test.check_allclose(vertical, prims.get_apertures()[1])
    # an empty selection changes nothing, and does not check the number of modes against it
    prims.enforce_square_pixels([1080.0, 1080.0], indices=[])
    prims.enforce_square_pixels([1080.0, 1080.0], modes=["horizontal", "vertical"], indices=[])
    isaacsim_test.check_allclose(vertical, prims.get_apertures()[1])


def test_clipping_ranges_indices(context: UsdContext) -> None:
    """Test that one clipping distance is replaced while the other is kept, for the selected cameras only.

    Args:
        context: Simulation context used by the test.
    """
    prims = Camera.define(context, [f"/World/Prim{index}" for index in range(3)])
    prims.set_clipping_ranges([[0.1]], [[100.0]])
    prims.set_clipping_ranges(near_distances=[[0.5], [0.7]], indices=[0, 2])
    prims.set_clipping_ranges(far_distances=[[50.0]], indices=[1])
    near, far = prims.get_clipping_ranges()
    isaacsim_test.check_array([near, far], shape=(3, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(near.numpy().ravel(), np.array([0.5, 0.1, 0.7]), rtol=1e-6)
    isaacsim_test.check_allclose(far.numpy().ravel(), np.array([100.0, 50.0, 100.0]), rtol=1e-6)
    near, far = prims.get_clipping_ranges(indices=[1])
    isaacsim_test.check_allclose(far.numpy(), np.array([[50.0]]), rtol=1e-6)
    # an empty selection changes nothing
    prims.set_clipping_ranges(near_distances=[[9.0]], indices=[])
    isaacsim_test.check_allclose(prims.get_clipping_ranges()[0].numpy().ravel(), np.array([0.5, 0.1, 0.7]), rtol=1e-6)


def test_are_of_type(context: UsdContext) -> None:
    """Test are of type.

    Args:
        context: Simulation context used by the test.
    """
    type_names = ["Camera", "Xform", "Scope"]
    for index, type_name in enumerate(type_names):
        context.define_prim(f"/World/Prim{index}", type_name)
    paths = [f"/World/Prim{index}" for index in range(len(type_names))]
    # boolean flags are reported per prim, in the order the paths were given
    output = Camera.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(len(type_names), 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([1, 0, 0], dtype=np.bool_).reshape(-1, 1), output)
    # regular expressions are expanded against the context
    isaacsim_test.check_array(Camera.are_of_type(context, "/World/Prim.*"), shape=(len(type_names), 1), dtype=wp.bool)
    # non-existing prims
    with pytest.raises(RuntimeError):
        Camera.are_of_type(context, "/World/NonExistent")


def test_define(context: UsdContext) -> None:
    """Test defining new prims, and wrapping existing prims only.

    Args:
        context: Simulation context used by the test.
    """
    paths = [f"/World/Prim{index}" for index in range(5)]
    # the constructor only wraps existing prims
    with pytest.raises(RuntimeError):
        Camera(context, paths)
    # non-existing paths are defined and wrapped
    prims = Camera.define(context, paths)
    assert isinstance(prims, Camera)
    isaacsim_test.check_equal(paths, prims.paths)
    isaacsim_test.check_equal(["Camera"] * 5, prims.get_type_name())
    # existing prims can be wrapped, but not defined again
    isaacsim_test.check_equal(paths, Camera(context, "/World/Prim.*").paths)
    with pytest.raises(RuntimeError):
        Camera.define(context, paths[0])
    # existing prims of another type are not wrapped
    context.define_prim("/World/Scope", "Scope")
    with pytest.raises(RuntimeError):
        Camera(context, "/World/Scope")
