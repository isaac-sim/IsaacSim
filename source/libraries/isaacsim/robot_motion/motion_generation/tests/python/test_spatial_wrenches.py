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

"""Storage and constructor contracts for spatial forces and moments."""

from __future__ import annotations

import pytest
import warp as wp
from isaacsim.robot_motion.motion_generation import RobotSpec, SpatialState, combine_robot_states


def test_from_name_preserves_independent_subsets_and_site_order() -> None:
    """Each quantity has its own valid sites, sorted into the declared space."""
    state = SpatialState.from_name(
        ["left", "right", "base"],
        forces=(["right", "left"], wp.array([[2.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")),
        moments=(["base"], wp.array([[0.0, 0.0, 3.0]], dtype=wp.float32, device="cpu")),
        force_positions=(["left"], wp.array([[0.0, 0.25, 0.0]], dtype=wp.float32, device="cpu")),
    )
    assert state.force_names == ["left", "right"]
    assert state.force_indices.numpy().tolist() == [0, 1]
    assert state.forces.numpy().tolist() == [[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]
    assert state.moment_names == ["base"]
    assert state.moment_indices.numpy().tolist() == [2]
    assert state.moments.numpy().tolist() == [[0.0, 0.0, 3.0]]
    assert state.force_position_names == ["left"]
    assert state.force_position_indices.numpy().tolist() == [0]
    assert state.force_positions.numpy().tolist() == [[0.0, 0.25, 0.0]]
    assert state.valid_array.numpy().tolist() == [
        [False, False, False, False, True, False, True],
        [False, False, False, False, True, False, False],
        [False, False, False, False, False, True, False],
    ]
    assert state.positions is None
    assert state.angular_velocities is None


def test_from_index_stores_all_new_fields() -> None:
    """Index-based selections use the same data and validity layout."""
    indices = wp.array([1, 0], dtype=wp.int32, device="cpu")
    values = wp.array([[2.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=wp.float64, device="cpu")
    state = SpatialState.from_index(
        ["left", "right"], forces=(indices, values), moments=(indices, values), force_positions=(indices, values)
    )
    assert state.force_names == state.moment_names == state.force_position_names == ["left", "right"]
    for data in [state.forces, state.moments, state.force_positions]:
        assert data.dtype is wp.float32
        assert data.numpy().tolist() == [[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]
    assert state.valid_array.numpy()[:, 4:].all()
    assert not state.valid_array.numpy()[:, :4].any()


@pytest.mark.parametrize("field", ["forces", "moments", "force_positions"])
def test_new_quantities_can_be_supplied_individually(field: str) -> None:
    """Partial states can contain only one of the new quantities."""
    values = wp.zeros((1, 3), device="cpu")
    state = SpatialState.from_name(["tool"], **{field: (["tool"], values)})
    assert getattr(state, field) is not None
    for other in {"forces", "moments", "force_positions"} - {field}:
        assert getattr(state, other) is None


def test_omitted_application_position_differs_from_explicit_zero() -> None:
    """An omitted application position is absent; an explicit zero vector is valid data."""
    force = wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")
    implicit = SpatialState.from_name(["tool"], forces=(["tool"], force))
    explicit = SpatialState.from_name(
        ["tool"], forces=(["tool"], force), force_positions=(["tool"], wp.zeros((1, 3), device="cpu"))
    )
    assert implicit.force_positions is None
    assert implicit.force_position_names == []
    assert implicit.force_position_indices.numpy().tolist() == []
    assert explicit.force_positions.numpy().tolist() == [[0.0, 0.0, 0.0]]
    assert not implicit.valid_array.numpy()[0, 6]
    assert explicit.valid_array.numpy()[0, 6]


def test_offset_force_does_not_modify_supplied_moment() -> None:
    """Store the application point and torque without computing a resultant moment."""
    state = SpatialState.from_name(
        ["tool"],
        positions=(["tool"], wp.array([[10.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")),
        forces=(["tool"], wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")),
        moments=(["tool"], wp.zeros((1, 3), device="cpu")),
        force_positions=(["tool"], wp.array([[10.0, 0.25, 0.0]], dtype=wp.float32, device="cpu")),
    )
    assert state.moments.numpy().tolist() == [[0.0, 0.0, 0.0]]
    assert state.force_positions.numpy().tolist() == [[10.0, 0.25, 0.0]]
    assert state.valid_array.numpy()[0, 5]


def test_raw_constructor_retains_warp_buffers_on_their_device() -> None:
    """Explicit raw arrays and the seven-column validity buffer are retained."""
    for device in wp.get_devices():
        forces = wp.ones((1, 3), device=device)
        moments = wp.zeros((1, 3), device=device)
        points = wp.zeros((1, 3), device=device)
        valid = wp.array([[False, False, False, False, True, True, True]], dtype=wp.bool, device=device)
        state = SpatialState(
            ["tool"],
            wp.zeros((1, 3), device=device),
            wp.zeros((1, 3), device=device),
            wp.zeros((1, 4), device=device),
            wp.zeros((1, 3), device=device),
            forces,
            moments,
            points,
            valid,
        )
        assert state.force_data is forces
        assert state.moment_data is moments
        assert state.force_position_data is points
        assert state.valid_array is valid
        assert state.forces.numpy().tolist() == [[1.0, 1.0, 1.0]]


def test_raw_constructor_requires_seven_validity_columns() -> None:
    """A four-column mask is rejected rather than silently expanded."""
    with pytest.raises(ValueError, match=r"shape \(N, 7\)"):
        SpatialState(
            ["tool"],
            wp.zeros((1, 3), device="cpu"),
            wp.zeros((1, 3), device="cpu"),
            wp.zeros((1, 4), device="cpu"),
            wp.zeros((1, 3), device="cpu"),
            wp.zeros((1, 3), device="cpu"),
            wp.zeros((1, 3), device="cpu"),
            wp.zeros((1, 3), device="cpu"),
            wp.zeros((1, 4), dtype=wp.bool, device="cpu"),
        )


def test_convenience_constructors_accept_all_quantities_positionally() -> None:
    """Forces, moments, and application positions follow the same calling convention."""
    values = wp.zeros((1, 3), device="cpu")
    named = SpatialState.from_name(
        ["tool"], None, None, None, None, (["tool"], values), (["tool"], values), (["tool"], values)
    )
    indices = wp.array([0], dtype=wp.int32, device="cpu")
    indexed = SpatialState.from_index(
        ["tool"], None, None, None, None, (indices, values), (indices, values), (indices, values)
    )
    for state in [named, indexed]:
        assert state.force_names == state.moment_names == state.force_position_names == ["tool"]
        assert state.valid_array.numpy().tolist() == [[False, False, False, False, True, True, True]]


@pytest.mark.parametrize("field", ["forces", "moments", "force_positions"])
def test_named_wrench_input_validation(field: str) -> None:
    """All new quantities validate names, row counts, XYZ shape, and floating-point dtype."""
    bad_inputs = [
        (["missing"], wp.zeros((1, 3), device="cpu")),
        (["tool", "tool"], wp.zeros((2, 3), device="cpu")),
        (["tool"], wp.zeros((2, 3), device="cpu")),
        (["tool"], wp.zeros((1, 2), device="cpu")),
        (["tool"], wp.zeros(3, device="cpu")),
        (["tool"], wp.zeros((1, 3), dtype=wp.int32, device="cpu")),
    ]
    for value in bad_inputs:
        with pytest.raises(ValueError):
            SpatialState.from_name(["tool"], **{field: value})


@pytest.mark.parametrize("field", ["forces", "moments", "force_positions"])
def test_indexed_wrench_input_validation(field: str) -> None:
    """New index-based inputs reject invalid selection and data arrays."""
    bad_inputs = [
        (wp.array([-1], dtype=wp.int32, device="cpu"), wp.zeros((1, 3), device="cpu")),
        (wp.array([1], dtype=wp.int32, device="cpu"), wp.zeros((1, 3), device="cpu")),
        (wp.array([0, 0], dtype=wp.int32, device="cpu"), wp.zeros((2, 3), device="cpu")),
        (wp.array([0], dtype=wp.int32, device="cpu"), wp.zeros((1, 2), device="cpu")),
        (wp.array([0], dtype=wp.int32, device="cpu"), wp.zeros((1, 3), dtype=wp.int32, device="cpu")),
    ]
    for value in bad_inputs:
        with pytest.raises(ValueError):
            SpatialState.from_index(["tool"], **{field: value})


@pytest.mark.parametrize(
    "field",
    [
        "position_data",
        "linear_velocity_data",
        "orientation_data",
        "angular_velocity_data",
        "force_data",
        "moment_data",
        "force_position_data",
    ],
)
def test_raw_arrays_use_the_same_validation(field: str) -> None:
    """Every raw data array is required and follows the same dtype and shape checks."""
    arrays = {
        "position_data": wp.zeros((1, 3), device="cpu"),
        "linear_velocity_data": wp.zeros((1, 3), device="cpu"),
        "orientation_data": wp.zeros((1, 4), device="cpu"),
        "angular_velocity_data": wp.zeros((1, 3), device="cpu"),
        "force_data": wp.zeros((1, 3), device="cpu"),
        "moment_data": wp.zeros((1, 3), device="cpu"),
        "force_position_data": wp.zeros((1, 3), device="cpu"),
        "valid_array": wp.zeros((1, 7), dtype=wp.bool, device="cpu"),
    }
    width = 4 if field == "orientation_data" else 3
    for invalid in [
        None,
        wp.zeros((1, width), dtype=wp.float64, device="cpu"),
        wp.zeros((2, width), device="cpu"),
        wp.zeros((1, 2), device="cpu"),
    ]:
        with pytest.raises(ValueError, match=field):
            SpatialState(["tool"], **(arrays | {field: invalid}))
    del arrays[field]
    with pytest.raises(TypeError, match=field):
        SpatialState(["tool"], **arrays)


def test_empty_state_requires_a_quantity() -> None:
    """Named and indexed constructors still reject states with no values."""
    with pytest.raises(ValueError, match="At least one spatial quantity"):
        SpatialState.from_name(["tool"])
    with pytest.raises(ValueError, match="At least one spatial quantity"):
        SpatialState.from_index(["tool"])


def test_existing_helpers_and_pose_combination_still_work() -> None:
    """The expanded validity layout preserves existing pose-only operations."""
    spec = RobotSpec(site_space=["tool"])
    first = spec.spatial_state(positions=wp.zeros((1, 3), device="cpu"), as_robot_state=True)
    second = spec.spatial_state(orientations=wp.zeros((1, 4), device="cpu"), as_robot_state=True)
    combined = combine_robot_states(first, second)
    assert combined is not None
    assert combined.sites.position_names == combined.sites.orientation_names == ["tool"]
    assert combined.sites.forces is None


def test_spatial_helper_uses_shared_names_for_wrenches() -> None:
    """All supplied quantities use shared names and can produce a RobotState."""
    spec = RobotSpec(site_space=["left", "right", "base"])
    forces = wp.array([[2.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")
    state = spec.spatial_state(
        names=["right", "left"],
        forces=forces,
        moments=wp.zeros((2, 3), device="cpu"),
        force_positions=wp.zeros((2, 3), device="cpu"),
        as_robot_state=True,
    )
    assert state.robot_spec is spec
    assert state.sites.force_names == state.sites.moment_names == state.sites.force_position_names == ["left", "right"]
    assert state.sites.forces.numpy().tolist() == [[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]
    assert state.sites.moments.numpy().tolist() == [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
    assert state.sites.positions is None


def test_spatial_helper_uses_spec_order_when_names_are_omitted() -> None:
    """Bare arrays cover the complete site space in declaration order."""
    spec = RobotSpec(site_space=["right", "left"])
    values = wp.array([[2.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")
    state = spec.spatial_state(forces=values, moments=values, force_positions=values)
    assert state.force_names == state.moment_names == state.force_position_names == ["right", "left"]
    assert state.forces.numpy().tolist() == values.numpy().tolist()
    assert state.moments.numpy().tolist() == values.numpy().tolist()
    assert state.force_positions.numpy().tolist() == values.numpy().tolist()


def test_spatial_helper_accepts_independent_field_selections() -> None:
    """Pose, twist, and wrench quantities can each select different sites."""
    spec = RobotSpec(site_space=["left", "right", "base"])
    values = wp.ones((1, 3), device="cpu")
    state = spec.spatial_state(
        positions=(["base"], values),
        angular_velocities=(["right"], values),
        forces=(["left"], values),
        moments=(["right"], values),
        force_positions=(["base"], values),
    )
    assert state.position_names == ["base"]
    assert state.angular_velocity_names == ["right"]
    assert state.force_names == ["left"]
    assert state.moment_names == ["right"]
    assert state.force_position_names == ["base"]


@pytest.mark.parametrize("field", ["forces", "moments", "force_positions"])
def test_helper_validates_new_field_selections(field: str) -> None:
    """New fields follow the same selection rules as the existing fields."""
    spec = RobotSpec(site_space=["left", "right"])
    values = wp.zeros((1, 3), device="cpu")
    with pytest.raises(ValueError, match="Shared names"):
        spec.spatial_state(names=["left"], **{field: (["left"], values)})
    with pytest.raises(ValueError, match="same length"):
        spec.spatial_state(**{field: values})
    with pytest.raises(ValueError, match="spatial space"):
        spec.spatial_state(names=["missing"], **{field: values})


def test_combine_preserves_all_quantities_without_reducing_moments() -> None:
    """Complementary fields merge without modifying supplied torque or application points."""
    spec = RobotSpec(site_space=["tool"])
    first = spec.spatial_state(
        positions=wp.array([[10.0, 0.0, 0.0]], dtype=wp.float32, device="cpu"),
        linear_velocities=wp.zeros((1, 3), device="cpu"),
        forces=wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu"),
        as_robot_state=True,
    )
    second = spec.spatial_state(
        orientations=wp.array([[1.0, 0.0, 0.0, 0.0]], dtype=wp.float32, device="cpu"),
        angular_velocities=wp.ones((1, 3), device="cpu"),
        moments=wp.zeros((1, 3), device="cpu"),
        force_positions=wp.array([[10.0, 0.25, 0.0]], dtype=wp.float32, device="cpu"),
        as_robot_state=True,
    )
    for left, right in [(first, second), (second, first)]:
        combined = combine_robot_states(left, right)
        assert combined is not None
        assert combined.sites.valid_array.numpy().tolist() == [[True] * 7]
        assert combined.sites.positions.numpy().tolist() == [[10.0, 0.0, 0.0]]
        assert combined.sites.orientations.numpy().tolist() == [[1.0, 0.0, 0.0, 0.0]]
        assert combined.sites.linear_velocities.numpy().tolist() == [[0.0, 0.0, 0.0]]
        assert combined.sites.angular_velocities.numpy().tolist() == [[1.0, 1.0, 1.0]]
        assert combined.sites.forces.numpy().tolist() == [[1.0, 0.0, 0.0]]
        assert combined.sites.moments.numpy().tolist() == [[0.0, 0.0, 0.0]]
        assert combined.sites.force_positions.numpy().tolist() == [[10.0, 0.25, 0.0]]
    assert first.sites.moments is None
    assert second.sites.forces is None


@pytest.mark.parametrize(
    "field,width",
    [
        ("positions", 3),
        ("orientations", 4),
        ("linear_velocities", 3),
        ("angular_velocities", 3),
        ("forces", 3),
        ("moments", 3),
        ("force_positions", 3),
    ],
)
def test_combine_merges_disjoint_sites_and_rejects_overlap(field: str, width: int) -> None:
    """Every quantity has identical disjoint-selection and overlap behavior."""
    spec = RobotSpec(site_space=["left", "right"])
    first = spec.spatial_state(names=["left"], **{field: wp.ones((1, width), device="cpu")}, as_robot_state=True)
    second = spec.spatial_state(
        names=["right"], **{field: wp.array([[2.0] * width], dtype=wp.float32, device="cpu")}, as_robot_state=True
    )
    for left, right in [(first, second), (second, first)]:
        combined = combine_robot_states(left, right)
        assert combined is not None
        assert getattr(combined.sites, field).numpy().tolist() == [[1.0] * width, [2.0] * width]
    assert combine_robot_states(first, first) is None


def test_combine_preserves_wrench_only_state_when_other_substate_is_absent() -> None:
    """Missing spatial data does not discard the other state's wrench fields."""
    spec = RobotSpec(site_space=["tool"])
    first = spec.spatial_state(forces=wp.ones((1, 3), device="cpu"), as_robot_state=True)
    second = spec.state()
    assert combine_robot_states(first, second).sites is first.sites
    assert combine_robot_states(second, first).sites is first.sites
    other_spec = RobotSpec(site_space=["other_tool"])
    assert combine_robot_states(first, other_spec.state()) is None


def test_combine_preserves_raw_field_devices() -> None:
    """Combined buffers stay on the first input's devices for all fields."""
    spec = RobotSpec(site_space=["tool"])
    field_names = [
        "position_data",
        "linear_velocity_data",
        "orientation_data",
        "angular_velocity_data",
        "force_data",
        "moment_data",
        "force_position_data",
    ]
    for device in wp.get_devices():
        fields = {name: wp.zeros((1, 4 if name == "orientation_data" else 3), device=device) for name in field_names}
        first = SpatialState(
            spec.site_space,
            **fields,
            valid_array=wp.array([[False, False, False, False, True, False, False]], dtype=wp.bool, device=device),
        )
        second = SpatialState(
            spec.site_space,
            **fields,
            valid_array=wp.array([[False, False, False, False, False, True, True]], dtype=wp.bool, device=device),
        )
        combined = combine_robot_states(spec.state(sites=first), spec.state(sites=second))
        assert combined is not None
        for name in field_names:
            assert getattr(combined.sites, name).device == device
        assert combined.sites.valid_array.device == device


def test_combination_preserves_xyzw_orientations() -> None:
    """Combine complementary site fields without changing quaternion components."""
    spec = RobotSpec(site_space=["tool"])
    first = spec.spatial_state(positions=wp.zeros((1, 3), dtype=wp.float32, device="cpu"), as_robot_state=True)
    second = spec.spatial_state(
        orientations=wp.array([[0.1, 0.2, 0.3, 0.9]], dtype=wp.float32, device="cpu"), as_robot_state=True
    )
    result = combine_robot_states(first, second)
    assert result.sites.orientations.numpy().tolist() == second.sites.orientations.numpy().tolist()
