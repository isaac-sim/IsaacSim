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

from functools import partialmethod

import omni.kit.test
import warp as wp
from isaacsim.robot_motion.experimental.motion_generation import RobotSpec, SpatialState, combine_robot_states


class TestSpatialWrenches(omni.kit.test.AsyncTestCase):

    def test_from_name_preserves_independent_subsets_and_site_order(self) -> None:
        """Each quantity has its own valid sites, sorted into the declared space."""
        state = SpatialState.from_name(
            ["left", "right", "base"],
            forces=(["right", "left"], wp.array([[2.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")),
            moments=(["base"], wp.array([[0.0, 0.0, 3.0]], dtype=wp.float32, device="cpu")),
            force_positions=(["left"], wp.array([[0.0, 0.25, 0.0]], dtype=wp.float32, device="cpu")),
        )
        self.assertEqual(state.force_names, ["left", "right"])
        self.assertEqual(state.force_indices.numpy().tolist(), [0, 1])
        self.assertEqual(state.forces.numpy().tolist(), [[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
        self.assertEqual(state.moment_names, ["base"])
        self.assertEqual(state.moment_indices.numpy().tolist(), [2])
        self.assertEqual(state.moments.numpy().tolist(), [[0.0, 0.0, 3.0]])
        self.assertEqual(state.force_position_names, ["left"])
        self.assertEqual(state.force_position_indices.numpy().tolist(), [0])
        self.assertEqual(state.force_positions.numpy().tolist(), [[0.0, 0.25, 0.0]])
        self.assertEqual(
            state.valid_array.numpy().tolist(),
            [
                [False, False, False, False, True, False, True],
                [False, False, False, False, True, False, False],
                [False, False, False, False, False, True, False],
            ],
        )
        self.assertIsNone(state.positions)
        self.assertIsNone(state.angular_velocities)

    def test_from_index_stores_all_new_fields(self) -> None:
        """Index-based selections use the same data and validity layout."""
        indices = wp.array([1, 0], dtype=wp.int32, device="cpu")
        values = wp.array([[2.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=wp.float64, device="cpu")
        state = SpatialState.from_index(
            ["left", "right"], forces=(indices, values), moments=(indices, values), force_positions=(indices, values)
        )
        self.assertTrue(state.force_names == state.moment_names == state.force_position_names == ["left", "right"])
        for data in [state.forces, state.moments, state.force_positions]:
            self.assertIs(data.dtype, wp.float32)
            self.assertEqual(data.numpy().tolist(), [[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
        self.assertTrue(state.valid_array.numpy()[:, 4:].all())
        self.assertFalse(state.valid_array.numpy()[:, :4].any())

    def _check_new_quantities_can_be_supplied_individually(self, field: str) -> None:
        """Partial states can contain only one of the new quantities."""
        values = wp.zeros((1, 3), device="cpu")
        state = SpatialState.from_name(["tool"], **{field: (["tool"], values)})
        self.assertIsNotNone(getattr(state, field))
        for other in {"forces", "moments", "force_positions"} - {field}:
            self.assertIsNone(getattr(state, other))

    test_new_quantities_can_be_supplied_individually_forces = partialmethod(
        _check_new_quantities_can_be_supplied_individually, "forces"
    )
    test_new_quantities_can_be_supplied_individually_moments = partialmethod(
        _check_new_quantities_can_be_supplied_individually, "moments"
    )
    test_new_quantities_can_be_supplied_individually_force_positions = partialmethod(
        _check_new_quantities_can_be_supplied_individually, "force_positions"
    )

    def test_omitted_application_position_differs_from_explicit_zero(self) -> None:
        """An omitted application position is absent; an explicit zero vector is valid data."""
        force = wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")
        implicit = SpatialState.from_name(["tool"], forces=(["tool"], force))
        explicit = SpatialState.from_name(
            ["tool"], forces=(["tool"], force), force_positions=(["tool"], wp.zeros((1, 3), device="cpu"))
        )
        self.assertIsNone(implicit.force_positions)
        self.assertEqual(implicit.force_position_names, [])
        self.assertEqual(implicit.force_position_indices.numpy().tolist(), [])
        self.assertEqual(explicit.force_positions.numpy().tolist(), [[0.0, 0.0, 0.0]])
        self.assertFalse(implicit.valid_array.numpy()[0, 6])
        self.assertTrue(explicit.valid_array.numpy()[0, 6])

    def test_offset_force_does_not_modify_supplied_moment(self) -> None:
        """Store the application point and torque without computing a resultant moment."""
        state = SpatialState.from_name(
            ["tool"],
            positions=(["tool"], wp.array([[10.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")),
            forces=(["tool"], wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")),
            moments=(["tool"], wp.zeros((1, 3), device="cpu")),
            force_positions=(["tool"], wp.array([[10.0, 0.25, 0.0]], dtype=wp.float32, device="cpu")),
        )
        self.assertEqual(state.moments.numpy().tolist(), [[0.0, 0.0, 0.0]])
        self.assertEqual(state.force_positions.numpy().tolist(), [[10.0, 0.25, 0.0]])
        self.assertTrue(state.valid_array.numpy()[0, 5])

    def test_raw_constructor_retains_warp_buffers_on_their_device(self) -> None:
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
            self.assertIs(state.force_data, forces)
            self.assertIs(state.moment_data, moments)
            self.assertIs(state.force_position_data, points)
            self.assertIs(state.valid_array, valid)
            self.assertEqual(state.forces.numpy().tolist(), [[1.0, 1.0, 1.0]])

    def test_raw_constructor_requires_seven_validity_columns(self) -> None:
        """A four-column mask is rejected rather than silently expanded."""
        with self.assertRaisesRegex(ValueError, r"shape \(N, 7\)"):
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

    def test_convenience_constructors_accept_all_quantities_positionally(self) -> None:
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
            self.assertTrue(state.force_names == state.moment_names == state.force_position_names == ["tool"])
            self.assertEqual(state.valid_array.numpy().tolist(), [[False, False, False, False, True, True, True]])

    def _check_named_wrench_input_validation(self, field: str) -> None:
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
            with self.assertRaises(ValueError):
                SpatialState.from_name(["tool"], **{field: value})

    test_named_wrench_input_validation_forces = partialmethod(_check_named_wrench_input_validation, "forces")
    test_named_wrench_input_validation_moments = partialmethod(_check_named_wrench_input_validation, "moments")
    test_named_wrench_input_validation_force_positions = partialmethod(
        _check_named_wrench_input_validation, "force_positions"
    )

    def _check_indexed_wrench_input_validation(self, field: str) -> None:
        """New index-based inputs reject invalid selection and data arrays."""
        bad_inputs = [
            (wp.array([-1], dtype=wp.int32, device="cpu"), wp.zeros((1, 3), device="cpu")),
            (wp.array([1], dtype=wp.int32, device="cpu"), wp.zeros((1, 3), device="cpu")),
            (wp.array([0, 0], dtype=wp.int32, device="cpu"), wp.zeros((2, 3), device="cpu")),
            (wp.array([0], dtype=wp.int32, device="cpu"), wp.zeros((1, 2), device="cpu")),
            (wp.array([0], dtype=wp.int32, device="cpu"), wp.zeros((1, 3), dtype=wp.int32, device="cpu")),
        ]
        for value in bad_inputs:
            with self.assertRaises(ValueError):
                SpatialState.from_index(["tool"], **{field: value})

    test_indexed_wrench_input_validation_forces = partialmethod(_check_indexed_wrench_input_validation, "forces")
    test_indexed_wrench_input_validation_moments = partialmethod(_check_indexed_wrench_input_validation, "moments")
    test_indexed_wrench_input_validation_force_positions = partialmethod(
        _check_indexed_wrench_input_validation, "force_positions"
    )

    def _check_raw_arrays_use_the_same_validation(self, field: str) -> None:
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
            with self.assertRaisesRegex(ValueError, field):
                SpatialState(["tool"], **(arrays | {field: invalid}))
        del arrays[field]
        with self.assertRaisesRegex(TypeError, field):
            SpatialState(["tool"], **arrays)

    test_raw_arrays_use_the_same_validation_position_data = partialmethod(
        _check_raw_arrays_use_the_same_validation, "position_data"
    )
    test_raw_arrays_use_the_same_validation_linear_velocity_data = partialmethod(
        _check_raw_arrays_use_the_same_validation, "linear_velocity_data"
    )
    test_raw_arrays_use_the_same_validation_orientation_data = partialmethod(
        _check_raw_arrays_use_the_same_validation, "orientation_data"
    )
    test_raw_arrays_use_the_same_validation_angular_velocity_data = partialmethod(
        _check_raw_arrays_use_the_same_validation, "angular_velocity_data"
    )
    test_raw_arrays_use_the_same_validation_force_data = partialmethod(
        _check_raw_arrays_use_the_same_validation, "force_data"
    )
    test_raw_arrays_use_the_same_validation_moment_data = partialmethod(
        _check_raw_arrays_use_the_same_validation, "moment_data"
    )
    test_raw_arrays_use_the_same_validation_force_position_data = partialmethod(
        _check_raw_arrays_use_the_same_validation, "force_position_data"
    )

    def test_empty_state_requires_a_quantity(self) -> None:
        """Named and indexed constructors still reject states with no values."""
        with self.assertRaisesRegex(ValueError, "At least one spatial quantity"):
            SpatialState.from_name(["tool"])
        with self.assertRaisesRegex(ValueError, "At least one spatial quantity"):
            SpatialState.from_index(["tool"])

    def test_existing_helpers_and_pose_combination_still_work(self) -> None:
        """The expanded validity layout preserves existing pose-only operations."""
        spec = RobotSpec(site_space=["tool"])
        first = spec.spatial_state(positions=wp.zeros((1, 3), device="cpu"), as_robot_state=True)
        second = spec.spatial_state(orientations=wp.zeros((1, 4), device="cpu"), as_robot_state=True)
        combined = combine_robot_states(first, second)
        self.assertIsNotNone(combined)
        self.assertTrue(combined.sites.position_names == combined.sites.orientation_names == ["tool"])
        self.assertIsNone(combined.sites.forces)

    def test_spatial_helper_uses_shared_names_for_wrenches(self) -> None:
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
        self.assertIs(state.robot_spec, spec)
        self.assertTrue(
            state.sites.force_names == state.sites.moment_names == state.sites.force_position_names == ["left", "right"]
        )
        self.assertEqual(state.sites.forces.numpy().tolist(), [[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
        self.assertEqual(state.sites.moments.numpy().tolist(), [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
        self.assertIsNone(state.sites.positions)

    def test_spatial_helper_uses_spec_order_when_names_are_omitted(self) -> None:
        """Bare arrays cover the complete site space in declaration order."""
        spec = RobotSpec(site_space=["right", "left"])
        values = wp.array([[2.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")
        state = spec.spatial_state(forces=values, moments=values, force_positions=values)
        self.assertTrue(state.force_names == state.moment_names == state.force_position_names == ["right", "left"])
        self.assertEqual(state.forces.numpy().tolist(), values.numpy().tolist())
        self.assertEqual(state.moments.numpy().tolist(), values.numpy().tolist())
        self.assertEqual(state.force_positions.numpy().tolist(), values.numpy().tolist())

    def test_spatial_helper_accepts_independent_field_selections(self) -> None:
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
        self.assertEqual(state.position_names, ["base"])
        self.assertEqual(state.angular_velocity_names, ["right"])
        self.assertEqual(state.force_names, ["left"])
        self.assertEqual(state.moment_names, ["right"])
        self.assertEqual(state.force_position_names, ["base"])

    def _check_helper_validates_new_field_selections(self, field: str) -> None:
        """New fields follow the same selection rules as the existing fields."""
        spec = RobotSpec(site_space=["left", "right"])
        values = wp.zeros((1, 3), device="cpu")
        with self.assertRaisesRegex(ValueError, "Shared names"):
            spec.spatial_state(names=["left"], **{field: (["left"], values)})
        with self.assertRaisesRegex(ValueError, "same length"):
            spec.spatial_state(**{field: values})
        with self.assertRaisesRegex(ValueError, "spatial space"):
            spec.spatial_state(names=["missing"], **{field: values})

    test_helper_validates_new_field_selections_forces = partialmethod(
        _check_helper_validates_new_field_selections, "forces"
    )
    test_helper_validates_new_field_selections_moments = partialmethod(
        _check_helper_validates_new_field_selections, "moments"
    )
    test_helper_validates_new_field_selections_force_positions = partialmethod(
        _check_helper_validates_new_field_selections, "force_positions"
    )

    def test_combine_preserves_all_quantities_without_reducing_moments(self) -> None:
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
            self.assertIsNotNone(combined)
            self.assertEqual(combined.sites.valid_array.numpy().tolist(), [[True] * 7])
            self.assertEqual(combined.sites.positions.numpy().tolist(), [[10.0, 0.0, 0.0]])
            self.assertEqual(combined.sites.orientations.numpy().tolist(), [[1.0, 0.0, 0.0, 0.0]])
            self.assertEqual(combined.sites.linear_velocities.numpy().tolist(), [[0.0, 0.0, 0.0]])
            self.assertEqual(combined.sites.angular_velocities.numpy().tolist(), [[1.0, 1.0, 1.0]])
            self.assertEqual(combined.sites.forces.numpy().tolist(), [[1.0, 0.0, 0.0]])
            self.assertEqual(combined.sites.moments.numpy().tolist(), [[0.0, 0.0, 0.0]])
            self.assertEqual(combined.sites.force_positions.numpy().tolist(), [[10.0, 0.25, 0.0]])
        self.assertIsNone(first.sites.moments)
        self.assertIsNone(second.sites.forces)

    def _check_combine_merges_disjoint_sites_and_rejects_overlap(self, field: str, width: int) -> None:
        """Every quantity has identical disjoint-selection and overlap behavior."""
        spec = RobotSpec(site_space=["left", "right"])
        first = spec.spatial_state(names=["left"], **{field: wp.ones((1, width), device="cpu")}, as_robot_state=True)
        second = spec.spatial_state(
            names=["right"], **{field: wp.array([[2.0] * width], dtype=wp.float32, device="cpu")}, as_robot_state=True
        )
        for left, right in [(first, second), (second, first)]:
            combined = combine_robot_states(left, right)
            self.assertIsNotNone(combined)
            self.assertEqual(getattr(combined.sites, field).numpy().tolist(), [[1.0] * width, [2.0] * width])
        self.assertIsNone(combine_robot_states(first, first))

    test_combine_merges_disjoint_sites_and_rejects_overlap_positions_3 = partialmethod(
        _check_combine_merges_disjoint_sites_and_rejects_overlap, "positions", 3
    )
    test_combine_merges_disjoint_sites_and_rejects_overlap_orientations_4 = partialmethod(
        _check_combine_merges_disjoint_sites_and_rejects_overlap, "orientations", 4
    )
    test_combine_merges_disjoint_sites_and_rejects_overlap_linear_velocities_3 = partialmethod(
        _check_combine_merges_disjoint_sites_and_rejects_overlap, "linear_velocities", 3
    )
    test_combine_merges_disjoint_sites_and_rejects_overlap_angular_velocities_3 = partialmethod(
        _check_combine_merges_disjoint_sites_and_rejects_overlap, "angular_velocities", 3
    )
    test_combine_merges_disjoint_sites_and_rejects_overlap_forces_3 = partialmethod(
        _check_combine_merges_disjoint_sites_and_rejects_overlap, "forces", 3
    )
    test_combine_merges_disjoint_sites_and_rejects_overlap_moments_3 = partialmethod(
        _check_combine_merges_disjoint_sites_and_rejects_overlap, "moments", 3
    )
    test_combine_merges_disjoint_sites_and_rejects_overlap_force_positions_3 = partialmethod(
        _check_combine_merges_disjoint_sites_and_rejects_overlap, "force_positions", 3
    )

    def test_combine_preserves_wrench_only_state_when_other_substate_is_absent(self) -> None:
        """Missing spatial data does not discard the other state's wrench fields."""
        spec = RobotSpec(site_space=["tool"])
        first = spec.spatial_state(forces=wp.ones((1, 3), device="cpu"), as_robot_state=True)
        second = spec.state()
        self.assertIs(combine_robot_states(first, second).sites, first.sites)
        self.assertIs(combine_robot_states(second, first).sites, first.sites)
        other_spec = RobotSpec(site_space=["other_tool"])
        self.assertIsNone(combine_robot_states(first, other_spec.state()))

    def test_combine_preserves_raw_field_devices(self) -> None:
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
            fields = {
                name: wp.zeros((1, 4 if name == "orientation_data" else 3), device=device) for name in field_names
            }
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
            self.assertIsNotNone(combined)
            for name in field_names:
                self.assertEqual(getattr(combined.sites, name).device, device)
            self.assertEqual(combined.sites.valid_array.device, device)
