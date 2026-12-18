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

"""Home capture, reset, persistence, and test-start regressions (NVBug 6833862)."""

from __future__ import annotations

import math
import tempfile
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import omni.kit.test
import warp as wp
from isaacsim.robot_setup.gain_tuner.gains_tuner import GainsTestMode, GainTuner
from pxr import Sdf, Usd, UsdPhysics


class TestHomePose(omni.kit.test.AsyncTestCase):
    """Exercise the tuner with real USD storage and a deterministic articulation."""

    def _make_tuner(
        self, stage: Usd.Stage | None = None, names: tuple[str, ...] = ("joint_0", "slide")
    ) -> tuple[GainTuner, Usd.Stage, SimpleNamespace]:
        """Build a deterministic articulation fixture backed by a real USD robot prim."""
        stage = stage or Usd.Stage.CreateInMemory()
        robot = stage.DefinePrim("/Robot", "Xform")
        tuner = GainTuner()
        tuner._robot = robot
        tuner._timeline = SimpleNamespace(is_playing=lambda: True)
        state = SimpleNamespace(positions=np.array([[math.radians(-32.7), 0.2]], dtype=np.float32), defaults={})
        art = Mock()
        art.num_dofs = 2
        art.dof_names = list(names)
        art.dof_paths = [["/Robot/" + name for name in names]]
        art.get_world_poses.return_value = (wp.array([[0.0, 0.0, 0.0]]), wp.array([[1.0, 0.0, 0.0, 0.0]]))
        art.get_velocities.return_value = (wp.array([[1.0, 2.0, 3.0]]), wp.array([[3.0, 2.0, 1.0]]))
        art.get_dof_positions.side_effect = lambda: wp.array(state.positions)
        art.get_dof_velocities.return_value = wp.array([[4.0, 5.0]])
        art.get_dof_efforts.return_value = wp.array([[6.0, 7.0]])
        art.get_dof_limits.return_value = (wp.array([-1.0, 0.0]), wp.array([1.0, 1.0]))

        def set_default_state(**kwargs) -> None:
            state.defaults.update({k: np.array(v.numpy() if hasattr(v, "numpy") else v) for k, v in kwargs.items()})

        def reset_to_default_state() -> None:
            if "dof_positions" in state.defaults:
                state.positions = state.defaults["dof_positions"].reshape(1, 2).copy()

        art.set_default_state.side_effect = set_default_state
        art.reset_to_default_state.side_effect = reset_to_default_state
        tuner._articulation = art
        return tuner, stage, state

    async def test_reinitialization_keeps_captured_home(self) -> None:
        """Retain the chosen home when a restarted solver has a different live pose."""
        tuner, _stage, state = self._make_tuner()
        tuner.initialize()
        state.positions[0, 0] = math.radians(3.8)
        tuner.initialize()
        self.assertAlmostEqual(float(state.positions[0, 0]), math.radians(-32.7), places=6)

    async def test_home_reset_is_stationary(self) -> None:
        """Do not replay captured velocities and efforts at every reset."""
        tuner, _stage, state = self._make_tuner()
        tuner.initialize()
        for key in ("linear_velocities", "angular_velocities", "dof_velocities", "dof_efforts"):
            np.testing.assert_array_equal(state.defaults[key], 0, err_msg=key)

    async def test_edit_and_capture_are_explicit(self) -> None:
        """Edit and recapture home only on request; return a copy to callers."""
        tuner, _stage, state = self._make_tuner()
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        tuner.stop_test()
        np.testing.assert_allclose(state.positions, [[-0.4, 0.3]])
        state.positions[:] = [[0.1, 0.4]]
        tuner.capture_home_pose()
        np.testing.assert_allclose(tuner.get_home_positions(), [0.1, 0.4])
        returned = tuner.get_home_positions()
        returned[0] = 0.9
        self.assertAlmostEqual(tuner.get_home_positions()[0], 0.1, places=6)

    async def test_invalid_home_does_not_replace_capture(self) -> None:
        """Reject invalid values atomically, preserving the previous home."""
        tuner, _stage, _state = self._make_tuner()
        tuner.initialize()
        for values in ([float("nan"), 0.2], [float("inf"), 0.2], [2.0, 0.2], [0.2], [[0.2, 0.3]]):
            with self.assertRaises(ValueError):
                tuner.set_home_positions(values)
        self.assertAlmostEqual(tuner.get_home_positions()[0], math.radians(-32.7), places=6)

    async def test_store_uses_root_not_session_layer(self) -> None:
        """Persist opinions outside the transient session layer without changing the edit target."""
        tuner, stage, _state = self._make_tuner()
        tuner.initialize()
        stage.SetEditTarget(stage.GetSessionLayer())
        tuner.store_home_pose()
        self.assertNotIn("gainTuner", stage.GetSessionLayer().ExportToString())
        self.assertIn("gainTuner", stage.GetRootLayer().ExportToString())
        self.assertEqual(stage.GetEditTarget().GetLayer(), stage.GetSessionLayer())

    async def test_warning_identifies_home_outside_commanded_range(self) -> None:
        """Identify the joint responsible for an initial movement outside step travel."""
        tuner, _stage, _state = self._make_tuner()
        tuner.initialize()
        params = {
            "test_mode": GainsTestMode.STEP,
            "sequence": [{"joint_indices": [0], "joint_step_min": [0.1], "joint_step_max": [0.3]}],
        }
        warnings = tuner.get_home_pose_warnings(params)
        self.assertEqual(len(warnings), 1)
        self.assertIn("joint_0", warnings[0])
        params["sequence"][0]["joint_step_min"] = [-0.7]
        self.assertEqual(tuner.get_home_pose_warnings(params), [])

    async def test_registered_test_reads_home_after_reset(self) -> None:
        """Reset before a registered runner reads its return-home target."""
        tuner, _stage, state = self._make_tuner()
        tuner.initialize()
        state.positions[:] = [[math.radians(3.8), 0.4]]
        tuner.test_params = {"joint_indices": [0]}
        tuner.joint_modes = {}
        seen = []
        test = Mock()

        def run():
            seen.append(state.positions.copy())
            yield None

        test.run.side_effect = run
        next(tuner._run_registered_test(test))
        self.assertAlmostEqual(float(seen[0][0, 0]), math.radians(-32.7), places=6)

    async def test_first_recorded_sample_uses_chosen_home(self) -> None:
        """Measure the intended initial position without a spurious displacement error."""
        tuner, _stage, state = self._make_tuner()
        tuner.initialize()
        home = tuner.get_home_positions()
        state.positions[0, 0] = math.radians(3.8)
        tuner._articulation.get_dof_position_targets.return_value = wp.array(home.reshape(1, -1))
        tuner._articulation.get_dof_velocity_targets.return_value = wp.array([[0.0, 0.0]])
        commands = lambda time, sequence: ([0, 1], home, [], [])
        next(tuner._run_test_sequence(0, commands))
        np.testing.assert_allclose(tuner._observed_joint_positions[0], home)
        error = np.array(tuner._joint_position_commands) - np.array(tuner._observed_joint_positions)
        self.assertEqual(float(np.max(np.abs(error))), 0.0)
        self.assertEqual(float(np.sqrt(np.mean(error**2))), 0.0)

    async def test_invalid_stored_home_keeps_visible_live_capture(self) -> None:
        """Reject duplicate stored DOF identities and retain the fallback capture."""
        tuner, stage, _state = self._make_tuner()
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        tuner.store_home_pose()
        tuner._robot.GetAttribute("isaac:gainTuner:home:dofIds").Set(["joint_0|joint_0", "joint_0|joint_0"])
        restored, _, restored_state = self._make_tuner(stage)
        restored.initialize()
        self.assertAlmostEqual(float(restored_state.positions[0, 0]), math.radians(-32.7), places=6)

    async def test_capture_does_not_author_usd(self) -> None:
        """Keep capture and editing in memory until the user explicitly stores home."""
        tuner, stage, _state = self._make_tuner()
        before = stage.GetRootLayer().ExportToString()
        tuner.initialize()
        tuner.capture_home_pose()
        tuner.set_home_positions([-0.3, 0.4])
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    async def test_sinusoidal_warning_uses_joint_range_and_offset(self) -> None:
        """Use the same joint-range scaling as the sinusoidal command generator."""
        tuner, _stage, _state = self._make_tuner()
        tuner.initialize()
        params = {
            "test_mode": GainsTestMode.SINUSOIDAL,
            "sequence": [{"joint_indices": [0], "joint_offsets": [0.0], "joint_amplitudes": [0.1]}],
        }
        self.assertEqual(len(tuner.get_home_pose_warnings(params)), 1)
        params["sequence"][0]["joint_offsets"] = [-0.5]
        self.assertEqual(tuner.get_home_pose_warnings(params), [])

    async def test_recook_with_reordered_dofs_keeps_unsaved_home(self) -> None:
        """Keep unsaved home values associated with their DOF names after recooking."""
        tuner, _stage, state = self._make_tuner()
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        tuner._articulation.dof_names = ["slide", "joint_0"]
        tuner._articulation.dof_paths = [["/Robot/slide", "/Robot/joint_0"]]
        tuner._articulation.get_dof_limits.return_value = (wp.array([0.0, -1.0]), wp.array([1.0, 1.0]))
        state.positions[:] = [[0.8, 0.8]]
        tuner.initialize()
        np.testing.assert_allclose(tuner.get_home_positions(), [0.3, -0.4])

    async def test_capture_requires_live_physics_state(self) -> None:
        """A stopped or invalidated tensor must not be read as a new home pose."""
        tuner, _stage, _state = self._make_tuner()
        tuner.initialize()
        tuner._articulation.is_physics_tensor_entity_valid.return_value = False
        with self.assertRaisesRegex(ValueError, "Start simulation"):
            tuner.capture_home_pose()

    async def test_step_warning_uses_clipped_joint_limits(self) -> None:
        """Use the clipped commanded range when requested step endpoints exceed limits."""
        tuner, _stage, _state = self._make_tuner()
        tuner.initialize()
        tuner.set_home_positions([1.0, 0.2])
        params = {
            "test_mode": GainsTestMode.STEP,
            "sequence": [{"joint_indices": [0], "joint_step_min": [2.0], "joint_step_max": [3.0]}],
        }
        self.assertEqual(tuner.get_home_pose_warnings(params), [])

    async def test_warning_tolerates_float32_home_at_command_boundary(self) -> None:
        """An equal command must not warn because the stored home uses float32."""
        tuner, _stage, _state = self._make_tuner()
        tuner.initialize()
        home = math.radians(-32.7)
        params = {
            "test_mode": GainsTestMode.STEP,
            "sequence": [{"joint_indices": [0], "joint_step_min": [home], "joint_step_max": [home]}],
        }
        self.assertEqual(tuner.get_home_pose_warnings(params), [])
        tuner.set_home_positions([home + 1e-4, 0.2])
        self.assertEqual(len(tuner.get_home_pose_warnings(params)), 1)

    async def test_repeated_names_keep_distinct_home_after_reinitialization(self) -> None:
        """Reinitializing must not assign one same-named joint's position to another."""
        tuner, _, state = self._make_tuner(names=("hinge", "hinge"))
        tuner._articulation.dof_paths = [["/Robot/left/hinge", "/Robot/right/hinge"]]
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        tuner.initialize()
        np.testing.assert_allclose(state.positions, [[-0.4, 0.3]])
        tuner._articulation.dof_paths = [["/Robot/right/hinge", "/Robot/left/hinge"]]
        tuner._articulation.get_dof_limits.return_value = (wp.array([0.0, -1.0]), wp.array([1.0, 1.0]))
        tuner.initialize()
        np.testing.assert_allclose(state.positions, [[0.3, -0.4]])

    async def test_repeated_names_round_trip_by_relative_path(self) -> None:
        """Persist and reload each same-named joint after the backend reverses DOF order."""
        tuner, stage, _ = self._make_tuner(names=("hinge", "hinge"))
        tuner._articulation.dof_paths = [["/Robot/left/hinge", "/Robot/right/hinge"]]
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        tuner.store_home_pose()
        with tempfile.TemporaryDirectory() as folder:
            path = folder + "/home.usda"
            stage.GetRootLayer().Export(path)
            restored, _, state = self._make_tuner(Usd.Stage.Open(path), names=("hinge", "hinge"))
            restored._articulation.dof_paths = [["/Robot/right/hinge", "/Robot/left/hinge"]]
            restored._articulation.get_dof_limits.return_value = (wp.array([0.0, -1.0]), wp.array([1.0, 1.0]))
            restored.initialize()
            np.testing.assert_allclose(state.positions, [[0.3, -0.4]])

    async def test_legacy_name_only_home_remains_readable(self) -> None:
        """Existing unique-name metadata remains compatible with the new identities."""
        tuner, _, state = self._make_tuner()
        tuner._robot.CreateAttribute("isaac:gainTuner:home:dofNames", Sdf.ValueTypeNames.StringArray).Set(
            ["slide", "joint_0"]
        )
        tuner._robot.CreateAttribute("isaac:gainTuner:home:positions", Sdf.ValueTypeNames.DoubleArray).Set([0.3, -0.4])
        tuner.initialize()
        np.testing.assert_allclose(state.positions, [[-0.4, 0.3]])

    async def test_lazy_engine_binding_does_not_discard_home(self) -> None:
        """A zero-DOF view during Newton startup must not replace the pending home."""
        tuner, _, _ = self._make_tuner()
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        articulation = tuner._articulation
        tuner.invalidate_physics_views()
        tuner._articulation = articulation
        articulation.num_dofs = 0
        articulation.dof_names = []
        articulation.dof_paths = [[]]
        articulation.get_dof_positions.return_value = wp.array(np.empty((1, 0), dtype=np.float32))
        articulation.get_dof_positions.side_effect = None
        articulation.reset_to_default_state.side_effect = None
        tuner.initialize()
        np.testing.assert_allclose(tuner.get_home_positions(), [-0.4, 0.3])
        self.assertFalse(tuner.initialized)

    async def test_same_path_axes_keep_distinct_positions(self) -> None:
        """D6 axis identities distinguish DOFs sharing a path and a short name."""
        tuner, _, state = self._make_tuner(names=("joint", "joint"))
        tuner._articulation.dof_paths = [["/Robot/joint", "/Robot/joint"]]
        tuner._joint_entries = [
            SimpleNamespace(dof_index=0, drive_axis="rotX"),
            SimpleNamespace(dof_index=1, drive_axis="rotY"),
        ]
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        tuner.initialize()
        np.testing.assert_allclose(state.positions, [[-0.4, 0.3]])

    async def test_multi_axis_joint_missing_from_schema_initializes(self) -> None:
        """A D6 joint excluded from the joint table must not block home capture."""
        tuner, _, state = self._make_tuner(names=("joint", "joint"))
        tuner._articulation.dof_paths = [["/Robot/joint", "/Robot/joint"]]
        tuner._articulation.get_dof_limits.return_value = (wp.array([-1.0, -1.0]), wp.array([1.0, 1.0]))
        tuner.initialize()
        self.assertTrue(tuner.initialized)
        tuner.set_home_positions([-0.4, 0.3])
        state.positions[:] = 0.0
        tuner.initialize()
        np.testing.assert_allclose(state.positions, [[-0.4, 0.3]])

    async def test_multi_axis_joint_missing_from_schema_uses_prim_axes(self) -> None:
        """Name an omitted D6 joint's DOFs by its unlocked axes, as the joint table would."""
        tuner, stage, _ = self._make_tuner(names=("joint", "joint"))
        joint = UsdPhysics.Joint.Define(stage, "/Robot/joint").GetPrim()
        for axis in ("rotX", "rotZ"):
            limit = UsdPhysics.LimitAPI.Apply(joint, axis)
            limit.CreateLowAttr(-90.0)
            limit.CreateHighAttr(90.0)
        tuner._articulation.dof_paths = [["/Robot/joint", "/Robot/joint"]]
        tuner._articulation.get_dof_limits.return_value = (wp.array([-1.0, -1.0]), wp.array([1.0, 1.0]))
        self.assertEqual(tuner._get_home_dof_ids(), ("joint|rotX", "joint|rotZ"))

    async def test_out_of_limit_capture_is_clamped_and_editable(self) -> None:
        """Several captured DOFs outside limits must not make each single edit fail."""
        tuner, _, state = self._make_tuner()
        state.positions[:] = [[1.5, -0.5]]
        tuner.initialize()
        np.testing.assert_allclose(tuner.get_home_positions(), [1.0, 0.0])
        home = tuner.get_home_positions()
        home[0] = 0.25
        tuner.set_home_positions(home)
        np.testing.assert_allclose(tuner.get_home_positions(), [0.25, 0.0])

    async def test_store_waits_for_rebind_initialization(self) -> None:
        """Do not store retained old-order values with a new view's DOF identities."""
        tuner, stage, _ = self._make_tuner()
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        tuner.invalidate_physics_views()
        replacement, _, _ = self._make_tuner(stage, names=("slide", "joint_0"))
        replacement._articulation.get_dof_limits.return_value = (wp.array([-1.0, -1.0]), wp.array([1.0, 1.0]))
        tuner._articulation = replacement._articulation
        with self.assertRaisesRegex(ValueError, "Initialize"):
            tuner.store_home_pose()
        self.assertFalse(tuner._robot.GetAttribute("isaac:gainTuner:home:dofIds"))

    async def test_engine_assigned_name_suffix_does_not_reset_home(self) -> None:
        """PhysX unique-name suffixes must not change a Newton joint's identity."""
        tuner, _, state = self._make_tuner(names=("hinge", "hinge_0"))
        tuner._articulation.dof_paths = [["/Robot/left/hinge", "/Robot/right/hinge"]]
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        tuner._articulation.dof_names = ["hinge", "hinge"]
        state.positions[:] = 0.0
        tuner.initialize()
        np.testing.assert_allclose(state.positions, [[-0.4, 0.3]])

    async def test_saved_home_survives_backend_name_changes(self) -> None:
        """Reload by path when a different engine assigns different short names."""
        tuner, stage, _ = self._make_tuner(names=("hinge", "hinge_0"))
        tuner._articulation.dof_paths = [["/Robot/left/hinge", "/Robot/right/hinge"]]
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        tuner.store_home_pose()
        restored, _, state = self._make_tuner(stage, names=("hinge", "hinge"))
        restored._articulation.dof_paths = [["/Robot/right/hinge", "/Robot/left/hinge"]]
        restored._articulation.get_dof_limits.return_value = (wp.array([0.0, -1.0]), wp.array([1.0, 1.0]))
        restored.initialize()
        np.testing.assert_allclose(state.positions, [[0.3, -0.4]])

    async def test_saved_engine_name_ids_remain_readable(self) -> None:
        """Migrate earlier path/name IDs without losing same-named joint values."""
        tuner, _, state = self._make_tuner(names=("hinge", "hinge"))
        tuner._articulation.dof_paths = [["/Robot/right/hinge", "/Robot/left/hinge"]]
        tuner._articulation.get_dof_limits.return_value = (wp.array([-1.0, -1.0]), wp.array([1.0, 1.0]))
        tuner._robot.CreateAttribute("isaac:gainTuner:home:dofIds", Sdf.ValueTypeNames.StringArray).Set(
            ["left/hinge|hinge", "right/hinge|hinge_0"]
        )
        tuner._robot.CreateAttribute("isaac:gainTuner:home:dofNames", Sdf.ValueTypeNames.StringArray).Set(
            ["hinge", "hinge_0"]
        )
        tuner._robot.CreateAttribute("isaac:gainTuner:home:positions", Sdf.ValueTypeNames.DoubleArray).Set([-0.4, 0.3])
        tuner.initialize()
        np.testing.assert_allclose(state.positions, [[0.3, -0.4]])

    async def test_saved_axis_mismatch_is_not_migrated_as_a_name(self) -> None:
        """An old axis must never be reassigned to a different D6 axis."""
        tuner, _, state = self._make_tuner(names=("joint", "slide"))
        tuner._joint_entries = [SimpleNamespace(dof_index=0, drive_axis="rotY")]
        tuner._robot.CreateAttribute("isaac:gainTuner:home:dofIds", Sdf.ValueTypeNames.StringArray).Set(
            ["joint|rotX", "slide|slide"]
        )
        tuner._robot.CreateAttribute("isaac:gainTuner:home:dofNames", Sdf.ValueTypeNames.StringArray).Set(
            ["rotX", "slide"]
        )
        tuner._robot.CreateAttribute("isaac:gainTuner:home:positions", Sdf.ValueTypeNames.DoubleArray).Set([-0.4, 0.3])
        live = state.positions.copy()
        tuner.initialize()
        np.testing.assert_allclose(state.positions, live)
