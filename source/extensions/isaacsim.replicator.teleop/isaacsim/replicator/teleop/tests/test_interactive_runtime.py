# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Regression coverage for runtime ownership, draft rollback and profile transactions."""

from __future__ import annotations

from unittest.mock import patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.test
import omni.usd
from isaacsim.core.experimental.prims import RigidPrim
from isaacsim.replicator.teleop._stage_watch import StageWatch, changed_prim_paths
from isaacsim.replicator.teleop.controllers.robot_ik import RobotIKController
from isaacsim.replicator.teleop.interactive_runtime import InteractiveTeleopRuntime
from isaacsim.replicator.teleop.markers_manager import MarkersManager
from isaacsim.replicator.teleop.teleop_manager import TeleopManager
from isaacsim.replicator.teleop.teleop_profiles import StageProfile, StageSideProfile, TeleopProfile
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics


class TestFloatingInputLifecycle(omni.kit.test.AsyncTestCase):
    """Hold a floating gripper assembly when input starts before or after Play."""

    async def setUp(self) -> None:
        """Build a free handle with a fixed-jointed payload and a finger DOF."""
        await stage_utils.create_new_stage_async()
        self.runtime = InteractiveTeleopRuntime()
        # Users commonly open the scenario after the Teleop window/runtime exists.
        await stage_utils.create_new_stage_async()
        stage = stage_utils.get_current_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.SetStageUpAxis(stage, "Z")
        scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
        scene.CreateGravityMagnitudeAttr(9.81)
        for name, mass in (("Handle", 0.1), ("Payload", 1.0), ("Finger", 0.1)):
            body = UsdGeom.Cube.Define(stage, f"/World/Rig/{name}")
            body.CreateSizeAttr(0.02)
            body.AddTranslateOp().Set(Gf.Vec3d(0, 0, 2))
            UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
            UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(mass)
            PhysxSchema.PhysxRigidBodyAPI.Apply(body.GetPrim()).CreateDisableGravityAttr(name == "Handle")
        handle = stage.GetPrimAtPath("/World/Rig/Handle")
        UsdPhysics.ArticulationRootAPI.Apply(handle)
        PhysxSchema.PhysxArticulationAPI.Apply(handle)
        anchor = UsdPhysics.FixedJoint.Define(stage, "/World/Rig/root_joint")
        anchor.CreateBody0Rel().SetTargets(["/World/Rig/Handle"])
        anchor.CreateBody1Rel().SetTargets(["/World/Rig/Payload"])
        UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
        joint = UsdPhysics.RevoluteJoint.Define(stage, "/World/Rig/finger_joint")
        joint.CreateBody0Rel().SetTargets(["/World/Rig/Payload"])
        joint.CreateBody1Rel().SetTargets(["/World/Rig/Finger"])
        profile = TeleopProfile()
        profile.floating.right.enabled = True
        profile.floating.right.settings = {"prim_path": "/World/Rig/Handle"}
        ok, message = self.runtime.apply_profile(profile)
        self.assertTrue(ok, message)
        self.runtime.markers.ensure_marker("right")
        self.runtime.markers.update_marker_transform("right", (0, 0, 2), (0, 0, 0, 1))

    async def tearDown(self) -> None:
        """Stop physics before destroying controllers and the test stage."""
        app_utils.stop()
        await app_utils.update_app_async()
        self.runtime.destroy()
        stage_utils.close_stage()
        await app_utils.update_app_async()

    async def _assert_holding(self) -> None:
        """Check live activation and measured height after gravity has acted."""
        await app_utils.update_app_async(steps=90)
        self.assertTrue(self.runtime.floating.is_running("right"))
        self.assertTrue(self.runtime.manager.is_floating_tracking)
        body = RigidPrim("/World/Rig/Handle", reset_xform_op_properties=False)
        position = body.get_world_poses()[0].numpy()[0]
        self.assertAlmostEqual(float(position[2]), 2.0, delta=0.03)

    async def test_manual_input_before_play_holds_the_assembly(self) -> None:
        """Stage replacement preserves Play, Pause, Resume, and Stop handling."""
        self.runtime.manager.set_debug_tracking(True)
        app_utils.play()
        await self._assert_holding()
        app_utils.pause()
        await app_utils.update_app_async(steps=2)
        body = self.runtime.floating._get_runtime_handle("right")
        self.assertIsNotNone(body)
        self.assertLess(float(abs(body.get_velocities()[0].numpy()).max()), 1e-6)
        app_utils.play()
        await self._assert_holding()
        app_utils.stop()
        await app_utils.update_app_async()
        self.assertFalse(self.runtime.floating.is_running("right"))
        self.assertFalse(self.runtime.manager.is_floating_tracking)

    async def test_manual_input_after_play_activates_and_holds_the_assembly(self) -> None:
        """Late scripted input activation must recover without another Play transition."""
        app_utils.play()
        await app_utils.update_app_async(steps=5)
        self.assertFalse(self.runtime.floating.is_running("right"))
        self.runtime.manager.set_debug_tracking(True)
        await self._assert_holding()


class TestInteractiveTeleopRuntime(omni.kit.test.AsyncTestCase):
    """Exercise profile application and shared controller lifecycle without UI views."""

    async def setUp(self) -> None:
        """Create an isolated stage and runtime fixture."""
        await stage_utils.create_new_stage_async()
        self.runtime = InteractiveTeleopRuntime()

    async def tearDown(self) -> None:
        """Release fixture resources and close its stage."""
        app_utils.stop()
        self.runtime.destroy()
        self.runtime.destroy()
        stage_utils.close_stage()
        await app_utils.update_app_async()

    def test_loading_default_profile_resets_previous_controller_tuning(self) -> None:
        """Missing settings restore defaults instead of inheriting a previous profile."""
        profile = TeleopProfile()
        tuning = {
            "solver": "velocity-based",
            "method": "transpose",
            "scale": 1.2,
            "damping": 0.3,
            "gain": 2.5,
            "target_smoothing_time": 0.9,
            "max_joint_speed": 0.02,
            "pink_response_rate": 3.0,
            "pink_posture_cost": 0.7,
            "pink_lm_damping": 0.8,
        }
        for side in ("left", "right"):
            getattr(profile.ik, side).settings = dict(tuning)
        profile.locomotion.settings = {"linear_speed": 8.0, "angular_speed": 4.0}
        ok, message = self.runtime.apply_profile(profile, resolve_stage=False)
        self.assertTrue(ok, message)
        ok, message = self.runtime.apply_profile(TeleopProfile(), resolve_stage=False)
        self.assertTrue(ok, message)
        defaults = RobotIKController()
        for side in ("left", "right"):
            for setting in (
                "solver_type",
                "ik_method",
                "scale",
                "damping",
                "gain",
                "target_smoothing_time",
                "max_joint_speed",
                "pink_response_rate",
                "pink_posture_cost",
                "pink_lm_damping",
                "pink_qp_solver",
            ):
                with self.subTest(side=side, setting=setting):
                    self.assertEqual(
                        getattr(self.runtime.ik, f"get_{setting}")(side), getattr(defaults, f"get_{setting}")(side)
                    )
        self.assertEqual(self.runtime.locomotion.linear_speed, self.runtime.locomotion.DEFAULT_LINEAR_SPEED)
        self.assertEqual(self.runtime.locomotion.angular_speed, self.runtime.locomotion.DEFAULT_ANGULAR_SPEED)

    def test_failed_profile_restores_defaulted_and_explicit_tuning(self) -> None:
        """Rollback restores backend values even when the old profile omits tuning."""
        for settings in ({}, {"gain": 7.0, "target_smoothing_time": 0.3, "solver": "velocity-based"}):
            with self.subTest(settings=settings):
                original = TeleopProfile()
                original.ik.right.settings = dict(settings)
                ok, message = self.runtime.apply_profile(original, resolve_stage=False)
                self.assertTrue(ok, message)
                before = (
                    self.runtime.ik.get_gain("right"),
                    self.runtime.ik.get_target_smoothing_time("right"),
                    self.runtime.ik.get_solver_type("right"),
                )
                broken = TeleopProfile()
                broken.ik.right.settings = {"gain": 2.5, "pink_qp_solver": "not_a_solver"}
                ok, message = self.runtime.apply_profile(broken, resolve_stage=False)
                self.assertFalse(ok)
                self.assertIn("not_a_solver", message)
                self.assertEqual(self.runtime.capture_profile(), original)
                self.assertEqual(
                    (
                        self.runtime.ik.get_gain("right"),
                        self.runtime.ik.get_target_smoothing_time("right"),
                        self.runtime.ik.get_solver_type("right"),
                    ),
                    before,
                )

    async def test_configuration_without_a_stage_survives_opening_one(self) -> None:
        """Construct, configure, and close stage-independent resources without authoring a stage."""
        self.runtime.destroy()
        stage_utils.close_stage()
        await app_utils.update_app_async()
        self.runtime = InteractiveTeleopRuntime()
        self.runtime.markers.set_controller_meshes_visible(False)
        profile = TeleopProfile()
        profile.session.controller_meshes_visible = False
        profile.session.marker_axes_visible = False
        profile.ik.right.settings = {"gain": 2.5}
        ok, message = self.runtime.apply_profile(profile)
        self.assertTrue(ok, message)
        self.assertIsNone(omni.usd.get_context().get_stage())
        self.assertEqual(self.runtime.capture_profile(), profile)
        self.assertEqual(self.runtime.ik.get_gain("right"), 2.5)
        self.assertFalse(self.runtime.markers.controller_meshes_visible)
        await stage_utils.create_new_stage_async()
        ok, message = self.runtime.apply_profile(self.runtime.capture_profile())
        self.assertTrue(ok, message)
        self.assertEqual(self.runtime.ik.get_gain("right"), 2.5)

    async def test_profile_prepares_generated_locomotion_origin_before_input(self) -> None:
        """A workspace profile must configure successfully before Manual Control is enabled."""
        profile = TeleopProfile()
        profile.session.anchor_x = 0.35
        profile.session.anchor_z = 0.2
        profile.locomotion.enabled = True
        profile.locomotion.settings = {"prim_path": self.runtime.markers.ORIGIN_PATH}
        ok, message = self.runtime.apply_profile(profile)
        self.assertTrue(ok, message)
        self.assertNotIn("locomotion", self.runtime.issues)
        self.assertTrue(self.runtime.locomotion_configured)
        self.assertTrue(self.runtime.manager.is_locomotion_tracking)
        self.assertFalse(self.runtime.manager.debug_tracking_enabled)
        origin = self.runtime.markers.get_marker_world_pose("origin")
        self.assertIsNotNone(origin)
        for actual, expected in zip(origin[0], (0.35, 0.0, 0.2)):
            self.assertAlmostEqual(actual, expected)

    async def test_profile_leaves_missing_custom_locomotion_target_unresolved(self) -> None:
        """Only the generated origin can be created implicitly by profile loading."""
        profile = TeleopProfile()
        profile.locomotion.enabled = True
        profile.locomotion.settings = {"prim_path": "/World/MissingBase"}
        ok, message = self.runtime.apply_profile(profile)
        self.assertTrue(ok, message)
        self.assertIn("locomotion", self.runtime.issues)
        self.assertFalse(self.runtime.locomotion_configured)
        self.assertFalse(self.runtime.manager.is_locomotion_tracking)
        self.assertFalse(stage_utils.get_current_stage().GetPrimAtPath("/World/MissingBase"))

    async def test_headless_profile_capture_is_independent_and_preserves_disabled_settings(self) -> None:
        """Keep unresolved settings and explicit disabled intent in independent snapshots."""
        profile = TeleopProfile()
        profile.ik.right.settings = {"robot_path": "/Missing", "target_pos_x": 0.123, "ee_rot_z_deg": 37.5}
        ok, message = self.runtime.apply_profile(profile, resolve_stage=False)
        self.assertTrue(ok, message)
        profile.ik.right.settings["target_pos_x"] = 99
        captured = self.runtime.capture_profile()
        self.assertFalse(captured.ik.right.enabled)
        self.assertEqual(captured.ik.right.settings["target_pos_x"], 0.123)
        self.assertFalse(self.runtime.ik.is_enabled("right"))

    async def test_stage_block_is_resolved_once_so_later_offsets_persist(self) -> None:
        """Keep derived bindings explicit so a definition never overwrites later controller offsets."""
        profile = TeleopProfile(
            stage=StageProfile(right=StageSideProfile(floating_gripper="xarm", spawn_position=[0.35, -0.15, 0.6]))
        )
        ok, message = self.runtime.apply_profile(profile, resolve_stage=False)
        self.assertTrue(ok, message)
        captured = self.runtime.capture_profile()
        self.assertIsNone(captured.stage)
        self.assertTrue(captured.floating.right.settings["prim_path"])
        captured.floating.right.settings["target_rot_z_deg"] = 41.0
        ok, message = self.runtime.apply_profile(captured, resolve_stage=False)
        self.assertTrue(ok, message)
        self.assertEqual(self.runtime.capture_profile().floating.right.settings["target_rot_z_deg"], 41.0)

    async def test_failed_profile_application_restores_previous_configuration(self) -> None:
        """Reject malformed settings without retaining a partially applied profile."""
        original = self.runtime.capture_profile()
        invalid = self.runtime.capture_profile()
        invalid.ik.right.settings = {"gain": "invalid numeric value"}
        with patch.object(self.runtime, "_configure") as configure:
            ok, message = self.runtime.apply_profile(invalid)
            configure.assert_not_called()
        self.assertFalse(ok)
        self.assertIn("ik.right.settings.gain", message)
        self.assertIn("Expected float", message)
        self.assertEqual(self.runtime.capture_profile(), original)
        self.assertFalse(self.runtime.manager.is_floating_side_assigned("right"))

    async def test_scripted_manager_does_not_install_interactive_hooks(self) -> None:
        """Keep script lifecycle subscriptions without command or recorder ownership."""
        manager = TeleopManager(interactive=False)
        try:
            self.assertIsNone(manager._command_sub)
            self.assertIsNone(manager._uninstall_session_injector)
            self.assertIsNone(manager._vr_recording_button)
            self.assertEqual(len(manager._simulation_subscriptions), 4)
            self.assertIsNone(manager._physics_callback_id)
            manager._subscribe_xr_command_bus()
            self.assertIsNone(manager._xr_command_sub)
        finally:
            manager.destroy()

    async def test_stage_watch_releases_its_stage_and_listener(self) -> None:
        """A closed watch keeps no stage alive and forwards no further changes."""
        stage = stage_utils.get_current_stage()
        UsdGeom.Xform.Define(stage, "/World")
        seen = []
        watch = StageWatch(stage, lambda notice: seen.extend(changed_prim_paths(notice)))
        UsdGeom.Xform.Define(stage, "/World/Watched")
        self.assertIn(Sdf.Path("/World/Watched"), seen)
        watch.close()
        watch.close()
        self.assertIsNone(watch.stage)
        count = len(seen)
        UsdGeom.Xform.Define(stage, "/World/Ignored")
        self.assertEqual(len(seen), count)

    async def test_revision_counts_configuration_changes_only(self) -> None:
        """View notifications leave configuration revisions unchanged."""
        revision = self.runtime.revision
        self.runtime.publish()
        self.assertEqual(self.runtime.revision, revision)
        profile = self.runtime.capture_profile()
        profile.session.marker_scale = 0.3
        self.runtime.record_section("session", profile.session)
        self.assertEqual(self.runtime.revision, revision + 1)

    async def test_view_observers_detach_independently(self) -> None:
        """Unsubscribing one view leaves other subscribers intact."""
        calls = []
        detach = self.runtime.subscribe(lambda: calls.append("first"))
        self.runtime.subscribe(lambda: calls.append("second"))
        detach()
        detach()
        self.runtime.apply_profile(TeleopProfile())
        self.assertEqual(calls, ["second"])

    async def test_marker_cleanup_preserves_authored_teleop_and_other_sessions(self) -> None:
        """Release one marker layer without deleting unrelated scene content."""
        stage = stage_utils.get_current_stage()
        UsdGeom.Xform.Define(stage, "/Teleop/UserContent")
        first = MarkersManager(namespace="/TeleopScript_first")
        second = MarkersManager(namespace="/TeleopScript_second")
        try:
            self.assertTrue(first.ensure_marker("origin")[0])
            self.assertTrue(second.ensure_marker("origin")[0])
            first.remove_all_markers()
            self.assertTrue(stage.GetPrimAtPath(second.ORIGIN_PATH))
            self.assertTrue(stage.GetPrimAtPath("/Teleop/UserContent"))
        finally:
            first.remove_all_markers()
            second.remove_all_markers()

    async def test_scripted_builtin_tracking_space_uses_its_own_namespace(self) -> None:
        """Bind scripted tracking to its own origin even when the interactive origin exists."""
        self.runtime.markers.ensure_marker("origin")
        markers = MarkersManager(namespace="/TeleopScript_isolated")
        manager = TeleopManager(interactive=False)
        manager.set_markers_manager(markers)
        try:
            ok, message = manager.set_builtin_tracking_space()
            self.assertTrue(ok, message)
            self.assertEqual(manager.tracking_space_prim_path, markers.ORIGIN_PATH)
            self.assertNotEqual(manager.tracking_space_prim_path, self.runtime.markers.ORIGIN_PATH)
        finally:
            manager.destroy()
            markers.remove_all_markers()

    async def test_unexpected_configuration_error_rolls_back_and_notifies_views(self) -> None:
        """Roll back and publish for any configuration exception, not only the expected types."""
        original = self.runtime.capture_profile()
        calls = []
        self.runtime.subscribe(lambda: calls.append("published"))
        with patch.object(self.runtime, "_configure", side_effect=[KeyError("missing"), None]) as configure:
            ok, message = self.runtime.apply_profile(original)
        self.assertFalse(ok)
        self.assertIn("missing", message)
        self.assertEqual(configure.call_count, 2)
        self.assertEqual(self.runtime.capture_profile(), original)
        self.assertEqual(calls, ["published"])

    async def test_failed_rollback_is_reported_to_the_caller(self) -> None:
        """Tell the user when the controllers could not be restored."""
        with patch.object(self.runtime, "_configure", side_effect=[ValueError("bad"), RuntimeError("stuck")]):
            ok, message = self.runtime.apply_profile(self.runtime.capture_profile())
        self.assertFalse(ok)
        self.assertIn("bad", message)
        self.assertIn("rollback also failed", message)
