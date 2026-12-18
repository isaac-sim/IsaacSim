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

"""Shared runtime ownership and presentation-only profile hydration."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import PropertyMock, patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.test
import omni.kit.ui_test as ui_test
import omni.ui as ui
import omni.usd
from isaacsim.replicator.teleop.controllers.robot_ik import IKValidationResult
from isaacsim.replicator.teleop.interactive_runtime import acquire_interactive_runtime, shutdown_interactive_runtime
from isaacsim.replicator.teleop.teleop_profiles import (
    TeleopProfile,
    get_builtin_teleop_profiles_dir,
    load_teleop_profile,
)
from isaacsim.replicator.teleop.ui.teleop_window import TeleopWindow
from omni.kit.ui_test.vec2 import Vec2
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics


class TestSharedTeleopRuntime(omni.kit.test.AsyncTestCase):
    """Exercise multiple views of one interactive runtime."""

    async def setUp(self) -> None:
        """Create an isolated stage and runtime fixture."""
        shutdown_interactive_runtime()
        await stage_utils.create_new_stage_async()
        self.windows = []

    async def tearDown(self) -> None:
        """Release fixture resources and close its stage."""
        app_utils.stop()
        for window in self.windows:
            window.destroy()
        shutdown_interactive_runtime()
        stage_utils.close_stage()
        await app_utils.update_app_async()

    async def test_window_can_open_and_load_a_profile_without_a_stage(self) -> None:
        """The Teleop window supports deferred configuration after the stage closes."""
        stage_utils.close_stage()
        await app_utils.update_app_async()
        window = self._window("Teleop without a stage")
        profile = TeleopProfile()
        profile.ik.right.settings = {"gain": 2.5}
        ok, message = window.apply_teleop_profile(profile)
        self.assertTrue(ok, message)
        self.assertIsNone(omni.usd.get_context().get_stage())
        self.assertEqual(window.runtime.ik.get_gain("right"), 2.5)
        await stage_utils.create_new_stage_async()

    def _window(self, name: str) -> TeleopWindow:
        window = TeleopWindow(name)
        window._last_profile_path = ""
        self.windows.append(window)
        return window

    async def test_floating_standby_explains_missing_input(self) -> None:
        """Loading a profile alone must not present a floating body as actively controlled."""
        stage = stage_utils.get_current_stage()
        body = UsdGeom.Xform.Define(stage, "/World/Handle")
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        window = self._window("Floating standby")
        profile = TeleopProfile()
        profile.floating.right.enabled = True
        profile.floating.right.settings = {"prim_path": "/World/Handle"}
        ok, message = window.runtime.apply_profile(profile)
        self.assertTrue(ok, message)
        panel = window._floating_panel
        panel._on_timeline_play(None)
        self.assertFalse(window.runtime.floating.is_running("right"))
        self.assertEqual(panel._get_field("right", "status").text, "Standby: stop, enable input in Session, then Play")

    async def test_shipped_floating_profile_manual_locomotion_moves_targets(self) -> None:
        """Drag actual sliders using shipped mappings after replacing the stage."""
        window = self._window("Profile locomotion")
        await stage_utils.create_new_stage_async()
        stage = stage_utils.get_current_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.SetStageUpAxis(stage, "Z")
        UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        body = UsdGeom.Cube.Define(stage, "/World/Handle")
        body.CreateSizeAttr(0.02)
        body.AddTranslateOp().Set(Gf.Vec3d(0, 0, 2))
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        PhysxSchema.PhysxRigidBodyAPI.Apply(body.GetPrim()).CreateDisableGravityAttr(True)
        UsdGeom.Xform.Define(stage, "/World/Handle/Tcp")
        panel = window._session_panel
        panel._manual_control_frame.collapsed = False
        runtime = window.runtime
        profile, errors = load_teleop_profile(str(Path(get_builtin_teleop_profiles_dir()) / "floating_xarm.yaml"))
        self.assertFalse(errors)
        self.assertIsNotNone(profile)
        # Substitute the vendor asset with a local body; keep shipped locomotion settings.
        profile.floating.right.settings["prim_path"] = "/World/Handle"
        profile.visual_cues.right.prim_path = "/World/Handle/Tcp"
        profile.grasp.right.enabled = False
        profile.grasp.right.prim_path = ""
        ok, message = window.apply_teleop_profile(profile)
        self.assertTrue(ok, message)
        self.assertTrue(runtime.locomotion_configured, message)
        self.assertTrue(runtime.manager.is_locomotion_tracking)
        panel._on_manual_control_toggled(True)
        runtime.markers.update_marker_transform("right", (0, 0, 2), (0, 0, 0, 1))
        app_utils.play()
        await app_utils.update_app_async(steps=5)
        origin_before = runtime.markers.get_marker_world_pose("origin")[0]
        target_before = runtime.manager.get_input_world_position("right")
        slider = ui_test.find(
            "Profile locomotion//Frame/**/FloatSlider[*].identifier=='teleop_manual_left_thumbstick_y'"
        )
        self.assertIsNotNone(slider)
        # Let deferred Property docking finish before placing the pointer-test window.
        await slider.undock()
        for other in ui.Workspace.get_windows():
            if other.title != window.title and other.visible:
                other.visible = False
                self.addCleanup(setattr, other, "visible", True)
        window.width = min(800, ui.Workspace.get_main_window_width() - 20)
        window.height = 1030
        window.setPosition(10, 10)
        await app_utils.update_app_async(steps=2)
        await slider.focus()
        await ui_test.input.emulate_mouse_drag_and_drop(
            slider.center, slider.center + Vec2(slider.size.x * 0.4, 0), human_delay_speed=1
        )
        self.assertGreater(panel._thumbstick_models[("left", "y")].get_value_as_float(), 0.5)
        await app_utils.update_app_async(steps=60)
        origin_after = runtime.markers.get_marker_world_pose("origin")[0]
        target_after = runtime.manager.get_input_world_position("right")
        self.assertGreater(origin_after[0] - origin_before[0], 0.05)
        self.assertAlmostEqual(target_after[0] - target_before[0], origin_after[0] - origin_before[0], delta=0.001)
        panel._thumbstick_models[("left", "y")].set_value(0.0)
        await app_utils.update_app_async(steps=2)
        slider = ui_test.find(
            "Profile locomotion//Frame/**/FloatSlider[*].identifier=='teleop_manual_right_thumbstick_x'"
        )
        self.assertIsNotNone(slider)
        await ui_test.input.emulate_mouse_drag_and_drop(
            slider.center, slider.center + Vec2(slider.size.x * 0.4, 0), human_delay_speed=1
        )
        self.assertGreater(
            panel._thumbstick_models[("right", "x")].get_value_as_float(),
            0.5,
            f"Slider at {slider.position}, size {slider.size}; app width {ui.Workspace.get_main_window_width()}",
        )
        await app_utils.update_app_async(steps=30)
        self.assertGreater(abs(runtime.markers.get_marker_world_pose("origin")[1][2]), 0.01)
        app_utils.stop()
        await app_utils.update_app_async()
        restored = runtime.markers.get_marker_world_pose("origin")[0]
        self.assertAlmostEqual(restored[0], origin_before[0], delta=0.001)

    async def test_closing_one_view_preserves_other_view_and_runtime(self) -> None:
        """Keep controller state and connection ownership after closing either view."""
        first = self._window("Shared teleop first")
        runtime = acquire_interactive_runtime()
        profile = TeleopProfile()
        profile.session.marker_scale = 0.123
        runtime.markers.set_controller_meshes_visible(False)
        profile.session.controller_meshes_visible = False
        self.assertTrue(runtime.apply_profile(profile)[0])
        second = self._window("Shared teleop second")
        self.assertIs(first._teleop_manager, second._teleop_manager)
        self.assertAlmostEqual(runtime.markers.frame_scale, 0.123)
        self.assertFalse(runtime.markers.controller_meshes_visible)
        first.destroy()
        self.assertFalse(runtime.closed)
        self.assertIs(runtime, acquire_interactive_runtime())
        self.assertEqual(second.collect_teleop_profile(), profile)
        second.destroy()
        self.assertFalse(runtime.closed)

    async def test_core_application_does_not_invoke_panel_configuration_callbacks(self) -> None:
        """Apply controllers in core and hydrate widgets without repeating actions."""
        window = self._window("Core profile presentation")
        stage = stage_utils.get_current_stage()
        body = UsdGeom.Xform.Define(stage, "/World/Body").GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(body)
        profile = TeleopProfile()
        profile.floating.right.settings = {"prim_path": "/World/Body", "target_rot_z_deg": 23.5}
        profile.floating.right.enabled = True
        with (
            patch.object(window._floating_panel, "_on_toggle") as toggle,
            patch.object(window._floating_panel, "_on_path_changed") as configure,
        ):
            ok, message = window.apply_teleop_profile(profile)
            self.assertTrue(ok, message)
            toggle.assert_not_called()
            configure.assert_not_called()
        self.assertTrue(window._floating_panel._desired_enabled["right"])
        self.assertTrue(window._runtime.manager.is_floating_side_assigned("right"))

    async def test_ik_apply_publishes_and_keeps_end_effector_choices(self) -> None:
        """IK Apply reaches the shared runtime and later publishes keep every validated link selectable."""
        window = self._window("IK apply")
        runtime = window.runtime
        panel = window._ik_panel
        links = ["base", "forearm", "tool0"]
        panel._get_field("right", "path").model.set_value("/World/Arm")
        result = IKValidationResult(valid=True, message="ok", link_names=links, is_fixed_base=True)
        with (
            patch.object(panel._ik, "validate", return_value=result),
            patch.object(panel._ik, "compute_arm_dofs", return_value=None),
        ):
            panel._configure_side("right")
        self.assertTrue(runtime.configured["ik"]["right"])
        self.assertEqual(runtime.capture_profile().ik.right.settings["ee_link"], "tool0")
        runtime.publish()
        self.assertEqual(panel._link_names["right"], links)
        self.assertEqual(panel._get_ee_link_name("right"), "tool0")
        self.assertTrue(panel._configured["right"])

    async def test_panels_publish_edits_only_after_construction(self) -> None:
        """Panels are constructed with the shared runtime and publish edits once the window is built."""
        window = self._window("Constructed panels")
        for name, panel in window._profile_panels.items():
            self.assertIs(panel._runtime, window.runtime)
            self.assertEqual(panel._profile_section, name)
            self.assertFalse(panel._rendering_profile)

    async def test_grasp_failure_reaches_views_and_preserves_the_other_side(self) -> None:
        """A live binding failure shows recovery guidance and leaves the other side active."""
        window = self._window("Grasp failure")
        runtime = window.runtime
        panel = window._grasp_panel
        profile = runtime.capture_profile()
        profile.grasp.left.enabled = profile.grasp.right.enabled = True
        runtime.configured["grasp"] = {"left": True, "right": True}
        runtime.grasp.set_side_tracking_enabled("left", True)
        runtime.grasp.set_side_tracking_enabled("right", True)
        runtime.record_section("grasp", profile.grasp)
        panel._on_timeline_play(None)
        revision = runtime.revision
        snapshot = SimpleNamespace(inputs=SimpleNamespace(trigger_value=0.5))

        def write(side: str, _value: float) -> None:
            if side == "left":
                raise RuntimeError("Cannot bind live grasp")

        with (
            patch.object(type(runtime.grasp), "is_enabled", new_callable=PropertyMock, return_value=True),
            patch.object(
                runtime.grasp,
                "is_side_tracking_enabled",
                side_effect=lambda side: runtime.grasp._tracking_enabled[side],
            ),
            patch.object(runtime.grasp, "get_side_drive_settings", return_value=("trigger", None, None)),
            patch.object(runtime.grasp, "set_input", side_effect=write) as set_input,
            patch("isaacsim.replicator.teleop.teleop_manager.carb.log_error") as log_error,
        ):
            runtime.manager._update_grasp_inputs(snapshot, snapshot)
            runtime.manager._update_grasp_inputs(snapshot, snapshot)
            self.assertEqual(set_input.call_count, 3)
            log_error.assert_called_once()
            self.assertTrue(runtime.grasp.is_side_tracking_enabled("right"))
        self.assertEqual(runtime.revision, revision + 1)
        self.assertFalse(runtime.capture_profile().grasp.left.enabled)
        self.assertTrue(runtime.capture_profile().grasp.right.enabled)
        self.assertFalse(runtime.configured["grasp"]["left"])
        self.assertTrue(runtime.configured["grasp"]["right"])
        self.assertIn("Cannot bind live grasp", panel._ss("left").status_label.text)
        self.assertIn("Apply and Enable", panel._ss("left").status_label.text)
        self.assertEqual(panel._ss("left").enable_btn.text, "Enable")
        self.assertEqual(panel._ss("right").status_label.text, "Active")
        panel._on_timeline_stop(None)
        self.assertIn("Cannot bind live grasp", panel._ss("left").status_label.text)
        runtime.configured["grasp"]["left"] = True
        runtime.record_section("grasp", runtime.capture_profile().grasp)
        self.assertNotIn("grasp.left", runtime.issues)
        self.assertNotIn("Cannot bind", panel._ss("left").status_label.text)
