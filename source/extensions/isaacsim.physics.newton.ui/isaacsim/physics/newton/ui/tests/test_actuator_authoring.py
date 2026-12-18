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

"""Regression tests for actuator readiness, UI lifecycle, and undoable creation."""

from unittest.mock import patch

import omni.kit.commands
import omni.kit.test
import omni.kit.ui_test as ui_test
import omni.kit.undo
import omni.ui as ui
import omni.usd
from isaacsim.core.experimental.utils import app as app_utils
from isaacsim.physics.newton.ui import actuator_authoring
from isaacsim.physics.newton.ui.actuator_dialog import ActuatorDialog
from isaacsim.physics.newton.ui.newton_commands import CreateNewtonActuatorCommand
from isaacsim.physics.newton.ui.newton_menu import NewtonMenu
from pxr import Gf, UsdGeom, UsdPhysics


class TestActuatorAuthoring(omni.kit.test.AsyncTestCase):
    """Exercise real widgets and USD edits using local, synthetic articulations."""

    async def setUp(self) -> None:
        """Open an empty stage with a stopped timeline."""
        super().setUp()
        app_utils.stop()
        self.context = omni.usd.get_context()
        await self.context.new_stage_async()
        self.stage = self.context.get_stage()
        self.dialog = None
        # Keep unrelated Properties widgets from authoring defaults while testing the dialog.
        self._properties_window = ui.Workspace.get_window("Property")
        self._properties_visible = self._properties_window.visible if self._properties_window else False
        if self._properties_window:
            self._properties_window.visible = False
        omni.kit.undo.clear_history()

    async def tearDown(self) -> None:
        """Release windows and stage state between tests."""
        if self.dialog:
            self.dialog.destroy()
        app_utils.stop()
        omni.kit.undo.clear_history()
        await self.context.close_stage_async()
        if self._properties_window:
            self._properties_window.visible = self._properties_visible
        super().tearDown()

    def _make_robot(self, root_on: str = "container", prefix: str = "/Robot") -> tuple[str, str]:
        """Build two rigid links with a fixed base and a sibling revolute joint."""
        stage = self.stage
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        container = UsdGeom.Xform.Define(stage, prefix).GetPrim()
        for link in ("base", "arm"):
            prim = UsdGeom.Cube.Define(stage, f"{prefix}/{link}").GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(prim)
            UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(1.0)
        fixed = UsdPhysics.FixedJoint.Define(stage, f"{prefix}/fixed")
        fixed.CreateBody1Rel().SetTargets([f"{prefix}/base"])
        joint = UsdPhysics.RevoluteJoint.Define(stage, f"{prefix}/hinge")
        joint.CreateBody0Rel().SetTargets([f"{prefix}/base"])
        joint.CreateBody1Rel().SetTargets([f"{prefix}/arm"])
        joint.CreateAxisAttr("Z")
        for constraint in (fixed, joint):
            constraint.CreateLocalPos0Attr(Gf.Vec3f(0.0))
            constraint.CreateLocalPos1Attr(Gf.Vec3f(0.0))
            constraint.CreateLocalRot0Attr(Gf.Quatf(1.0))
            constraint.CreateLocalRot1Attr(Gf.Quatf(1.0))
        root = {"container": container, "body": stage.GetPrimAtPath(f"{prefix}/base"), "joint": fixed.GetPrim()}[
            root_on
        ]
        UsdPhysics.ArticulationRootAPI.Apply(root)
        return str(root.GetPath()), str(joint.GetPath())

    def _choose(self, schema: str) -> None:
        """Select a drive or explicitly enable an optional stage."""
        if schema in self.dialog._enabled:
            self.dialog._enabled[schema].set_value(True)
        else:
            index = next(i for i, item in enumerate(self.dialog._drives) if item.schema == schema)
            self.dialog._controller.get_item_value_model().set_value(index)

    async def _reveal(self, field: object) -> None:
        """Scroll a control into view before sending mouse or keyboard input."""
        frame = self.dialog._parameters
        top = field.widget.screen_position_y
        if (
            top < frame.screen_position_y
            or top + field.widget.computed_height > frame.screen_position_y + frame.computed_height
        ):
            frame.scroll_y += top - frame.screen_position_y
            await app_utils.update_app_async(steps=3)

    async def _click_controller(self, schema: str) -> None:
        """Choose a native popup row with mouse input and verify the actual selection."""
        combo = ui_test.find("Create Newton Actuator//Frame/**/ComboBox[*].identifier=='actuator_controller'")
        await self._reveal(combo)
        index = next(i for i, item in enumerate(self.dialog._drives) if item.schema == schema)
        await combo.click()
        # The test app's native ComboBox rows are 20 px tall and are not exposed to UI queries.
        await ui_test.emulate_mouse_move_and_click(
            ui_test.Vec2(
                combo.widget.screen_position_x + 40,
                combo.widget.screen_position_y + combo.widget.computed_height + 10 + 20 * index,
            )
        )
        await app_utils.update_app_async(steps=3)
        self.assertEqual(self.dialog._controller.get_item_value_model().as_int, index)

    async def _toggle(self, schema: str) -> None:
        """Toggle an optional stage through its visible checkbox."""
        previous = self.dialog._enabled[schema].as_bool
        checkbox = ui_test.find(f"Create Newton Actuator//Frame/**/CheckBox[*].identifier=='{schema}'")
        await self._reveal(checkbox)
        await checkbox.click()
        await app_utils.update_app_async(steps=3)
        self.assertEqual(self.dialog._enabled[schema].as_bool, not previous)

    async def test_valid_delay_survives_invalid_drive_fields(self) -> None:
        """A valid delay survives drive switches while shared gains are incomplete or invalid."""
        root, _ = self._make_robot()
        self.dialog = ActuatorDialog(self.context)
        await app_utils.update_app_async(steps=3)
        await self._toggle("NewtonActuatorDelayAPI")
        for invalid_gain in ("", "-1"):
            await self._click_controller("NewtonPDControlAPI")
            await ui_test.find("Create Newton Actuator//Frame/**/StringField[*].identifier=='newton:kp'").input(
                invalid_gain, clear_before_input=True
            )
            await ui_test.find("Create Newton Actuator//Frame/**/StringField[*].identifier=='newton:delaySteps'").input(
                "2", clear_before_input=True
            )
            await self._click_controller("NewtonPIDControlAPI")
            self.assertTrue(self.dialog._enabled["NewtonActuatorDelayAPI"].as_bool)
            self.assertFalse(self.dialog._create_button.enabled)
            self.assertIn("kp", self.dialog._status.text)
            await ui_test.find("Create Newton Actuator//Frame/**/StringField[*].identifier=='newton:kp'").input(
                "32", clear_before_input=True
            )
            self.assertTrue(self.dialog._create_button.enabled, self.dialog._status.text)
            self.assertEqual(self.dialog._status.text, "")
            self.assertEqual(self.dialog._read_configuration()["NewtonActuatorDelayAPI"]["newton:delaySteps"], 2)
        await ui_test.find("Create Newton Actuator//Frame/**/Button[*].identifier=='actuator_create'").click()
        await app_utils.update_app_async(steps=3)
        prim = self.stage.GetPrimAtPath(root + "/Actuators/newton_actuator")
        self.assertTrue(prim.HasAPI("NewtonPIDControlAPI"))
        self.assertTrue(prim.HasAPI("NewtonActuatorDelayAPI"))
        self.assertEqual(prim.GetAttribute("newton:delaySteps").Get(), 2)

    async def test_switch_drives_and_type_visible_fields(self) -> None:
        """Drive selection replaces its fields without changing optional stages or shared gains."""
        self._make_robot()
        NewtonMenu.instance._on_actuator_create_click()
        self.dialog = NewtonMenu.instance._actuator_dialog
        model = self.dialog._controller
        self.assertEqual(
            [model.get_item_value_model(i).as_string for i in model.get_item_children()], ["PD", "PID", "Neural"]
        )
        await app_utils.update_app_async(steps=3)
        for index in (0, 1, 2, 0, 1, 2, 1, 0):
            await self._click_controller(self.dialog._drives[index].schema)
            fields = ui_test.find_all("Create Newton Actuator//Frame/**/StringField[*]")
            self.assertEqual(sum(f.widget.identifier.startswith("newton:") for f in fields), (4, 6, 2)[index])
            self.assertEqual(len(self.dialog._read_configuration()), 1)
            self.assertEqual(self.dialog._create_button.enabled, index != 2)
        self.assertNotIn("newton:constEffort", self.dialog._models)
        for name, value in (("kp", "32"), ("kd", "8"), ("bias", "1")):
            await ui_test.find(f"Create Newton Actuator//Frame/**/StringField[*].identifier=='newton:{name}'").input(
                value, clear_before_input=True
            )
        await self._click_controller("NewtonPIDControlAPI")
        self.assertEqual(self.dialog._read_configuration()["NewtonPIDControlAPI"]["newton:kp"], 32)

    async def test_stage_fields_match_schemas(self) -> None:
        """All enabled stages expose their schema fields once, including multiple clamps."""
        self._make_robot()
        self.dialog = ActuatorDialog(self.context)
        for enabled in (True, False, True):
            for model in self.dialog._enabled.values():
                model.set_value(enabled)
            for drive in self.dialog._drives:
                self._choose(drive.schema)
                await app_utils.update_app_async(steps=3)
                configuration = self.dialog._read_configuration()
                fields = ui_test.find_all("Create Newton Actuator//Frame/**/StringField[*]")
                self.assertCountEqual(
                    [f.widget.identifier for f in fields if f.widget.identifier.startswith("newton:")],
                    [
                        spec.name
                        for item in self.dialog._items
                        if item.schema in configuration
                        for spec in item.attributes
                    ],
                )
        buttons = ui_test.find_all("Create Newton Actuator//Frame/**/Button[*]")
        self.assertCountEqual([button.widget.text for button in buttons], ["Refresh", "Cancel", "Create"])

    async def test_neural_and_optional_stages_are_independent(self) -> None:
        """Enabling modifiers preserves the selected drive and cannot hide its validation errors."""
        self._make_robot()
        self.dialog = ActuatorDialog(self.context)
        await app_utils.update_app_async(steps=3)
        await self._click_controller("NewtonNeuralControlAPI")
        await self._toggle("NewtonActuatorDelayAPI")
        await self._toggle("NewtonMaxEffortClampingAPI")
        self.assertFalse(self.dialog._create_button.enabled)
        self.assertIn("modelPath", self.dialog._status.text)
        for schema in ("NewtonPDControlAPI", "NewtonPIDControlAPI"):
            await self._click_controller(schema)
            self.assertTrue(self.dialog._create_button.enabled, self.dialog._status.text)
            self.assertEqual(self.dialog._status.text, "")
            self.assertEqual(
                set(self.dialog._read_configuration()), {schema, "NewtonActuatorDelayAPI", "NewtonMaxEffortClampingAPI"}
            )
            await self._click_controller("NewtonNeuralControlAPI")
            self.assertFalse(self.dialog._create_button.enabled)
        await self._toggle("NewtonActuatorDelayAPI")
        self.assertIn("NewtonNeuralControlAPI", self.dialog._read_configuration())
        self.assertFalse(self.dialog._create_button.enabled)

    async def test_optional_stage_validation_and_toggle_recovery(self) -> None:
        """Disabled drafts cannot block Create; enabled invalid settings remain visible and block it."""
        root, _ = self._make_robot()
        self.dialog = ActuatorDialog(self.context)
        await app_utils.update_app_async(steps=3)
        for schema, name, invalid, valid in (
            ("NewtonPositionBasedClampingAPI", "lookupEfforts", "40", "40, 80, 40"),
            ("NewtonActuatorDelayAPI", "delaySteps", "-1", "2"),
            ("NewtonMaxEffortClampingAPI", "maxEffort", "-1", "100"),
        ):
            self.dialog._models["newton:lookupPositions"].set_value("-1, 0, 1")
            self.dialog._models[f"newton:{name}"].set_value(invalid)
            self.assertTrue(self.dialog._create_button.enabled, self.dialog._status.text)
            await self._toggle(schema)
            self.assertFalse(self.dialog._create_button.enabled)
            await self._click_controller("NewtonPIDControlAPI")
            self.assertFalse(self.dialog._create_button.enabled)
            await self._toggle(schema)
            self.assertTrue(self.dialog._create_button.enabled, self.dialog._status.text)
            self.assertEqual(self.dialog._status.text, "")
            await self._toggle(schema)
            self.assertFalse(self.dialog._create_button.enabled)
            field = ui_test.find(f"Create Newton Actuator//Frame/**/StringField[*].identifier=='newton:{name}'")
            await self._reveal(field)
            await field.input(valid, clear_before_input=True)
            self.assertTrue(self.dialog._create_button.enabled, self.dialog._status.text)
            await self._toggle(schema)
        await ui_test.find("Create Newton Actuator//Frame/**/Button[*].identifier=='actuator_create'").click()
        await app_utils.update_app_async(steps=3)
        prim = self.stage.GetPrimAtPath(root + "/Actuators/newton_actuator")
        self.assertTrue(prim.HasAPI("NewtonPIDControlAPI"))
        for schema in self.dialog._enabled:
            self.assertFalse(prim.HasAPI(schema))

    async def test_validation_recovers_after_missed_input_callbacks(self) -> None:
        """App updates validate controller and field edits even when input callbacks are skipped."""
        self._make_robot()
        self.dialog = ActuatorDialog(self.context)
        for schema in ("NewtonPDControlAPI", "NewtonPIDControlAPI"):
            self._choose("NewtonNeuralControlAPI")
            self.assertFalse(self.dialog._create_button.enabled)
            self.assertIn("modelPath", self.dialog._status.text)
            with patch.object(self.dialog, "_validate"):
                self._choose(schema)
            self.assertFalse(self.dialog._create_button.enabled)
            await app_utils.update_app_async(steps=3)
            self.assertTrue(self.dialog._create_button.enabled, self.dialog._status.text)
            self.assertEqual(self.dialog._status.text, "")
            self.assertEqual(set(self.dialog._read_configuration()), {schema})

            field = ui_test.find("Create Newton Actuator//Frame/**/StringField[*].identifier=='newton:kp'")
            await field.input("-1", clear_before_input=True)
            self.assertFalse(self.dialog._create_button.enabled)
            self.assertIn("kp", self.dialog._status.text)
            await field.input("32", clear_before_input=True)
            self.assertTrue(self.dialog._create_button.enabled)
            self.assertEqual(self.dialog._status.text, "")

        for value, enabled in (("-1", False), ("8", True)):
            with patch.object(self.dialog, "_validate"):
                self.dialog._models["newton:kd"].set_value(value)
            await app_utils.update_app_async(steps=3)
            self.assertEqual(self.dialog._create_button.enabled, enabled)
            self.assertEqual(bool(self.dialog._status.text), not enabled)

        with patch(
            "isaacsim.physics.newton.ui.actuator_dialog.validate_configuration",
            wraps=actuator_authoring.validate_configuration,
        ) as validate:
            await app_utils.update_app_async(steps=3)
            validate.assert_not_called()

    async def test_readiness_tracks_fields_stage_and_playback(self) -> None:
        """Keep Create disabled for missing targets, invalid input, duplicate names, and playback."""
        self.dialog = ActuatorDialog(self.context)
        self.assertFalse(self.dialog._create_button.enabled)
        self._make_robot()
        await app_utils.update_app_async(steps=3)
        self.assertTrue(self.dialog._create_button.enabled, self.dialog._status.text)
        for value in ("", "oops", "-1", "nan", "inf", "1e39"):
            self.dialog._models["newton:kp"].set_value(value)
            self.assertFalse(self.dialog._create_button.enabled, value)
        self.dialog._models["newton:kp"].set_value("32")
        self.assertTrue(self.dialog._create_button.enabled)
        self.dialog._name.set_value("bad/name")
        self.assertFalse(self.dialog._create_button.enabled)
        self.dialog._name.set_value("newton_actuator")
        self.stage.DefinePrim("/Robot/Actuators/newton_actuator", "NewtonActuator")
        await app_utils.update_app_async(steps=3)
        self.assertFalse(self.dialog._create_button.enabled)
        self.stage.RemovePrim("/Robot/Actuators")
        await app_utils.update_app_async(steps=3)
        with patch.object(app_utils, "is_stopped", return_value=False):
            await app_utils.update_app_async(steps=2)
            self.assertFalse(self.dialog._create_button.enabled)
        await app_utils.update_app_async(steps=2)
        self.assertTrue(self.dialog._create_button.enabled)
        layer = self.stage.GetSessionLayer()
        self.stage.SetEditTarget(layer)
        layer.SetPermissionToEdit(False)
        try:
            await app_utils.update_app_async(steps=2)
            self.assertFalse(self.dialog._create_button.enabled)
        finally:
            layer.SetPermissionToEdit(True)
        await app_utils.update_app_async(steps=2)
        self.assertTrue(self.dialog._create_button.enabled)
        self.stage.SetEditTarget(self.stage.GetRootLayer())
        self.stage.RemovePrim("/Robot/hinge")
        await app_utils.update_app_async(steps=3)
        self.assertFalse(self.dialog._create_button.enabled)
        await self.context.new_stage_async()
        await app_utils.update_app_async(steps=3)
        self.assertFalse(self.dialog._create_button.enabled)

    async def test_optional_settings_validation_and_creation(self) -> None:
        """Validate optional settings, create with a real click, and round-trip the full USD edit."""
        from newton.actuators import parse_actuator_prim

        root, joint = self._make_robot()
        before = self.stage.GetRootLayer().ExportToString()
        self.dialog = ActuatorDialog(self.context)
        self.dialog._models["newton:kp"].set_value("32")
        for schema, values in {
            "NewtonMaxEffortClampingAPI": {"maxEffort": "100"},
            "NewtonEffortSpeedClampingAPI": {"maxMotorEffort": "90", "saturationEffort": "120", "velocityLimit": "15"},
            "NewtonPositionBasedClampingAPI": {"lookupPositions": "-1, 0, 1", "lookupEfforts": "40, 80, 40"},
            "NewtonActuatorDelayAPI": {"delaySteps": "2"},
        }.items():
            self._choose(schema)
            for name, value in values.items():
                self.dialog._models[f"newton:{name}"].set_value(value)
        for name, invalid, valid in (
            ("delaySteps", "-1", "2"),
            ("delaySteps", "1.5", "2"),
            ("lookupEfforts", "40", "40, 80, 40"),
            ("velocityLimit", "0", "15"),
        ):
            self.dialog._models[f"newton:{name}"].set_value(invalid)
            self.assertFalse(self.dialog._create_button.enabled)
            self.dialog._models[f"newton:{name}"].set_value(valid)
        self.assertTrue(self.dialog._create_button.enabled, self.dialog._status.text)
        await app_utils.update_app_async(steps=3)
        await ui_test.find("Create Newton Actuator//Frame/**/Button[*].identifier=='actuator_create'").click()
        await app_utils.update_app_async(steps=3)
        self.assertIsNone(self.dialog.window)
        prim = self.stage.GetPrimAtPath(root + "/Actuators/newton_actuator")
        parsed = parse_actuator_prim(prim)
        self.assertEqual(parsed.target_path, joint)
        self.assertEqual(parsed.control_kwargs["kp"], 32)
        self.assertEqual(len(parsed.component_specs), 4)
        authored = self.stage.GetRootLayer().ExportToString()
        omni.kit.undo.undo()
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), before)
        omni.kit.undo.redo()
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), authored)
        import carb
        import warp as wp
        from isaacsim.physics.newton import NewtonConfig, switch_newton_solver
        from isaacsim.physics.newton.impl.newton_stage import NewtonStage

        self.addCleanup(wp.set_device, wp.get_device())
        settings = carb.settings.get_settings()
        setting = "/exts/isaacsim.physics.newton/capture_graph_physics_step"
        self.addCleanup(settings.set, setting, settings.get(setting))
        scene = UsdPhysics.Scene.Define(self.stage, "/PhysicsScene").GetPrim()
        scene.ApplyAPI("NewtonSceneAPI")
        switch_newton_solver("mujoco", scene)
        lifecycle = NewtonStage(NewtonConfig(use_cuda_graph=False, disable_physx_fabric_tracker=False), device="cpu")
        try:
            lifecycle.initialize_newton("cpu")
            self.assertTrue(lifecycle.initialized)
        finally:
            lifecycle.init()
            lifecycle.timeline_event_sub = None

    async def test_cancel_reopen_and_preserve_optional_settings(self) -> None:
        """Cancel edits nothing, reopening cancels teardown, and switching drives preserves delay."""
        self._make_robot()
        before = self.stage.GetRootLayer().ExportToString()
        self.dialog = ActuatorDialog(self.context)
        self._choose("NewtonActuatorDelayAPI")
        self.dialog._models["newton:delaySteps"].set_value("invalid")
        self.assertFalse(self.dialog._create_button.enabled)
        self._choose("NewtonPIDControlAPI")
        self.assertFalse(self.dialog._create_button.enabled)
        self.dialog._enabled["NewtonActuatorDelayAPI"].set_value(False)
        self.assertTrue(self.dialog._create_button.enabled, self.dialog._status.text)
        self._choose("NewtonActuatorDelayAPI")
        self.assertFalse(self.dialog._create_button.enabled)
        self.dialog._models["newton:delaySteps"].set_value("2")
        self._choose("NewtonPDControlAPI")
        self.assertTrue(self.dialog._create_button.enabled)
        self.assertEqual(self.dialog._read_configuration()["NewtonActuatorDelayAPI"]["newton:delaySteps"], 2)
        self.dialog.request_close()
        self.dialog.show()
        await app_utils.update_app_async(steps=3)
        self.assertTrue(self.dialog.window.visible)
        await ui_test.find("Create Newton Actuator//Frame/**/Button[*].identifier=='actuator_cancel'").click()
        await app_utils.update_app_async(steps=3)
        self.assertIsNone(self.dialog.window)
        self.assertIsNone(self.dialog._update_sub)
        self.assertIsNone(self.dialog._notice)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), before)

    async def test_joint_membership_session_undo_and_failed_write(self) -> None:
        """Discover container/body/joint roots and roll back partial authoring in the chosen layer."""
        for kind in ("container", "body", "joint"):
            root, joint = self._make_robot(root_on=kind, prefix="/" + kind)
            self.assertIn(joint, actuator_authoring.find_articulation_joints(self.stage)[root])
        original = self.stage.GetRootLayer().ExportToString()
        self.stage.SetEditTarget(self.stage.GetSessionLayer())
        session_before = self.stage.GetSessionLayer().ExportToString()
        command = CreateNewtonActuatorCommand(self.stage, root, joint, {"NewtonPDControlAPI": {"newton:kp": 32.0}})
        command.do()
        command.undo()
        self.assertEqual(self.stage.GetSessionLayer().ExportToString(), session_before)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), original)
        author = actuator_authoring.author_actuator

        def fail_after_writing(stage: object, *args: object) -> object:
            prim = author(stage, *args)
            if stage == self.stage:
                raise RuntimeError("Injected write failure")
            return prim

        with patch.object(actuator_authoring, "author_actuator", side_effect=fail_after_writing):
            with self.assertRaisesRegex(RuntimeError, "Injected write failure"):
                command.do()
        self.assertEqual(self.stage.GetSessionLayer().ExportToString(), session_before)
        self.stage.GetPrimAtPath(joint).SetActive(False)
        with self.assertRaises(ValueError):
            command.do()
