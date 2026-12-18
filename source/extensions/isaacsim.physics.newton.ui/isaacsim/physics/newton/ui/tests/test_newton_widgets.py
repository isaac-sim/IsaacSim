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

"""Tests for Newton API schema apply widgets and remove affordances."""

from types import SimpleNamespace
from typing import Any
from unittest.mock import MagicMock, patch

import omni.kit.property.usd as usd_property
from omni.kit.property.usd.usd_property_widget import UsdPropertyUiEntry
from omni.kit.property.usd.usd_property_widget_builder import UsdPropertiesWidgetBuilder
from omni.kit.test.async_unittest import AsyncTestCase
from pxr import Sdf, Usd, UsdPhysics

from ..mujoco_widgets import mujoco_schema_menu_items
from ..newton_schemas import _NEWTON_SCENE_SCHEMA, ExtendedNewtonSceneWidget
from ..newton_widgets import _base_api_schemas, ignored_schemas, newton_schema_menu_items
from ..utils import (
    NewtonWidgetBase,
    build_remove_schema_frame_header,
    switch_solver,
)


class NewtonWidgetTests(AsyncTestCase):
    """Validate Newton custom widgets cover remove and ignore the auto parent path."""

    async def test_physx_ui_finishes_registering_newton_widgets(self) -> None:
        """Finish PhysX UI startup when Newton includes abstract schema bases."""
        from omni.kit.property.physics import is_parent_schema_group_registered

        self.assertTrue(is_parent_schema_group_registered("PhysX"))

    async def test_abstract_schemas_are_not_authorable_widgets(self) -> None:
        """Exclude abstract typed bases without hiding concrete power-supply schemas."""
        from omni.kit.property.physics import Manager
        from omni.kit.property.physics.utils import get_widget_name

        from ..newton_schemas import NewtonUiDefinitions, get_newton_schema_names

        prim_types, _ = get_newton_schema_names()
        self.assertIsNotNone(Manager.instance)
        widget_names = {
            widget.name
            for widget in Manager.instance._frame_widget.get_subwidgets()
            if widget.parent_schema == "newton"
        }
        for name in prim_types:
            self.assertIsNotNone(Usd.SchemaRegistry().FindConcretePrimDefinition(name), msg=name)
        self.assertNotIn("NewtonPowerSupply", prim_types)
        self.assertNotIn(get_widget_name("NewtonPowerSupply"), widget_names)
        for name in ("NewtonDCSource", "NewtonBattery"):
            self.assertIn(name, prim_types)
            self.assertNotIn(name, NewtonUiDefinitions.ignore)
            self.assertIn(get_widget_name(name), widget_names)

    async def test_kamino_apply_reconciles_solver_selection_and_undo(self) -> None:
        """Apply Kamino through the menu and undo its solver token/schema changes together."""
        import omni.kit.undo
        import omni.usd

        context = omni.usd.get_context()
        await context.new_stage_async()
        stage = context.get_stage()
        prim = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").GetPrim()
        prim.ApplyAPI("MjcSceneAPI")
        original_schemas = prim.GetAppliedSchemas()
        try:
            with omni.kit.undo.group():
                switch_solver(prim, "kamino")
            self.assertTrue(prim.HasAPI("NewtonKaminoSceneAPI"))
            self.assertFalse(prim.HasAPI("MjcSceneAPI"))
            self.assertEqual(prim.GetAttribute("newton:solver").Get(), "kamino")
            omni.kit.undo.undo()
            self.assertTrue(prim.HasAPI("MjcSceneAPI"))
            self.assertFalse(prim.HasAPI("NewtonKaminoSceneAPI"))
            self.assertEqual(prim.GetAppliedSchemas(), original_schemas)
            self.assertFalse(prim.GetAttribute("newton:solver").HasAuthoredValueOpinion())
        finally:
            await context.close_stage_async()

    def test_invalid_dynamics_selection_preserves_scene(self) -> None:
        """Reject invalid combinations before changing any scene opinions."""
        from ..newton_commands import SwitchNewtonSolverCommand

        stage = Usd.Stage.CreateInMemory()
        prim = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").GetPrim()
        prim.ApplyAPI("MjcSceneAPI")
        before = stage.GetRootLayer().ExportToString()
        for solver, dynamics in (("kamino", "invalid"), ("xpbd", "scc")):
            with self.subTest(solver=solver, dynamics=dynamics):
                command = SwitchNewtonSolverCommand(prim, solver, dynamics)
                self.assertFalse(command.do())
                self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    async def test_scc_menu_apply_switch_and_undo(self) -> None:
        """Expose all SCC properties and undo the derived schema, selection and solver switch together."""
        import omni.kit.undo
        import omni.usd

        context = omni.usd.get_context()
        await context.new_stage_async()
        prim = UsdPhysics.Scene.Define(context.get_stage(), "/World/PhysicsScene").GetPrim()
        switch_solver(prim, "mujoco")
        before = context.get_stage().GetRootLayer().ExportToString()
        item = next(item for item in newton_schema_menu_items if item.schema == "NewtonKaminoSccSceneAPI")
        definition = Usd.SchemaRegistry().FindAppliedAPIPrimDefinition(item.schema)
        self.assertEqual({spec.name for spec in item.attributes}, set(definition.GetPropertyNames()))
        try:
            with omni.kit.undo.group():
                item.apply_fn(prim)
            self.assertTrue(prim.HasAPI("NewtonKaminoSccSceneAPI"))
            self.assertFalse(prim.HasAPI("MjcSceneAPI"))
            self.assertEqual(prim.GetAttribute("newton:kamino:dynamicsSolver").Get(), "scc")
            with omni.kit.undo.group():
                switch_solver(prim, "xpbd")
            self.assertFalse(prim.HasAPI("NewtonKaminoSceneAPI"))
            omni.kit.undo.undo()
            self.assertTrue(prim.HasAPI("NewtonKaminoSccSceneAPI"))
            omni.kit.undo.undo()
            self.assertEqual(context.get_stage().GetRootLayer().ExportToString(), before)
        finally:
            await context.close_stage_async()

    async def test_remove_base_schema_removes_derived_providers_and_undoes(self) -> None:
        """Remove an inherited schema's providers together so removal is effective and undo restores them."""
        import omni.kit.undo
        import omni.usd

        context = omni.usd.get_context()
        await context.new_stage_async()
        prim = UsdPhysics.Scene.Define(context.get_stage(), "/World/PhysicsScene").GetPrim()
        switch_solver(prim, "kamino", dynamics_solver="scc")
        before = context.get_stage().GetRootLayer().ExportToString()
        widget = NewtonWidgetBase("Physics/Newton", "Kamino", "Kamino", "NewtonKaminoSceneAPI")
        widget._payload = MagicMock()
        widget._payload.get_stage.return_value = context.get_stage()
        widget._payload.get_paths.return_value = [prim.GetPath()]
        try:
            with patch.object(widget, "_request_refresh"):
                widget.on_remove_schema()
            self.assertFalse(prim.HasAPI("NewtonKaminoSceneAPI"))
            self.assertFalse(prim.HasAPI("NewtonKaminoSccSceneAPI"))
            omni.kit.undo.undo()
            self.assertEqual(context.get_stage().GetRootLayer().ExportToString(), before)
        finally:
            widget.clean()
            await context.close_stage_async()

    async def test_remove_schema_undo_keeps_later_edits(self) -> None:
        """Undo a schema removal without reverting edits made afterwards to the prim or its children."""
        import omni.kit.undo
        import omni.usd

        context = omni.usd.get_context()
        await context.new_stage_async()
        stage = context.get_stage()
        prim = stage.DefinePrim("/World/Robot", "Xform")
        child = stage.DefinePrim("/World/Robot/Link", "Xform")
        prim.ApplyAPI("NewtonArticulationRootAPI")
        schemas = prim.GetAppliedSchemas()
        widget = NewtonWidgetBase(
            "Physics/Newton", "Newton Articulation Root", "Newton Articulation Root", "NewtonArticulationRootAPI"
        )
        widget._payload = MagicMock()
        widget._payload.get_stage.return_value = stage
        widget._payload.get_paths.return_value = [prim.GetPath()]
        try:
            with patch.object(widget, "_request_refresh"):
                widget.on_remove_schema()
            self.assertFalse(prim.HasAPI("NewtonArticulationRootAPI"))
            # Scripts and tools edit the stage without going through undoable commands.
            prim.CreateAttribute("user:note", Sdf.ValueTypeNames.Int).Set(1)
            child.CreateAttribute("user:note", Sdf.ValueTypeNames.Int).Set(2)
            stage.DefinePrim("/World/Robot/Added", "Xform")
            omni.kit.undo.undo()
            self.assertEqual(prim.GetAppliedSchemas(), schemas)
            self.assertEqual(prim.GetAttribute("user:note").Get(), 1)
            self.assertEqual(child.GetAttribute("user:note").Get(), 2)
            self.assertTrue(stage.GetPrimAtPath("/World/Robot/Added"))
            omni.kit.undo.redo()
            self.assertFalse(prim.HasAPI("NewtonArticulationRootAPI"))
            omni.kit.undo.undo()
            self.assertEqual(prim.GetAppliedSchemas(), schemas)
            self.assertEqual(prim.GetAttribute("user:note").Get(), 1)
        finally:
            widget.clean()
            await context.close_stage_async()

    async def test_solver_switch_undo_keeps_later_edits(self) -> None:
        """Undo a solver switch without reverting edits made afterwards to the scene or its children."""
        import omni.kit.undo
        import omni.usd

        context = omni.usd.get_context()
        await context.new_stage_async()
        stage = context.get_stage()
        prim = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").GetPrim()
        switch_solver(prim, "mujoco")
        schemas = prim.GetAppliedSchemas()
        try:
            with omni.kit.undo.group():
                switch_solver(prim, "kamino", dynamics_solver="scc")
            self.assertTrue(prim.HasAPI("NewtonKaminoSccSceneAPI"))
            # Scripts and tools edit the stage without going through undoable commands.
            prim.CreateAttribute("user:note", Sdf.ValueTypeNames.Int).Set(1)
            stage.DefinePrim("/World/PhysicsScene/Added", "Xform")
            omni.kit.undo.undo()
            self.assertEqual(prim.GetAppliedSchemas(), schemas)
            self.assertEqual(prim.GetAttribute("newton:solver").Get(), "mujoco")
            self.assertFalse(prim.GetAttribute("newton:kamino:dynamicsSolver").HasAuthoredValueOpinion())
            self.assertEqual(prim.GetAttribute("user:note").Get(), 1)
            self.assertTrue(stage.GetPrimAtPath("/World/PhysicsScene/Added"))
            omni.kit.undo.redo()
            self.assertEqual(prim.GetAttribute("newton:kamino:dynamicsSolver").Get(), "scc")
            omni.kit.undo.undo()
            self.assertEqual(prim.GetAppliedSchemas(), schemas)
            self.assertEqual(prim.GetAttribute("user:note").Get(), 1)
        finally:
            await context.close_stage_async()

    def test_schema_command_undo_restores_edit_layer(self) -> None:
        """Leave the edit layer as it was when the edited schemas come from a weaker layer or a variant."""
        from ..newton_commands import RemoveNewtonSchemaCommand, SwitchNewtonSolverCommand

        def scene_in_weaker_layer() -> tuple[Usd.Stage, Sdf.Layer, Usd.Prim]:
            stage = Usd.Stage.CreateInMemory()
            weaker = Sdf.Layer.CreateAnonymous()
            stage.GetRootLayer().subLayerPaths.append(weaker.identifier)
            with Usd.EditContext(stage, weaker):
                prim = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").GetPrim()
                prim.ApplyAPI("NewtonKaminoSccSceneAPI")
            return stage, weaker, prim

        commands = {
            "remove": lambda prim: RemoveNewtonSchemaCommand(prim, "NewtonKaminoSceneAPI"),
            "switch": lambda prim: SwitchNewtonSolverCommand(prim, "xpbd"),
        }
        for name, make_command in commands.items():
            with self.subTest(command=name, target="stronger layer without an opinion on the prim"):
                stage, _weaker, prim = scene_in_weaker_layer()
                schemas, before = prim.GetAppliedSchemas(), stage.GetRootLayer().ExportToString()
                command = make_command(prim)
                command.do()
                self.assertFalse(prim.HasAPI("NewtonKaminoSceneAPI"))
                command.undo()
                self.assertEqual(prim.GetAppliedSchemas(), schemas)
                self.assertEqual(stage.GetRootLayer().ExportToString(), before)

            with self.subTest(command=name, target="stronger layer edited after the command"):
                stage, _weaker, prim = scene_in_weaker_layer()
                schemas = prim.GetAppliedSchemas()
                command = make_command(prim)
                command.do()
                prim.CreateAttribute("user:note", Sdf.ValueTypeNames.Int).Set(1)
                command.undo()
                self.assertEqual(prim.GetAppliedSchemas(), schemas)
                self.assertEqual(prim.GetAttribute("user:note").Get(), 1)

            with self.subTest(command=name, target="variant"):
                stage = Usd.Stage.CreateInMemory()
                prim = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").GetPrim()
                variant_set = prim.GetVariantSets().AddVariantSet("solver")
                variant_set.AddVariant("kamino")
                variant_set.SetVariantSelection("kamino")
                with variant_set.GetVariantEditContext():
                    prim.ApplyAPI("NewtonKaminoSccSceneAPI")
                    schemas, before = prim.GetAppliedSchemas(), stage.GetRootLayer().ExportToString()
                    command = make_command(prim)
                command.do()
                self.assertFalse(prim.HasAPI("NewtonKaminoSceneAPI"))
                command.undo()
                self.assertEqual(prim.GetAppliedSchemas(), schemas)
                self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    def test_remove_schema_that_is_not_applied_records_nothing(self) -> None:
        """Leave the layer alone, on do and on undo, when the schema to remove is not applied."""
        from ..newton_commands import RemoveNewtonSchemaCommand

        stage = Usd.Stage.CreateInMemory()
        prim = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").GetPrim()
        prim.ApplyAPI("NewtonXpbdSceneAPI")
        before = stage.GetRootLayer().ExportToString()
        command = RemoveNewtonSchemaCommand(prim, "NewtonKaminoSceneAPI")
        command.do()
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)
        prim.ApplyAPI("NewtonMPMSceneAPI")
        edited = stage.GetRootLayer().ExportToString()
        command.undo()
        self.assertEqual(stage.GetRootLayer().ExportToString(), edited)

    def test_schema_command_undo_after_prim_spec_is_gone(self) -> None:
        """Do nothing on undo when the prim's opinions were deleted after the command."""
        from ..newton_commands import RemoveNewtonSchemaCommand, SwitchNewtonSolverCommand

        for make_command in (
            lambda prim: RemoveNewtonSchemaCommand(prim, "NewtonKaminoSceneAPI"),
            lambda prim: SwitchNewtonSolverCommand(prim, "xpbd"),
        ):
            stage = Usd.Stage.CreateInMemory()
            prim = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").GetPrim()
            prim.ApplyAPI("NewtonKaminoSccSceneAPI")
            command = make_command(prim)
            command.do()
            stage.RemovePrim("/World/PhysicsScene")
            before = stage.GetRootLayer().ExportToString()
            command.undo()
            self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    def test_section_rows_have_distinct_labels(self) -> None:
        """Label the rows of each schema section distinctly, without writing the labels to the stage."""
        stage = Usd.Stage.CreateInMemory()
        items = (*newton_schema_menu_items, *mujoco_schema_menu_items)
        prims = [stage.DefinePrim(f"/Prim{index}") for index in range(len(items))]
        for prim, item in zip(prims, items):
            prim.ApplyAPI(item.schema)
        before = stage.GetRootLayer().ExportToString()
        labels = {}
        for prim, item in zip(prims, items):
            widget = NewtonWidgetBase(
                "Physics/Newton",
                item.title,
                item.menu_label,
                item.schema,
                attributes=item.attributes,
                ignored_attributes=getattr(item, "ignored_attributes", None),
            )
            try:
                # The same two steps the property window runs for a section.
                rows = widget._customize_props_layout(
                    [
                        UsdPropertyUiEntry(prop.GetName(), prop.GetDisplayGroup(), prop.GetAllMetadata(), type(prop))
                        for prop in widget._filter_props_to_build(prim.GetProperties())
                    ]
                )
            finally:
                widget.clean()
            labels[item.schema] = {
                row.prop_name: UsdPropertiesWidgetBuilder.get_display_name(row.prop_name, row.metadata) for row in rows
            }
            with self.subTest(schema=item.schema):
                self.assertEqual(len(set(labels[item.schema].values())), len(rows), labels[item.schema])
                for spec in item.attributes:
                    if spec.displayName and spec.name in labels[item.schema]:
                        self.assertEqual(labels[item.schema][spec.name], spec.displayName)
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)

        scc = {
            name.removeprefix("newton:kamino:scc:"): label for name, label in labels["NewtonKaminoSccSceneAPI"].items()
        }
        self.assertEqual(scc["bilateral:numericalSolver"], "Bilateral Numerical Solver")
        self.assertEqual(scc["unilateral:numericalSolver"], "Unilateral Numerical Solver")
        self.assertEqual(scc["tolerance"], "Scc Tolerance")
        self.assertEqual(scc["unilateral:apgd:tolerance"], "Apgd Tolerance")
        # A name that is already distinct keeps its short label.
        self.assertEqual(scc["unilateral:pgs:omega"], "Omega")
        self.assertEqual(labels["NewtonKaminoSceneAPI"]["newton:kamino:padmm:primalTolerance"], "Primal Tolerance")

    def test_custom_widgets_own_joint_and_solver_scene_schemas(self) -> None:
        """Own Joint and solver scene schemas with NewtonWidgetBase so they get a remove button."""
        owned = {item.schema for item in newton_schema_menu_items}
        for schema in (
            "NewtonJointAPI",
            "NewtonXpbdSceneAPI",
            "NewtonKaminoSceneAPI",
            "NewtonKaminoSccSceneAPI",
            "NewtonMPMSceneAPI",
            "NewtonPointsDeformableSimAPI",
            "NewtonMPMMaterialAPI",
            "NewtonCurvesDeformableMaterialAPI",
        ):
            self.assertIn(schema, owned)
            self.assertIn(schema, ignored_schemas)

    def test_base_apis_are_ignored_by_parent_schema_registration(self) -> None:
        """Suppress empty automatic frames for transitively applied base APIs."""
        self.assertTrue(_base_api_schemas.issubset(ignored_schemas))

    def test_ignored_schemas_remain_privately_registered(self) -> None:
        """Keep custom-widget schemas out of the generic Edit API Schema dialog."""
        for schema in (
            "NewtonJointAPI",
            "NewtonXpbdSceneAPI",
            "NewtonKaminoSceneAPI",
            "NewtonKaminoSccSceneAPI",
            "MjcSceneAPI",
            "MjcJointAPI",
        ):
            _, codes = usd_property.is_registered_schema([], schema)
            self.assertTrue(codes & usd_property.RegisteredSchemaCodes.PRIVATE)

    def test_custom_widget_applies_physics_builders_and_order(self) -> None:
        """Apply registered builders and property order inside a custom schema frame."""
        widget = NewtonWidgetBase("Physics/Newton", "Newton Joint", "Newton Joint", "NewtonJointAPI")
        first = SimpleNamespace(prop_name="newton:first", base_name="newton:first", build_fn=None, metadata={})
        second = SimpleNamespace(prop_name="newton:second", base_name="newton:second", build_fn=None, metadata={})
        builder_calls = []

        def _builder(
            stage: Any,
            prop: Any,
            prim_paths: Any,
            label_kwargs: Any,
            widget_kwargs: Any,
            marker: Any,
        ) -> str:
            builder_calls.append((stage, prop, prim_paths, label_kwargs, widget_kwargs, marker))
            return "model"

        try:
            with (
                patch(
                    "isaacsim.physics.newton.ui.utils.database.get_available_builders",
                    return_value=[[_builder, "registered"]],
                ),
                patch(
                    "isaacsim.physics.newton.ui.utils.database.get_property_order",
                    return_value=["newton:second", "newton:first"],
                ),
            ):
                ordered = widget._customize_props_layout([first, second])

            self.assertEqual(ordered, [second, first])
            self.assertEqual(
                second.build_fn("stage", "newton:second", {}, None, ["prim"], {"label": True}, {"widget": True}),
                "model",
            )
            self.assertEqual(
                builder_calls,
                [("stage", second, ["prim"], {"label": True}, {"widget": True}, "registered")],
            )
        finally:
            widget.clean()

    def test_all_schema_frames_share_one_header_builder(self) -> None:
        """Draw the Newton Scene and Apply-widget remove buttons through the same builder."""
        widget = NewtonWidgetBase("Physics/Newton", "Newton Joint", "Newton Joint", "NewtonJointAPI")
        try:
            with patch("isaacsim.physics.newton.ui.utils.build_remove_schema_frame_header") as header_mock:
                widget._build_frame_header(False, "Newton Joint")
            self.assertEqual(header_mock.call_args.args[2], "NewtonJointAPI")
            self.assertEqual(header_mock.call_args.args[3], widget.on_remove_schema)
        finally:
            widget.clean()

        scene_widget = MagicMock()
        scene_widget._payload = []
        with patch("isaacsim.physics.newton.ui.newton_schemas.build_remove_schema_frame_header") as header_mock:
            ExtendedNewtonSceneWidget._build_frame_header(scene_widget, False, "Newton Scene")
        self.assertEqual(header_mock.call_args.args[2], _NEWTON_SCENE_SCHEMA)

    def test_header_builder_is_shared_across_modules(self) -> None:
        """Import the same header builder in both widget modules."""
        from .. import newton_schemas

        self.assertIs(newton_schemas.build_remove_schema_frame_header, build_remove_schema_frame_header)

    def test_newton_scene_remove_button_requires_applied_api(self) -> None:
        """Hide remove until ``NewtonSceneAPI`` is applied on the PhysicsScene."""
        stage = Usd.Stage.CreateInMemory()
        prim = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").GetPrim()
        widget = MagicMock()
        widget._payload = [prim.GetPath()]
        widget._get_prim = MagicMock(return_value=prim)

        self.assertEqual(ExtendedNewtonSceneWidget._prims_with_schema(widget), [])
        prim.ApplyAPI(_NEWTON_SCENE_SCHEMA)
        self.assertEqual(ExtendedNewtonSceneWidget._prims_with_schema(widget), [prim])

    def test_newton_scene_remove_unapplies_schema(self) -> None:
        """Unapply ``NewtonSceneAPI`` through the undoable codeless command."""
        stage = Usd.Stage.CreateInMemory()
        prim = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").GetPrim()
        prim.ApplyAPI(_NEWTON_SCENE_SCHEMA)
        widget = MagicMock()
        widget._payload = [prim.GetPath()]
        widget._get_prim = MagicMock(return_value=prim)
        widget._prims_with_schema = MagicMock(return_value=[prim])

        with (
            patch(
                "isaacsim.physics.newton.ui.newton_schemas.unapply_codeless_api_with_dependents",
                side_effect=lambda prim, api: prim.RemoveAPI(api),
            ) as execute_mock,
            patch("isaacsim.physics.newton.ui.newton_schemas.request_property_window_refresh"),
        ):
            ExtendedNewtonSceneWidget.on_remove_schema(widget)

        self.assertFalse(prim.HasAPI(_NEWTON_SCENE_SCHEMA))
        self.assertEqual(execute_mock.call_args.args[1], _NEWTON_SCENE_SCHEMA)
