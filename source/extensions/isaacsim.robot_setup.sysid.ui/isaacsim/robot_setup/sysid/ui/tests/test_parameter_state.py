# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Pure-state coverage for the stage-first Parameters workflow."""

import omni.kit.test
from isaacsim.robot_setup.sysid.contracts.parameter_types import SysIdParameterType
from isaacsim.robot_setup.sysid.ui.parameter_state import (
    ElementKind,
    ParametersState,
    ParameterValues,
    rigid_link_rows,
)


class ParametersStateTests(omni.kit.test.AsyncTestCase):
    def setUp(self) -> None:
        self.state = ParametersState()
        self.state.refresh_inventory(
            ["/Robot/joint_a", "/Robot/joint_b"],
            ["/Robot/base", "/Robot/link_1"],
        )

    async def test_inclusion_is_independent_from_active_row(self) -> None:
        self.state.set_active("/Robot/joint_a")
        self.state.set_included("/Robot/joint_a", False)

        self.assertEqual(self.state.active_path, "/Robot/joint_a")
        self.assertFalse(self.state.elements["/Robot/joint_a"].included)
        self.assertTrue(self.state.elements["/Robot/joint_b"].included)

    async def test_inherited_values_are_shared_and_overrides_are_per_element(self) -> None:
        inherited = ParameterValues(True, 1.2, 0.2, 2.2)
        override = ParameterValues(True, 1.4, 0.4, 2.4)
        self.state.set_values("friction", inherited, set())
        self.state.set_active("/Robot/joint_a")
        self.state.set_values("friction", override)

        self.assertEqual(self.state.resolved("/Robot/joint_a", "friction"), override)
        self.assertEqual(self.state.resolved("/Robot/joint_b", "friction"), inherited)

    async def test_reset_restores_the_definition_default_not_the_shown_value(self) -> None:
        default = ParameterValues(True, 1.0, 0.0, 10.0)
        self.assertEqual(self.state.default_values(ElementKind.JOINT, "friction"), default)
        self.state.set_active("/Robot/joint_a")
        self.assertFalse(self.state.differs_from_default("friction"))

        self.assertTrue(self.state.update_field("friction", "maximum", 4.0))
        self.assertTrue(self.state.update_field("friction", "initial", 2.0))
        self.assertTrue(self.state.differs_from_default("friction"))
        # The other joint, and the other parameters of this one, are still at their defaults.
        self.assertFalse(self.state.differs_from_default("friction", {"/Robot/joint_b"}))
        self.assertFalse(self.state.differs_from_default("damping"))

        self.state.reset_to_default("friction")
        self.assertEqual(self.state.resolved("/Robot/joint_a", "friction"), default)
        self.assertFalse(self.state.differs_from_default("friction"))
        self.assertNotIn("friction", self.state.elements["/Robot/joint_a"].overrides)

    async def test_a_parameter_a_recipe_switched_off_differs_from_its_default_and_resets_to_it(self) -> None:
        self.state.set_active("/Robot/joint_a")
        self.state.select_parameter_types({"joint_friction", "joint_limit_lower_scale"})

        # The recipe changed what every joint inherits, which is no longer the default.
        self.assertFalse(self.state.resolved("/Robot/joint_a", "damping").use)
        self.assertTrue(self.state.differs_from_default("damping"))
        self.assertTrue(self.state.differs_from_default("limit_lower"))
        self.assertFalse(self.state.differs_from_default("friction"))

        self.state.reset_to_default("damping")
        self.assertEqual(
            self.state.resolved("/Robot/joint_a", "damping"), self.state.default_values(ElementKind.JOINT, "damping")
        )
        self.assertFalse(self.state.differs_from_default("damping"))
        # Only the edited joint was reset; the other one keeps the recipe's selection.
        self.assertFalse(self.state.resolved("/Robot/joint_b", "damping").use)

        # The joint limit scales are off by default, so a reset switches one the recipe selected off again.
        self.state.reset_to_default("limit_lower")
        self.assertFalse(self.state.resolved("/Robot/joint_a", "limit_lower").use)
        self.assertTrue(self.state.resolved("/Robot/joint_b", "limit_lower").use)

    async def test_a_bulk_reset_puts_every_checked_element_back_to_the_default(self) -> None:
        self.state.set_active("/Robot/joint_a")
        self.assertTrue(self.state.update_field("stiffness", "initial", 3.0))
        self.state.set_checked("/Robot/joint_a", True)
        self.state.set_checked("/Robot/joint_b", True)
        # One changed element is enough for the row to differ from the default.
        self.assertTrue(self.state.differs_from_default("stiffness"))

        self.state.reset_to_default("stiffness")
        default = self.state.default_values(ElementKind.JOINT, "stiffness")
        for path in ("/Robot/joint_a", "/Robot/joint_b"):
            self.assertEqual(self.state.resolved(path, "stiffness"), default)
        self.assertEqual(self.state.field_value("stiffness", "initial"), (default.initial, False))

    async def test_multi_selection_reports_mixed_values(self) -> None:
        self.state.set_active("/Robot/joint_a")
        self.state.set_values("friction", ParameterValues(True, 1.4, 0.0, 2.0))
        self.state.set_checked("/Robot/joint_a", True)
        self.state.set_checked("/Robot/joint_b", True)

        self.assertEqual(self.state.field_value("friction", "initial"), (1.4, True))

    async def test_validation_requires_finite_ordered_bounds(self) -> None:
        self.state.set_values("friction", ParameterValues(True, float("nan"), 0.0, 2.0))
        self.assertEqual(self.state.validation_errors(), ["joint_a / Friction Scale"])

        self.state.set_values("friction", ParameterValues(True, 1.0, 2.0, 2.0))
        self.assertEqual(self.state.validation_errors(), ["joint_a / Friction Scale"])

    async def test_numeric_edits_reject_hard_bound_and_order_violations(self) -> None:
        original = self.state.resolved("/Robot/joint_a", "friction")

        self.assertFalse(self.state.update_field("friction", "initial", -1.0))
        self.assertFalse(self.state.update_field("friction", "maximum", 11.0))
        self.assertFalse(self.state.update_field("friction", "minimum", 2.0))
        self.assertEqual(
            self.state.resolved("/Robot/joint_a", "friction"),
            original,
        )

        self.assertTrue(self.state.update_field("friction", "initial", 2.0))
        self.assertEqual(
            self.state.resolved("/Robot/joint_a", "friction").initial,
            2.0,
        )

    async def test_numeric_field_bounds_follow_related_values(self) -> None:
        self.assertEqual(self.state.field_bounds("friction", "initial"), (0.0, 10.0))
        self.assertEqual(self.state.field_bounds("friction", "minimum"), (0.0, 1.0))
        self.assertEqual(self.state.field_bounds("friction", "maximum"), (1.0, 10.0))

        self.assertTrue(self.state.update_field("friction", "initial", 2.0))
        self.assertEqual(self.state.field_bounds("friction", "minimum"), (0.0, 2.0))
        self.assertEqual(self.state.field_bounds("friction", "maximum"), (2.0, 10.0))

    async def test_returning_to_default_removes_resettable_override(self) -> None:
        default = self.state.resolved("/Robot/joint_a", "friction")

        self.assertTrue(self.state.update_field("friction", "initial", 2.0))
        self.assertIn("friction", self.state.elements["/Robot/joint_a"].overrides)
        self.assertTrue(self.state.update_field("friction", "initial", default.initial))
        self.assertNotIn(
            "friction",
            self.state.elements["/Robot/joint_a"].overrides,
        )

    async def test_materializes_stage_order_and_all_backend_families(self) -> None:
        self.state.set_included("/Robot/joint_a", False)
        run_spec = self.state.materialize()

        joint_rows = [row for row in run_spec.selected if row.dof_index >= 0]
        link_rows = [row for row in run_spec.selected if row.link_index >= 0]
        self.assertTrue(all(row.dof_index == 1 for row in joint_rows))
        self.assertEqual({row.link_index for row in link_rows}, {0, 1})
        self.assertIn(SysIdParameterType.JOINT_INTEGRAL_GAIN.value, {row.param_type for row in joint_rows})
        inertia = [
            row
            for row in link_rows
            if row.param_type == SysIdParameterType.LINK_INERTIA_LOG_CHOLESKY.value and row.link_index == 0
        ]
        self.assertEqual([row.component_index for row in inertia], list(range(6)))
        self.assertTrue(run_spec.space.include_per_link_mass)
        self.assertTrue(run_spec.space.include_com_offsets)
        self.assertTrue(run_spec.space.include_inertia_log_cholesky)

    async def test_inactive_controller_parameters_are_not_materialized(self) -> None:
        self.state.inactive_parameter_keys = {"integral_gain"}

        run_spec = self.state.materialize()
        joint_types = {row.param_type for row in run_spec.selected if row.dof_index >= 0}

        self.assertNotIn(
            SysIdParameterType.JOINT_INTEGRAL_GAIN.value,
            joint_types,
        )

    async def test_inventory_refresh_preserves_paths_and_drops_stale_selection(self) -> None:
        self.state.set_included("/Robot/joint_a", False)
        self.state.set_active("/Robot/joint_a")
        self.state.set_checked("/Robot/joint_a", True)
        self.state.refresh_inventory(
            ["/Robot/joint_b", "/Robot/joint_a", "/Robot/joint_c"],
            ["/Robot/base"],
        )

        self.assertFalse(self.state.elements["/Robot/joint_a"].included)
        self.assertEqual(self.state.elements["/Robot/joint_a"].stage_index, 1)
        self.assertEqual(self.state.active_path, "/Robot/joint_a")
        self.assertIn("/Robot/joint_a", self.state.checked_paths)
        self.state.refresh_inventory(["/Robot/joint_b"], ["/Robot/base"])
        self.assertNotIn("/Robot/joint_a", self.state.checked_paths)
        self.assertEqual(self.state.active_path, "/Robot/joint_b")

    async def test_active_row_is_independent_from_checked_rows(self) -> None:
        self.assertEqual(self.state.active_path, "/Robot/joint_a")
        self.assertEqual(self.state.checked_paths, set())

        self.state.check_all()
        self.assertEqual(
            self.state.checked_paths,
            {"/Robot/joint_a", "/Robot/joint_b"},
        )
        self.state.clear_checked()
        self.assertEqual(self.state.checked_paths, set())
        self.assertEqual(self.state.edit_paths, {"/Robot/joint_a"})

    async def test_switching_families_selects_first_available_element(self) -> None:
        self.state.set_active_kind(ElementKind.LINK)
        self.assertEqual(self.state.active_path, "/Robot/base")

    async def test_recipe_selects_matching_parameter_types_on_every_element(self) -> None:
        self.state.update_field("friction", "use", False, {"/Robot/joint_a"})
        self.state.update_field("stiffness", "initial", 2.0, {"/Robot/joint_b"})

        self.state.select_parameter_types({"joint_friction", "joint_stiffness", "link_mass"})

        selected = {
            (item.param_type, item.dof_index, item.link_index, item.initial)
            for item in self.state.materialize().selected
        }
        self.assertEqual(
            selected,
            {
                (SysIdParameterType.JOINT_FRICTION.value, 0, -1, 1.0),
                (SysIdParameterType.JOINT_FRICTION.value, 1, -1, 1.0),
                (SysIdParameterType.JOINT_STIFFNESS.value, 0, -1, 1.0),
                (SysIdParameterType.JOINT_STIFFNESS.value, 1, -1, 2.0),
                (SysIdParameterType.LINK_MASS.value, -1, 0, 1.0),
                (SysIdParameterType.LINK_MASS.value, -1, 1, 1.0),
            },
        )
        # The override that only switched friction off is now redundant.
        self.assertNotIn("friction", self.state.elements["/Robot/joint_a"].overrides)

    async def test_joints_without_a_telemetry_column_are_not_identified(self) -> None:
        self.state.refresh_inventory(
            ["/Robot/joint_b", "/Robot/joint_a"],
            ["/Robot/base", "/Robot/link_1"],
            telemetry_joint_count=1,
        )
        self.state.select_parameter_types({"joint_friction"})

        selected = self.state.materialize().selected

        # joint_b is telemetry column 0; joint_a has no column.
        self.assertEqual([(item.param_type, item.dof_index) for item in selected], [("joint_friction", 0)])
        self.assertEqual(self.state.elements["/Robot/joint_b"].stage_index, 0)
        self.assertEqual(self.state.selected_parameter_count, 1)

    async def test_joint_limit_scales_are_off_until_a_recipe_selects_them(self) -> None:
        types = {item.param_type for item in self.state.materialize().selected}
        self.assertNotIn(SysIdParameterType.JOINT_LIMIT_LOWER_SCALE.value, types)

        self.state.select_parameter_types({"joint_limit_lower_scale", "joint_limit_upper_scale"})

        parameters = self.state.materialize()
        self.assertTrue(parameters.space.include_joint_limit_scales)
        self.assertEqual(
            {item.param_type for item in parameters.selected},
            {SysIdParameterType.JOINT_LIMIT_LOWER_SCALE.value, SysIdParameterType.JOINT_LIMIT_UPPER_SCALE.value},
        )
        self.assertEqual(len(parameters.selected), 4)

    async def test_edits_survive_a_save_and_restore(self) -> None:
        """A reloaded session gets back the selection, bounds, and inclusion, not the defaults."""
        import json

        key = self.state.definitions(ElementKind.JOINT)[0].key
        self.state.set_values(key, ParameterValues(False, 1.2, 0.2, 2.2), set())
        self.state.set_values(key, ParameterValues(True, 1.4, 0.4, 2.4), {"/Robot/joint_b"})
        self.state.set_included("/Robot/joint_a", False)
        saved = json.loads(json.dumps(self.state.to_dict()))

        restored = ParametersState()
        self.assertTrue(restored.restore(saved))
        # The inventory arrives after the restore and may list the joints in another order.
        restored.refresh_inventory(["/Robot/joint_b", "/Robot/joint_a"], ["/Robot/base", "/Robot/link_1"])

        self.assertEqual(restored.defaults, self.state.defaults)
        self.assertFalse(restored.elements["/Robot/joint_a"].included)
        self.assertEqual(restored.resolved("/Robot/joint_b", key), ParameterValues(True, 1.4, 0.4, 2.4))
        self.assertEqual(restored.elements["/Robot/joint_b"].stage_index, 0)

        untouched = ParametersState()
        for unusable in (None, {}, {"defaults": {}, "elements": {"/Robot/joint_a": {"kind": "wheel"}}}):
            self.assertFalse(untouched.restore(unusable))
        self.assertEqual(untouched.defaults, ParametersState().defaults)

    async def test_link_parameters_are_grouped_and_named_by_their_group(self) -> None:
        definitions = self.state.applicable_definitions(ElementKind.LINK)

        groups: dict[str, list[str]] = {}
        for definition in definitions:
            groups.setdefault(definition.group, []).append(definition.label)
        self.assertEqual(
            groups,
            {
                "Mass": ["Scale"],
                "Center of Mass": ["Offset X", "Offset Y", "Offset Z"],
                "Inertia Tensor": ["L00", "L10", "L11", "L20", "L21", "L22"],
            },
        )

        # A message outside the table names the group, so "Scale" is not ambiguous.
        self.state.set_active("/Robot/link_1")
        self.state.set_values("mass", ParameterValues(True, float("nan"), 0.1, 10.0))
        self.assertEqual(self.state.validation_errors(), ["link_1 / Mass Scale"])


class RigidLinkRowsTests(omni.kit.test.AsyncTestCase):
    """A rigid body is listed once, at the index the solver knows it by."""

    async def test_mass_carrying_collision_prims_are_not_links(self) -> None:
        """The tutorial Franka: each link's collision mesh also carries mass properties."""
        bodies = [f"/panda/panda_link{index}" for index in range(3)]
        meshes = [f"{body}/geometry/{body.rsplit('/', 1)[-1]}" for body in bodies]

        rows = rigid_link_rows([*bodies, *meshes], set(bodies))

        self.assertEqual(rows, list(enumerate(bodies)))

    async def test_a_link_keeps_its_inventory_index(self) -> None:
        """The solver indexes the full inventory, so skipping a prim must not renumber the rest."""
        inventory = ["/robot/base", "/robot/base/collisions", "/robot/arm", "/robot/arm/collisions", "/robot/hand"]

        rows = rigid_link_rows(inventory, {"/robot/base", "/robot/arm", "/robot/hand"})

        self.assertEqual(rows, [(0, "/robot/base"), (2, "/robot/arm"), (4, "/robot/hand")])

    async def test_nested_rigid_bodies_are_all_links(self) -> None:
        inventory = ["/robot/base", "/robot/base/arm", "/robot/base/arm/hand"]

        self.assertEqual(rigid_link_rows(inventory, set(inventory)), list(enumerate(inventory)))

    async def test_links_without_a_rigid_body_are_kept(self) -> None:
        """A robot described by mass properties alone, or by its root prim, still has its links."""
        self.assertEqual(rigid_link_rows(["/robot"], set()), [(0, "/robot")])
        self.assertEqual(
            rigid_link_rows(["/robot/a", "/robot/b", "/robot/b/mesh"], set()),
            [(0, "/robot/a"), (1, "/robot/b")],
        )

    async def test_a_repeated_path_is_listed_once(self) -> None:
        self.assertEqual(rigid_link_rows(["/robot/a", "/robot/a"], {"/robot/a"}), [(0, "/robot/a")])

    async def test_materialized_links_use_their_inventory_index(self) -> None:
        state = ParametersState()
        state.refresh_inventory([], ["/robot/base", "/robot/hand"], link_indices=[0, 4])
        state.select_parameter_types({"link_mass"})

        self.assertEqual([item.link_index for item in state.materialize().selected], [0, 4])
        with self.assertRaises(ValueError):
            state.refresh_inventory([], ["/robot/base"], link_indices=[0, 4])
