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

r"""Tests for arm inspection, derivation, measurement, and the gates over a loaded arm.

The controlled test is the two shipped arms. Both had their definitions derived
by hand, so a derivation that reads the asset and does not reproduce them is
either wrong or has found an error in a hand-derived value - and the two arms
were chosen to differ in every way a definition can\\: one puts its articulation
root on the joint anchoring it to the world and the other on the prim the
reference lands on, one ends in a bare flange and the other in a hand whose
finger joints share the articulation, and one ships a default pose that is
exactly singular.

That last one is why a starting posture is tested as a requirement rather than a
convenience. A differential solver started where the UR3e's asset ships has a
direction it cannot move in at any joint rate.
"""

from __future__ import annotations

import re
from unittest.mock import patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.replicator.teleop.arm_bringup as arm_bringup
import numpy as np
import omni.kit.test
import omni.replicator.core
import omni.timeline
import omni.usd
from isaacsim.replicator.teleop import (
    ARM_GATES,
    derive_arm_spec_async,
    get_arm_spec,
    inspect_arm_asset_async,
    load_arms_async,
    measure_arm_frames_async,
    register_arm_spec,
    setup_arm_controllers_async,
    stop_arm_controllers,
    unregister_arm_spec,
    validate_arm_spec,
    verify_arm_async,
)

UR3E_ASSET = "/Isaac/Robots/UniversalRobots/ur3e/ur3e.usd"
FRANKA_ASSET = "/Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd"

# A key naming a position in the DOF array rather than a joint. A derived
# definition has to satisfy the same guard a shipped one does, because a
# derivation that persisted an index would put one into every definition made
# with it.
_INDEX_LIKE_KEY = re.compile(r"(^|_)(num|count|counts|index|indices|dof|dofs)(_|$)")

# Measured on the shipped arms at their declared starting postures, as the
# smallest singular value of the end-effector Jacobian.
UR3E_HOME_MANIPULABILITY = 0.12190
FRANKA_HOME_MANIPULABILITY = 0.22441

# The UR3e's authored default pose is exactly singular. Held as a bound rather
# than an equality because it is a numerical zero.
SINGULAR_BOUND = 1.0e-9

# Both shipped arms reach along their end-effector link's own +Z and declare the
# same rotation offset. Only one of them carries the geometry that pins the roll,
# which is what makes this one measurement rather than two.
SHIPPED_OFFSET = (180.0, 0.0, 90.0)
ALIGNMENT_ONLY_OFFSET = (180.0, 0.0, 180.0)


def _structural_keys(value: object) -> list[str]:
    """Collect every schema key in a definition, treating joint maps as leaves.

    Args:
        value: Definition or nested fragment.

    Returns:
        Schema key names.
    """
    keys: list[str] = []
    if isinstance(value, dict):
        for key, item in value.items():
            keys.append(str(key))
            if str(key) != "home_joint_positions":
                keys += _structural_keys(item)
    elif isinstance(value, (list, tuple)):
        for item in value:
            keys += _structural_keys(item)
    return keys


class TestArmAssetInspection(omni.kit.test.AsyncTestCase):
    """Characterize what an arm asset states about itself with nothing simulated."""

    async def setUp(self) -> None:
        """Create an empty stage the inspection must leave alone."""
        await app_utils.update_app_async()
        omni.replicator.core.orchestrator.set_capture_on_play(False)
        await stage_utils.create_new_stage_async()
        stage_utils.define_prim("/World", "Xform")
        await app_utils.update_app_async()

    async def tearDown(self) -> None:
        """Drain Replicator and release the stage."""
        omni.timeline.get_timeline_interface().stop()
        await app_utils.update_app_async()
        await omni.replicator.core.orchestrator.wait_until_complete_async()
        if stage_utils.is_stage_set() or omni.usd.get_context().get_stage() is not None:
            stage_utils.close_stage()
            await app_utils.update_app_async()

    async def test_inspection_leaves_the_open_stage_exactly_as_it_found_it(
        self,
    ) -> None:
        """The asset is composed elsewhere, so this runs before anything is loaded."""
        stage = stage_utils.get_current_stage()
        before = sorted(str(prim.GetPath()) for prim in stage.Traverse())
        await inspect_arm_asset_async(UR3E_ASSET)
        self.assertEqual(sorted(str(prim.GetPath()) for prim in stage.Traverse()), before)

    async def test_inspection_reports_what_arm_ik_needs(self) -> None:
        """Every structural fact a definition carries is read from the asset."""
        report = await inspect_arm_asset_async(UR3E_ASSET)
        self.assertTrue(report["configurable"])
        self.assertEqual(report["issues"], [])
        self.assertEqual(report["root_link_name"], "base_link")
        self.assertEqual(report["ee_link_name"], "wrist_3_link")
        self.assertEqual(report["mount_link_name"], "wrist_3_link")
        self.assertEqual(
            report["chain_joints"],
            list(get_arm_spec("ur3e")["end_effector"]["chain_joints"]),
        )
        self.assertEqual(report["off_chain_joints"], [])
        self.assertEqual(report["articulation_roots"], ["root_joint"])
        self.assertEqual(report["tool_axis_label"], "+Z")
        self.assertAlmostEqual(report["linear_unit_scale"], 1.0, places=6)
        self.assertAlmostEqual(report["meters_per_unit"], 1.0, places=6)

    async def test_the_fixed_base_is_reported_as_evidence_and_never_as_an_answer(
        self,
    ) -> None:
        """A world-anchoring joint is how a fixed base is authored, and it is not proof.

        Whether PhysX treats the articulation as fixed also depends on where the
        articulation root sits, so nothing read while the timeline is stopped can
        settle it and `drivable` is never True.
        """
        for asset in (UR3E_ASSET, FRANKA_ASSET):
            report = await inspect_arm_asset_async(asset)
            self.assertIsNone(report["drivable"], asset)
            self.assertIn(
                "not observable while the timeline is stopped",
                report["drivable_reason"],
            )
            self.assertFalse(report["fixed_base"]["observable_while_stopped"])
            self.assertIsNotNone(report["fixed_base"]["world_anchor_joint_name"])
            self.assertIn("fixed_base gate", report["fixed_base"]["settled_by"])

    async def test_the_two_shipped_arms_place_their_articulation_root_differently(
        self,
    ) -> None:
        """One asset puts it on the world-anchoring joint and the other on the reference root.

        Both are fixed-base arms, so the convention is worth reporting and is not
        a requirement, which is why it is a field of the evidence rather than an
        issue.
        """
        ur3e = await inspect_arm_asset_async(UR3E_ASSET)
        franka = await inspect_arm_asset_async(FRANKA_ASSET)
        self.assertTrue(ur3e["fixed_base"]["articulation_root_on_world_anchor"])
        self.assertFalse(franka["fixed_base"]["articulation_root_on_world_anchor"])
        self.assertEqual(franka["articulation_roots"], ["."])
        self.assertTrue(franka["configurable"])
        self.assertEqual(franka["issues"], [])

    async def test_an_end_effector_is_the_link_where_the_arm_stops_being_serial(
        self,
    ) -> None:
        """A hand's fingertips are the chain's tips, and neither of them is the end effector."""
        report = await inspect_arm_asset_async(FRANKA_ASSET)
        self.assertEqual(report["ee_link_name"], "panda_hand")
        self.assertEqual(report["ee_link_source"], "the chain branches")
        self.assertEqual(report["distal_links"], ["panda_leftfinger", "panda_rightfinger"])
        self.assertEqual(report["off_chain_joints"], ["panda_finger_joint1", "panda_finger_joint2"])
        # The flange a further tool would bolt onto is one fixed joint short of
        # the hand, which is what the shipped definition declares.
        self.assertEqual(report["mount_link_name"], "panda_link7")

    async def test_a_caller_can_name_an_end_effector_link_of_its_own(self) -> None:
        """An arm is legitimately driven to a link short of the one the walk resolves."""
        report = await inspect_arm_asset_async(UR3E_ASSET, ee_link_name="wrist_1_link")
        self.assertEqual(report["ee_link_name"], "wrist_1_link")
        self.assertEqual(report["ee_link_source"], "named by the caller")
        self.assertEqual(
            report["chain_joints"],
            [
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
            ],
        )
        self.assertEqual(report["off_chain_joints"], ["wrist_2_joint", "wrist_3_joint"])

    async def test_a_link_that_is_not_on_the_chain_is_reported_rather_than_accepted(
        self,
    ) -> None:
        """Naming a link the walk never reaches is an authoring mistake with a named remedy."""
        report = await inspect_arm_asset_async(UR3E_ASSET, ee_link_name="no_such_link")
        self.assertIn("no_chain", report["issue_kinds"])
        self.assertFalse(report["configurable"])

    async def test_an_unresolvable_asset_path_raises_rather_than_reporting_an_issue(
        self,
    ) -> None:
        """A path naming nothing is the caller's error, not a finding about an arm."""
        with self.assertRaises(ValueError):
            await inspect_arm_asset_async("/Isaac/Robots/NoSuchVendor/no_such_arm.usd")
        with self.assertRaises(ValueError):
            await inspect_arm_asset_async("   ")

    async def test_inspection_agrees_with_the_derivation_on_every_shared_field(
        self,
    ) -> None:
        """Two passes over one asset that disagreed would make the cheap one useless."""
        for asset in (UR3E_ASSET, FRANKA_ASSET):
            inspected = await inspect_arm_asset_async(asset)
            derived = await derive_arm_spec_async(asset)
            for field in (
                "root_link_name",
                "ee_link_name",
                "mount_link_name",
                "chain_joints",
                "off_chain_joints",
                "distal_links",
                "tool_axis_label",
                "roll_source",
                "linear_unit_scale",
            ):
                self.assertEqual(inspected[field], derived[field], f"{asset}: {field}")


class TestArmSpecDerivation(omni.kit.test.AsyncTestCase):
    """Characterize the definition derived from an arm asset against the hand-authored one."""

    async def setUp(self) -> None:
        """Create an empty stage the derivation must leave alone."""
        await app_utils.update_app_async()
        omni.replicator.core.orchestrator.set_capture_on_play(False)
        await stage_utils.create_new_stage_async()
        stage_utils.define_prim("/World", "Xform")
        await app_utils.update_app_async()

    async def tearDown(self) -> None:
        """Drop registrations, drain Replicator, and release the stage."""
        unregister_arm_spec()
        omni.timeline.get_timeline_interface().stop()
        await app_utils.update_app_async()
        await omni.replicator.core.orchestrator.wait_until_complete_async()
        if stage_utils.is_stage_set() or omni.usd.get_context().get_stage() is not None:
            stage_utils.close_stage()
            await app_utils.update_app_async()

    async def test_derivation_leaves_the_open_stage_exactly_as_it_found_it(
        self,
    ) -> None:
        """The asset is composed elsewhere, so this runs before anything is loaded."""
        stage = stage_utils.get_current_stage()
        before = sorted(str(prim.GetPath()) for prim in stage.Traverse())
        await derive_arm_spec_async(UR3E_ASSET, name="ur3e_derived")
        self.assertEqual(sorted(str(prim.GetPath()) for prim in stage.Traverse()), before)

    async def test_the_shipped_structural_fields_are_reproduced_from_the_asset(
        self,
    ) -> None:
        """Every field that is a fact about the asset has to come back the same."""
        for name, asset in (("ur3e", UR3E_ASSET), ("franka", FRANKA_ASSET)):
            report = await derive_arm_spec_async(asset, name=name)
            self.assertEqual(report["blockers"], [], f"{name}: {report['blockers']}")
            self.assertEqual(report["issues"], [])
            spec = report["spec"]
            shipped = get_arm_spec(name)
            self.assertEqual(spec["name"], shipped["name"])
            self.assertEqual(spec["root_xform_name"], shipped["root_xform_name"])
            self.assertEqual(spec["arm_prim_name"], shipped["arm_prim_name"])
            self.assertEqual(spec["ik"]["solver"], shipped["ik"]["solver"])
            self.assertEqual(spec["end_effector"]["link_name"], shipped["end_effector"]["link_name"])
            self.assertEqual(
                list(spec["end_effector"]["chain_joints"]),
                list(shipped["end_effector"]["chain_joints"]),
            )
            self.assertEqual(spec["mount"]["link_name"], shipped["mount"]["link_name"])
            self.assertEqual(
                spec.get("articulation_root_name"),
                shipped.get("articulation_root_name"),
            )

    async def test_the_franka_rotation_offset_is_reproduced_with_no_human_input(
        self,
    ) -> None:
        """An end effector carrying a hand pins its own roll, so the whole offset derives.

        The finger pair separates along a line, and placing that line on the
        shared convention is the roll. This is the only one of the two shipped
        arms whose offset is a measurement.
        """
        report = await derive_arm_spec_async(FRANKA_ASSET, name="franka")
        self.assertEqual(report["roll_source"], "opposing distal body pair")
        self.assertAlmostEqual(report["roll_degrees"], -90.0, places=3)
        self.assertEqual(
            tuple(report["spec"]["end_effector"]["rotation_offset_degrees"]),
            tuple(get_arm_spec("franka")["end_effector"]["rotation_offset_degrees"]),
        )
        self.assertEqual(
            tuple(report["spec"]["end_effector"]["rotation_offset_degrees"]),
            SHIPPED_OFFSET,
        )

    async def test_a_bare_flange_pins_no_roll_and_the_derivation_says_so(self) -> None:
        """An arm ending in a bare flange carries nothing off its tool axis to read a roll from.

        The alignment still derives, so what is emitted is the alignment alone
        and the report names the roll as unsettled rather than inventing one.
        """
        report = await derive_arm_spec_async(UR3E_ASSET, name="ur3e")
        self.assertEqual(report["roll_source"], "not derivable")
        self.assertEqual(report["distal_links"], [])
        self.assertEqual(
            tuple(report["spec"]["end_effector"]["rotation_offset_degrees"]),
            ALIGNMENT_ONLY_OFFSET,
        )
        self.assertEqual(tuple(report["alignment_only_degrees"]), ALIGNMENT_ONLY_OFFSET)
        self.assertIn(
            "not derivable",
            report["spec"]["provenance"]["end_effector.rotation_offset_degrees roll"],
        )
        # The shipped definition differs from the derived one in the roll term
        # alone, which is exactly the term the asset says nothing about.
        shipped = tuple(get_arm_spec("ur3e")["end_effector"]["rotation_offset_degrees"])
        derived = tuple(report["spec"]["end_effector"]["rotation_offset_degrees"])
        self.assertEqual(shipped[:2], derived[:2])
        self.assertNotEqual(shipped[2], derived[2])

    async def test_a_supplied_roll_reproduces_the_shipped_definition_exactly(
        self,
    ) -> None:
        """The one value an arm with a bare flange needs from its caller is the roll."""
        report = await derive_arm_spec_async(UR3E_ASSET, name="ur3e", roll_degrees=-90.0)
        self.assertEqual(report["roll_source"], "supplied by the caller")
        self.assertEqual(
            tuple(report["spec"]["end_effector"]["rotation_offset_degrees"]),
            tuple(get_arm_spec("ur3e")["end_effector"]["rotation_offset_degrees"]),
        )

    async def test_a_derived_definition_names_no_dof_index_or_count(self) -> None:
        """A derivation that persisted an index would put one into every definition made with it."""
        for name, asset in (("ur3e", UR3E_ASSET), ("franka", FRANKA_ASSET)):
            spec = (await derive_arm_spec_async(asset, name=name))["spec"]
            offenders = [key for key in _structural_keys(spec) if _INDEX_LIKE_KEY.search(key)]
            self.assertEqual(
                offenders,
                [],
                f"'{name}' carries positional DOF fields {offenders}; PhysX orders DOFs by kinematic "
                "depth, so a persisted index or count is a stale copy of a runtime partition",
            )
            for joint in spec["end_effector"]["chain_joints"]:
                self.assertIsInstance(joint, str)
            for joint in spec.get("home_joint_positions", {}):
                self.assertIsInstance(joint, str)

    async def test_a_derived_definition_validates_and_registers(self) -> None:
        """Derive, register, and load compose with no definition file written."""
        report = await derive_arm_spec_async(UR3E_ASSET, name="ur3e_derived")
        self.assertEqual(validate_arm_spec(report["spec"]), [])
        self.assertEqual(register_arm_spec(report["spec"]), "ur3e_derived")
        self.assertEqual(get_arm_spec("ur3e_derived")["end_effector"]["link_name"], "wrist_3_link")

    async def test_a_conditioned_starting_posture_is_derived_where_the_asset_ships_a_singular_one(
        self,
    ) -> None:
        """The UR3e's authored default has no conditioned direction to move in at all.

        The chain's own Jacobian is authored data, so a posture that clears the
        floor is found with nothing loaded and no physics stepped. That is what
        makes a starting posture a real output of bring-up rather than a
        convenience.
        """
        report = await derive_arm_spec_async(UR3E_ASSET, name="ur3e_derived")
        home = report["conditioned_home"]
        self.assertLess(home["authored_default_manipulability"], SINGULAR_BOUND)
        self.assertGreater(home["manipulability"], 0.1)
        self.assertEqual(
            set(report["spec"]["home_joint_positions"]),
            set(get_arm_spec("ur3e")["end_effector"]["chain_joints"]),
        )
        # The search is seeded, so a derivation repeats exactly.
        repeated = await derive_arm_spec_async(UR3E_ASSET, name="ur3e_derived")
        self.assertEqual(
            report["spec"]["home_joint_positions"],
            repeated["spec"]["home_joint_positions"],
        )

    async def test_a_starting_posture_can_be_left_out(self) -> None:
        """An absent optional field stays absent instead of defaulting."""
        report = await derive_arm_spec_async(UR3E_ASSET, name="ur3e_derived", conditioned_home=False)
        self.assertNotIn("home_joint_positions", report["spec"])
        self.assertNotIn("conditioned_home", report)

    async def test_an_unresolvable_asset_path_raises_rather_than_reporting_a_blocker(
        self,
    ) -> None:
        """A path naming nothing is the caller's error, not a finding about an arm."""
        with self.assertRaises(ValueError):
            await derive_arm_spec_async("/Isaac/Robots/NoSuchVendor/no_such_arm.usd")

    async def test_the_arm_name_defaults_to_the_asset_file_name(self) -> None:
        """A caller deriving one asset should not have to name it twice."""
        report = await derive_arm_spec_async(UR3E_ASSET)
        self.assertEqual(report["spec"]["name"], "ur3e")
        self.assertEqual(report["spec"]["arm_prim_name"], "ur3e")


class TestArmMeasurementAndGates(omni.kit.test.AsyncTestCase):
    """Characterize what a loaded arm measures and what the gates make of it."""

    async def setUp(self) -> None:
        """Create an empty stage with a physics scene."""
        await app_utils.update_app_async()
        omni.replicator.core.orchestrator.set_capture_on_play(False)
        await stage_utils.create_new_stage_async()
        stage_utils.define_prim("/World", "Xform")
        stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")
        await app_utils.update_app_async()

    async def tearDown(self) -> None:
        """Stop the timeline, drain Replicator, and release the stage."""
        omni.timeline.get_timeline_interface().stop()
        await app_utils.update_app_async()
        await omni.replicator.core.orchestrator.wait_until_complete_async()
        if stage_utils.is_stage_set() or omni.usd.get_context().get_stage() is not None:
            stage_utils.close_stage()
            await app_utils.update_app_async()
        while stage_utils.is_stage_loading():
            await app_utils.update_app_async()

    async def _configure(self, arm: str) -> dict:
        """Load one shipped arm onto the bare stage and configure its IK."""
        paths = await load_arms_async({"right": arm}, {"right": ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))})
        return await setup_arm_controllers_async({"right": arm}, paths)

    async def test_bimanual_measurement_probes_each_arm_while_holding_the_other(self) -> None:
        """A one-arm probe still commands all configured sides and reports that arm's error."""
        assignments = {"left": "ur3e", "right": "ur3e"}
        paths = await load_arms_async(
            assignments,
            {
                "left": ((-1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                "right": ((1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
            },
        )
        context = await setup_arm_controllers_async(assignments, paths, workspace_samples=256)
        try:
            measured = await measure_arm_frames_async(context, probe_distance=0.02, probe_directions=((0.0, 0.0, 1.0),))
            self.assertEqual(set(measured), set(assignments))
            for side in assignments:
                probe = measured[side]["probes"][0]
                self.assertAlmostEqual(probe["commanded_distance"], 0.02, places=5)
                self.assertLess(probe["position_error"], 0.02, (side, probe))
                self.assertGreater(probe["travelled_distance"], 0.005, (side, probe))
        finally:
            stop_arm_controllers(context)

    async def test_probe_restores_actual_starting_state_without_declared_home(self) -> None:
        """Restore the measured articulation state when no home posture is declared."""
        context = await self._configure("ur3e")
        try:
            robot = context["robots"]["right"]
            positions = np.asarray(robot.get_dof_positions().numpy(), dtype=np.float32)
            arm_index = context["controller"].get_arm_dof_indices("right")[0]
            positions[0, arm_index] += 0.05
            robot.set_dof_positions(positions)
            robot.set_dof_position_targets(positions)
            await app_utils.update_app_async(steps=2)
            starting_positions = np.asarray(robot.get_dof_positions().numpy(), dtype=np.float64).copy()
            context["specs"]["right"] = dict(context["specs"]["right"])
            context["specs"]["right"].pop("home_joint_positions", None)

            await arm_bringup._probe_tracking_async(
                context,
                "right",
                distance=0.02,
                directions=((0.0, 0.0, 1.0),),
                settle_steps=2,
            )

            restored_positions = np.asarray(robot.get_dof_positions().numpy(), dtype=np.float64)
            np.testing.assert_allclose(restored_positions, starting_positions, atol=1.0e-4)
        finally:
            stop_arm_controllers(context)

    async def test_probe_restores_starting_state_after_failure(self) -> None:
        """Restore the arm in cleanup when commanding a probe raises."""
        context = await self._configure("ur3e")
        try:
            robot = context["robots"]["right"]
            starting_positions = np.asarray(robot.get_dof_positions().numpy(), dtype=np.float64).copy()

            async def fail_after_displacing_arm(*_args: object, **_kwargs: object) -> None:
                displaced_positions = starting_positions.astype(np.float32)
                displaced_positions[0, 0] += 0.05
                robot.set_dof_positions(displaced_positions)
                robot.set_dof_position_targets(displaced_positions)
                raise RuntimeError("probe failed")

            with patch.object(arm_bringup, "move_arms_to_targets_async", side_effect=fail_after_displacing_arm):
                with self.assertRaisesRegex(RuntimeError, "probe failed"):
                    await arm_bringup._probe_tracking_async(
                        context,
                        "right",
                        distance=0.02,
                        directions=((0.0, 0.0, 1.0),),
                        settle_steps=2,
                    )

            restored_positions = np.asarray(robot.get_dof_positions().numpy(), dtype=np.float64)
            np.testing.assert_allclose(restored_positions, starting_positions, atol=1.0e-4)
        finally:
            stop_arm_controllers(context)

    async def test_the_two_tool_axis_readings_agree_on_a_shipped_arm(self) -> None:
        """The asset's authored joint frames and the simulated Jacobian are independent paths.

        Neither is evidence on its own. A definition built on the wrong
        end-effector link keeps both self-consistent and moves them apart.
        """
        context = await self._configure("ur3e")
        try:
            measured = (await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),)))["right"]
            self.assertEqual(measured["tool_axis_label"], "+Z")
            self.assertLess(measured["tool_axis_disagreement_degrees"], 1.0e-3)
            self.assertIsNotNone(measured["simulated_tool_axis"])
            self.assertAlmostEqual(measured["alignment_error_degrees"], 0.0, places=3)
        finally:
            stop_arm_controllers(context)

    async def test_the_declared_roll_is_read_back_out_of_the_shipped_offset(
        self,
    ) -> None:
        """The offset is compared with a measured one term by term, not only as one angle."""
        context = await self._configure("ur3e")
        try:
            measured = (await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),)))["right"]
            self.assertAlmostEqual(measured["declared_roll_degrees"], -90.0, places=6)
            self.assertEqual(measured["roll_term"], "Z")
            self.assertEqual(measured["roll_source"], "not derivable")
        finally:
            stop_arm_controllers(context)

    async def test_a_hand_on_the_end_effector_link_measures_the_roll_the_definition_declares(
        self,
    ) -> None:
        """The Franka's finger pair resolves the shipped quarter turn to within a thousandth of a degree."""
        context = await self._configure("franka")
        try:
            measured = (await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),)))["right"]
            self.assertEqual(measured["roll_source"], "opposing distal body pair")
            self.assertEqual(measured["lateral_pair"], ["panda_leftfinger", "panda_rightfinger"])
            self.assertAlmostEqual(measured["roll_degrees"], -90.0, places=3)
            self.assertLess(abs(measured["roll_correction_degrees"]), 1.0e-3)
            self.assertLess(measured["offset_disagreement_degrees"], 1.0e-3)
        finally:
            stop_arm_controllers(context)

    async def test_the_manipulability_readings_agree_and_match_the_published_figures(
        self,
    ) -> None:
        """The articulation's Jacobian and the authored chain's are two paths to one number."""
        for arm, expected in (
            ("ur3e", UR3E_HOME_MANIPULABILITY),
            ("franka", FRANKA_HOME_MANIPULABILITY),
        ):
            context = await self._configure(arm)
            try:
                measured = (await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),)))["right"]
                self.assertAlmostEqual(measured["manipulability"], expected, places=4, msg=arm)
                self.assertLess(measured["manipulability_disagreement"], 0.05 * expected, arm)
                # The asset's own default pose is reported beside the declared
                # one, and on the UR3e it is exactly singular.
                self.assertLess(measured["authored_default_manipulability"], SINGULAR_BOUND, arm)
            finally:
                stop_arm_controllers(context)
            await stage_utils.create_new_stage_async()
            stage_utils.define_prim("/World", "Xform")
            stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")
            await app_utils.update_app_async()

    async def test_the_measured_reach_sits_under_the_bound_the_links_impose(
        self,
    ) -> None:
        """A sampled envelope and a sum of link lengths are independent, and one bounds the other."""
        context = await self._configure("ur3e")
        try:
            measured = (await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),)))["right"]
            self.assertGreater(measured["reach_headroom"], 0.0)
            self.assertGreater(measured["envelope"]["reach_max"], 0.7)
            self.assertLess(measured["envelope"]["reach_max"], measured["chain_length_bound"])
            self.assertAlmostEqual(measured["base_drift"], 0.0, places=6)
        finally:
            stop_arm_controllers(context)

    async def test_tracking_error_is_direction_dependent_and_reported_as_a_spread(
        self,
    ) -> None:
        """A single published figure is one sample of a spread, which this arm's covers tenfold."""
        context = await self._configure("ur3e")
        try:
            measured = (await measure_arm_frames_async(context))["right"]
            self.assertEqual(measured["probe_statuses"], ["tracked"])
            self.assertEqual(len(measured["probes"]), 6)
            self.assertLess(measured["worst_position_error"], 0.005)
            self.assertGreater(measured["worst_position_error"], measured["best_position_error"])
            for probe in measured["probes"]:
                self.assertAlmostEqual(probe["commanded_distance"], 0.100, places=4)
        finally:
            stop_arm_controllers(context)

    async def test_every_gate_passes_on_both_shipped_arms(self) -> None:
        """The gates have to pass the working hardware or they assert a standard nothing meets."""
        for arm in ("ur3e", "franka"):
            context = await self._configure(arm)
            try:
                measured = await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),))
                report = await verify_arm_async(context, measured=measured)
                side = report["sides"]["right"]
                self.assertTrue(report["passed"], f"{arm}: {side['findings']}")
                self.assertEqual(side["failed_gates"], [], arm)
                self.assertEqual(set(side["gates"]), set(ARM_GATES), arm)
            finally:
                stop_arm_controllers(context)
            await stage_utils.create_new_stage_async()
            stage_utils.define_prim("/World", "Xform")
            stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")
            await app_utils.update_app_async()

    async def test_the_fixed_base_gate_counts_jacobian_columns_against_dofs(
        self,
    ) -> None:
        """A fixed base carries one column per DOF; a floating base prepends six.

        There is no near miss between the two, which is why the gate reports the
        difference rather than a tolerance.
        """
        for arm, dofs in (("ur3e", 6), ("franka", 9)):
            context = await self._configure(arm)
            try:
                measured = await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),))
                gate = (await verify_arm_async(context, measured=measured))["sides"]["right"]["gates"]["fixed_base"]
                self.assertEqual(gate["num_dofs"], dofs, arm)
                self.assertEqual(gate["jacobian_columns"], dofs, arm)
                self.assertEqual(gate["column_disagreement"], 0, arm)
                self.assertTrue(gate["simulation_says_fixed"] and gate["usd_says_fixed"], arm)
            finally:
                stop_arm_controllers(context)
            await stage_utils.create_new_stage_async()
            stage_utils.define_prim("/World", "Xform")
            stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")
            await app_utils.update_app_async()

    async def test_the_dof_partition_gate_names_the_off_chain_joints_and_never_counts_them(
        self,
    ) -> None:
        """The Franka's finger joints share its articulation and IK never writes to them."""
        context = await self._configure("franka")
        try:
            measured = await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),))
            gate = (await verify_arm_async(context, measured=measured))["sides"]["right"]["gates"]["dof_partition"]
            self.assertEqual(
                gate["off_chain_dof_names"],
                ["panda_finger_joint1", "panda_finger_joint2"],
            )
            self.assertEqual(gate["chain_from_joint_graph"], gate["chain_from_dof_indices"])
            self.assertEqual(gate["joint_count_disagreement"], 0)
            self.assertEqual(gate["arm_dof_indices"], [0, 1, 2, 3, 4, 5, 6])
            # The hand's own joint is off the chain too, and the gate reports the
            # overlap so that a definition naming a finger on its chain fails
            # here rather than by fighting itself at run time.
            self.assertEqual(gate["grasp_dof_indices"], [7])
            self.assertEqual(gate["grasp_dof_names"], ["panda_finger_joint1"])
            self.assertEqual(gate["shared_dof_indices"], [])
        finally:
            stop_arm_controllers(context)

    async def test_the_hand_gate_compares_measured_travel_against_the_authored_map(self) -> None:
        """The hand is commanded open then closed, and the travel is checked against the joint map.

        The predicted number comes from the map's target range clipped to the
        joint's authored limits, which is independent of the position the
        articulation reports after the move.
        """
        context = await self._configure("franka")
        try:
            measured = await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),))
            gate = (await verify_arm_async(context, measured=measured))["sides"]["right"]["gates"]["hand_actuates"]
            self.assertTrue(gate["checked"])
            self.assertTrue(gate["passed"], gate)
            self.assertEqual(gate["grasp_dof_names"], ["panda_finger_joint1"])
            # A prismatic finger travelling 40 mm, authored in metres and
            # enforced in metres.
            self.assertAlmostEqual(gate["predicted_travel"], 0.04, places=4)
            self.assertGreater(gate["measured_travel"], 0.0)
            self.assertLess(gate["relative_travel_disagreement"], 0.1, gate)
            self.assertAlmostEqual(
                gate["travel_disagreement"],
                abs(gate["predicted_travel"] - gate["measured_travel"]),
                places=6,
            )

            joint = gate["joints"]["panda_finger_joint1"]
            self.assertTrue(joint["limits_read"] and joint["actuated"])
            self.assertAlmostEqual(joint["commanded_range"], joint["authored_limit_span"], places=4)
        finally:
            stop_arm_controllers(context)

    async def test_the_hand_gate_does_not_apply_to_an_arm_with_a_bare_flange(self) -> None:
        """An arm declaring no hand reports the gate as not checked and never fails on it.

        The gate is the only one that is conditional, so an arm that ends in a
        flange has to pass the set without having anything to actuate.
        """
        context = await self._configure("ur3e")
        try:
            measured = await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),))
            report = (await verify_arm_async(context, measured=measured))["sides"]["right"]
            gate = report["gates"]["hand_actuates"]
            self.assertFalse(gate["checked"])
            self.assertTrue(gate["passed"])
            self.assertEqual(gate["grasp_dof_names"], [])
            self.assertNotIn("joints", gate)
            self.assertEqual(report["failed_gates"], [])
        finally:
            stop_arm_controllers(context)

    async def test_the_joint_limit_gate_compares_authored_degrees_against_enforced_radians(
        self,
    ) -> None:
        """An asset authoring radians into a degrees attribute reads a factor of 57 apart here."""
        context = await self._configure("ur3e")
        try:
            measured = await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),))
            gate = (await verify_arm_async(context, measured=measured))["sides"]["right"]["gates"]["joint_limits"]
            self.assertTrue(gate["passed"], gate)
            self.assertEqual(gate["unreadable_joints"], [])
            self.assertEqual(len(gate["joints"]), 6)
            for entry in gate["joints"]:
                self.assertLess(entry["disagreement"], 1.0e-3, entry)
            # This arm turns a full circle either way on five joints and a half
            # circle on its elbow. Both are authored in degrees and enforced in
            # radians, so agreeing on two different bounds is what makes the
            # comparison evidence rather than a tautology.
            self.assertEqual(
                {round(entry["enforced"][1], 5) for entry in gate["joints"]},
                {round(np.pi, 5), round(2.0 * np.pi, 5)},
            )
            elbow = next(entry for entry in gate["joints"] if entry["joint"] == "elbow_joint")
            self.assertAlmostEqual(elbow["authored"][1], np.pi, places=4)
            self.assertAlmostEqual(elbow["enforced"][1], np.pi, places=4)
        finally:
            stop_arm_controllers(context)

    async def test_verification_needs_the_timeline_playing(self) -> None:
        """Most of the gates observe a simulated articulation, so a stopped one has nothing to read."""
        context = await self._configure("ur3e")
        try:
            measured = await measure_arm_frames_async(context, probe_directions=((0.0, 0.0, 1.0),))
            omni.timeline.get_timeline_interface().stop()
            await app_utils.update_app_async(steps=2)
            with self.assertRaises(RuntimeError):
                await verify_arm_async(context, measured=measured)
            with self.assertRaises(RuntimeError):
                await measure_arm_frames_async(context)
        finally:
            stop_arm_controllers(context)
