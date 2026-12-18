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

"""Read-only asset assessment and shared finite-number validation regressions."""

from __future__ import annotations

import copy
from contextlib import ExitStack
from unittest.mock import patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.test
from isaacsim.core.experimental.prims import Articulation, RigidPrim, XformPrim
from isaacsim.replicator.teleop import (
    BimanualControllerProfile,
    ControllerSideProfile,
    FloatingRigidBodyController,
    GraspController,
    TeleopProfile,
    assess_teleop_target,
    classify_locomotion_target,
    get_arm_spec,
    get_floating_gripper_spec,
    resolve_teleop_profile,
    stage_assessment,
    validate_arm_spec,
    validate_floating_gripper_spec,
    validate_teleop_profile,
)
from isaacsim.replicator.teleop.stage_assessment import shared_stage_topology
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics


class TestStageAssessment(omni.kit.test.AsyncTestCase):
    """Assess procedural USDs without creating simulation wrappers or mutating layers."""

    async def setUp(self) -> None:
        """Create an isolated stage whose physics has never been initialized."""
        await stage_utils.create_new_stage_async()
        self.stage = stage_utils.get_current_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        self.stack = ExitStack()
        self.stack.enter_context(
            patch.object(Articulation, "__init__", side_effect=AssertionError("No runtime wrappers"))
        )
        self.stack.enter_context(patch.object(RigidPrim, "__init__", side_effect=AssertionError("No runtime wrappers")))
        self.stack.enter_context(patch.object(XformPrim, "__init__", side_effect=AssertionError("No runtime wrappers")))

    async def tearDown(self) -> None:
        """Release patches before draining the application's stage-close callbacks."""
        self.stack.close()
        stage_utils.close_stage()
        await app_utils.update_app_async()

    def _body(self, path: str) -> Usd.Prim:
        """Author one body as test input, with no implicit drives or default transforms."""
        prim = UsdGeom.Xform.Define(self.stage, path).GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        return prim

    def _joint(self, path: str, body0: str | None, body1: str, *, fixed: bool = False) -> UsdPhysics.Joint:
        """Author an enabled graph edge or a world anchor for a fixture."""
        joint = (UsdPhysics.FixedJoint if fixed else UsdPhysics.RevoluteJoint).Define(self.stage, path)
        if body0:
            joint.CreateBody0Rel().SetTargets([body0])
        joint.CreateBody1Rel().SetTargets([body1])
        return joint

    def _arm(self, scope: str) -> tuple[str, str, str]:
        """Author an arm whose root API lives on a sibling world joint."""
        self._body(f"{scope}/base")
        self._body(f"{scope}/tip")
        anchor = self._joint(f"{scope}/anchor", None, f"{scope}/base", fixed=True)
        UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
        joint = self._joint(f"{scope}/axis", f"{scope}/base", f"{scope}/tip")
        UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        return f"{scope}/anchor", f"{scope}/base", f"{scope}/tip"

    async def test_shared_topology_is_read_once_until_the_stage_changes(self) -> None:
        """Assessments in one block share a joint-graph read that an authored edit discards."""
        _anchor, base, tip = self._arm("/Robot")
        topology = stage_assessment._Topology
        with patch.object(stage_assessment, "_Topology", side_effect=topology) as read:
            with shared_stage_topology():
                assess_teleop_target(base, "floating")
                cached = assess_teleop_target("/Robot", "ik", search_children=True, ee_link=tip)
                self.assertEqual(read.call_count, 1)
                UsdPhysics.RigidBodyAPI(self.stage.GetPrimAtPath(tip)).CreateKinematicEnabledAttr(True)
                assess_teleop_target(base, "floating")
                self.assertEqual(read.call_count, 2)
            self.assertIsNone(stage_assessment._topology_batch)
            assess_teleop_target(base, "floating")
            self.assertEqual(read.call_count, 3)
        UsdPhysics.RigidBodyAPI(self.stage.GetPrimAtPath(tip)).CreateKinematicEnabledAttr(False)
        self.assertEqual(cached, assess_teleop_target("/Robot", "ik", search_children=True, ee_link=tip))

    def _snapshot(self) -> tuple[str, str, str, tuple[str, ...]]:
        """Capture authoring layers, edit target, and load state for mutation checks."""
        return (
            self.stage.GetRootLayer().ExportToString(),
            self.stage.GetSessionLayer().ExportToString(),
            self.stage.GetEditTarget().GetLayer().identifier,
            tuple(sorted(str(path) for path in self.stage.GetLoadSet())),
        )

    def test_offset_parent_resolves_only_with_explicit_child_search(self) -> None:
        """An offset remains a placement transform while its unique body is identified."""
        offset = UsdGeom.Xform.Define(self.stage, "/Offset")
        offset.AddTranslateOp().Set(Gf.Vec3d(3, 2, 1))
        self._body("/Offset/Body")
        before = self._snapshot()
        selected = assess_teleop_target("/Offset", "floating", stage=self.stage)
        self.assertFalse(selected.structural_ready)
        self.assertIn("missing_rigid_body", [issue.code for issue in selected.issues])
        nested = assess_teleop_target("/Offset", "floating", stage=self.stage, search_children=True)
        self.assertTrue(nested.structural_ready)
        self.assertEqual(nested.selected_path, "/Offset")
        self.assertEqual(nested.target_path, "/Offset/Body")
        self.assertEqual(nested.rigid_body_path, "/Offset/Body")
        self.assertEqual(self._snapshot(), before)

    def test_multiple_bodies_never_choose_the_first(self) -> None:
        """Changing sibling ordering cannot bind a container to an arbitrary body."""
        self._body("/Offset/Z")
        self._body("/Offset/A")
        report = assess_teleop_target("/Offset", "floating", stage=self.stage, search_children=True)
        self.assertIsNone(report.target_path)
        self.assertEqual(report.candidate_paths, ["/Offset/A", "/Offset/Z"])
        self.assertEqual(report.issues[0].code, "ambiguous_target")

    def test_box_cannot_become_ik_by_adding_an_articulation_api(self) -> None:
        """A root annotation cannot substitute for an actual articulated chain."""
        box = UsdGeom.Cube.Define(self.stage, "/Box").GetPrim()
        before = self._snapshot()
        report = assess_teleop_target("/Box", "ik", stage=self.stage)
        self.assertFalse(report.structural_ready)
        self.assertEqual(report.issues[0].code, "missing_articulation")
        self.assertEqual(self._snapshot(), before)
        UsdPhysics.RigidBodyAPI.Apply(box)
        UsdPhysics.ArticulationRootAPI.Apply(box)
        report = assess_teleop_target("/Box", "ik", stage=self.stage, ee_link="/Box")
        self.assertIn("missing_movable_joints", [issue.code for issue in report.issues])
        self.assertFalse(report.structural_ready)

    def test_disabled_and_kinematic_bodies_have_specific_remedies(self) -> None:
        """A present body can still fail dynamic control without any auto-repair."""
        for attribute, code in (
            ("CreateKinematicEnabledAttr", "kinematic_body"),
            ("CreateRigidBodyEnabledAttr", "disabled_rigid_body"),
        ):
            with self.subTest(code=code):
                path = f"/{code}"
                schema = UsdPhysics.RigidBodyAPI(self._body(path))
                getattr(schema, attribute)(code == "kinematic_body")
                before = self._snapshot()
                report = assess_teleop_target(path, "floating", stage=self.stage)
                self.assertFalse(report.structural_ready)
                self.assertIn(code, [issue.code for issue in report.issues])
                self.assertTrue(next(issue.suggestion for issue in report.issues if issue.code == code))
                base = assess_teleop_target(path, "base", stage=self.stage, drive_mode="velocity")
                self.assertIn("unsupported_drive_mode", [issue.code for issue in base.issues])
                self.assertEqual(self._snapshot(), before)

    def test_joint_graph_resolves_sibling_links_and_a_root_on_a_joint(self) -> None:
        """Ownership follows body relationships across namespaces, including mesh selections."""
        self._body("/Bodies/base")
        self._body("/Elsewhere/tip")
        anchor = self._joint("/Robot/anchor", None, "/Bodies/base", fixed=True)
        UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
        self._joint("/Robot/axis", "/Bodies/base", "/Elsewhere/tip")
        UsdGeom.Cube.Define(self.stage, "/Elsewhere/tip/visual")
        before = self._snapshot()
        report = assess_teleop_target("/Elsewhere/tip/visual", "ik", stage=self.stage, ee_link="tip")
        self.assertTrue(report.structural_ready, report.issues)
        self.assertEqual(report.articulation_root_path, "/Robot/anchor")
        self.assertEqual(report.root_body_path, "/Bodies/base")
        self.assertEqual(report.end_effector_path, "/Elsewhere/tip")
        self.assertEqual(report.chain_joint_paths, ["/Robot/axis"])
        self.assertEqual(report.world_anchor_joint_paths, ["/Robot/anchor"])
        self.assertEqual(self._snapshot(), before)

    def test_two_articulations_require_a_component_selection(self) -> None:
        """A parent containing two independent robots cannot become one IK target."""
        self._arm("/Robots/Left")
        self._arm("/Robots/Right")
        report = assess_teleop_target("/Robots", "ik", stage=self.stage, search_children=True)
        self.assertIsNone(report.target_path)
        self.assertEqual(report.candidate_paths, ["/Robots/Left/anchor", "/Robots/Right/anchor"])
        exact = assess_teleop_target("/Robots/Right", "ik", stage=self.stage, search_children=True, ee_link="tip")
        self.assertTrue(exact.structural_ready, exact.issues)
        self.assertEqual(exact.end_effector_path, "/Robots/Right/tip")

    def test_duplicate_end_effector_names_require_an_exact_path(self) -> None:
        """A two-branch robot retains distinct source paths even before physics starts."""
        self._body("/Robot/base")
        UsdPhysics.ArticulationRootAPI.Apply(self.stage.GetPrimAtPath("/Robot/base"))
        for side in ("Left", "Right"):
            self._body(f"/Robot/{side}/tip")
            self._joint(f"/Robot/{side}/axis", "/Robot/base", f"/Robot/{side}/tip")
        report = assess_teleop_target("/Robot", "ik", stage=self.stage, search_children=True, ee_link="tip")
        self.assertFalse(report.structural_ready)
        self.assertIn("ambiguous_end_effector", [issue.code for issue in report.issues])
        report = assess_teleop_target(
            "/Robot", "ik", stage=self.stage, search_children=True, ee_link="/Robot/Right/tip"
        )
        self.assertTrue(report.structural_ready, report.issues)
        self.assertEqual(report.chain_joint_paths, ["/Robot/Right/axis"])

    def test_parenting_does_not_make_an_independent_body_an_articulation_link(self) -> None:
        """Only joint connectivity puts a nested rigid body in its parent's articulation."""
        root = self._body("/Base")
        UsdPhysics.ArticulationRootAPI.Apply(root)
        self._body("/Base/Payload")
        report = assess_teleop_target("/Base/Payload", "base", stage=self.stage)
        self.assertIsNone(report.articulation_root_path)
        self.assertEqual(report.target_kind, "dynamic_rigid_body")
        self.assertIn("velocity", report.available_drive_modes)
        self._joint("/weld", "/Base", "/Base/Payload", fixed=True)
        report = assess_teleop_target("/Base/Payload", "base", stage=self.stage)
        self.assertEqual(report.articulation_root_path, "/Base")
        self.assertEqual(report.target_kind, "articulation_link")

    def test_broken_relationship_is_not_treated_as_a_world_anchor(self) -> None:
        """An unresolved body target is an error rather than evidence of a fixed base."""
        self._arm("/Robot")
        self.stage.GetPrimAtPath("/Robot/anchor").RemoveAPI(UsdPhysics.ArticulationRootAPI)
        UsdPhysics.ArticulationRootAPI.Apply(self.stage.GetPrimAtPath("/Robot/base"))
        self._joint("/Robot/broken", "/Absent", "/Robot/base", fixed=True)
        self.stage.RemovePrim("/Robot/anchor")
        report = assess_teleop_target("/Robot", "ik", stage=self.stage, search_children=True, ee_link="tip")
        self.assertFalse(report.structural_ready)
        self.assertEqual(report.world_anchor_joint_paths, [])
        self.assertIn("invalid_joint_relationship", [issue.code for issue in report.issues])

    def test_unloaded_payload_is_reported_without_loading_it(self) -> None:
        """Discovery remains incomplete until the user explicitly loads hidden asset."""
        asset = Usd.Stage.CreateInMemory()
        body = UsdGeom.Xform.Define(asset, "/Asset")
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        asset.SetDefaultPrim(body.GetPrim())
        prim = UsdGeom.Xform.Define(self.stage, "/Wrapper/Asset").GetPrim()
        prim.GetPayloads().AddPayload(Sdf.Payload(asset.GetRootLayer().identifier))
        self.stage.Unload("/Wrapper/Asset")
        before = self._snapshot()
        report = assess_teleop_target("/Wrapper", "floating", stage=self.stage, search_children=True)
        self.assertFalse(report.structural_ready)
        self.assertIn("unloaded_payload", [issue.code for issue in report.issues])
        self.assertEqual(self._snapshot(), before)

    def test_instance_proxy_remains_readable_and_unmodified(self) -> None:
        """Inspection can read an instance while explaining its editing restriction."""
        asset = Usd.Stage.CreateInMemory()
        model = UsdGeom.Xform.Define(asset, "/Model")
        body = UsdGeom.Xform.Define(asset, "/Model/Body")
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        asset.SetDefaultPrim(model.GetPrim())
        instance = UsdGeom.Xform.Define(self.stage, "/Instance").GetPrim()
        instance.GetReferences().AddReference(asset.GetRootLayer().identifier)
        instance.SetInstanceable(True)
        before = self._snapshot()
        report = assess_teleop_target("/Instance/Body", "floating", stage=self.stage)
        self.assertTrue(report.structural_ready, report.issues)
        self.assertFalse(report.editable)
        self.assertIn("instance_proxy", [issue.code for issue in report.issues])
        self.assertEqual(self._snapshot(), before)

    def test_controller_and_profile_queries_share_read_only_findings(self) -> None:
        """All callers see the same disabled-body error without normalizing transforms."""
        prim = self._body("/Body")
        UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
        profile = TeleopProfile(
            floating=BimanualControllerProfile(
                left=ControllerSideProfile(enabled=True, settings={"prim_path": "/Body"})
            )
        )
        before = self._snapshot()
        controller = FloatingRigidBodyController()
        controller.set_prim_path("left", "/Body")
        valid, message = controller.validate("left")
        self.assertFalse(valid)
        self.assertIn("rigidBodyEnabled", message)
        report = resolve_teleop_profile(profile)
        issue = next(issue for issue in report.issues if issue.code == "disabled_rigid_body")
        self.assertEqual(issue.prim_path, "/Body")
        self.assertTrue(issue.suggestion)
        self.assertEqual(classify_locomotion_target("/Body")["kind"], "disabled_rigid_body")
        self.assertEqual(self._snapshot(), before)

    def test_grasp_joints_share_drive_and_mimic_rules(self) -> None:
        """Grasp assessment and controller validation agree on independent drives."""
        UsdGeom.Xform.Define(self.stage, "/Hand")
        for name in ("active", "mimic", "disabled"):
            joint = UsdPhysics.RevoluteJoint.Define(self.stage, f"/Hand/{name}")
            UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
            if name == "mimic":
                PhysxSchema.PhysxMimicJointAPI.Apply(joint.GetPrim(), "rotZ")
            if name == "disabled":
                joint.CreateJointEnabledAttr(False)
        report = assess_teleop_target("/Hand", "grasp", stage=self.stage)
        result = GraspController().validate_prim("/Hand")
        self.assertTrue(result.is_valid)
        self.assertEqual(report.controllable_joint_paths, ["/Hand/active"])
        self.assertEqual(result.drive_joint_paths, report.controllable_joint_paths)
        self.assertEqual(result.total_joints, 3)
        self.assertEqual(result.drive_joints, 3)
        self.assertEqual(result.mimic_joints, 1)

    def test_equivalent_root_annotations_share_structural_checks_but_not_native_ik_binding(self) -> None:
        """Equivalent annotations do not create a second physical assembly during structural inspection."""
        root, base, _tip = self._arm("/Robot")
        UsdPhysics.ArticulationRootAPI.Apply(self.stage.GetPrimAtPath(base))
        report = assess_teleop_target(root, "articulation", stage=self.stage)
        self.assertTrue(report.structural_ready, report.issues)
        self.assertEqual(report.target_path, root)
        self.assertEqual(report.articulation_root_paths, ["/Robot/anchor", "/Robot/base"])
        self.assertTrue(classify_locomotion_target(base)["structural_ready"])
        ik = assess_teleop_target(root, "ik", stage=self.stage, ee_link="tip")
        self.assertFalse(ik.structural_ready)
        self.assertEqual(ik.candidate_paths, ["/Robot/anchor", "/Robot/base"])

    def test_container_root_is_valid_for_a_free_base_but_disconnected_bodies_are_not(self) -> None:
        """A container root still needs one connected graph before velocity control is offered."""
        container = UsdGeom.Xform.Define(self.stage, "/Robot").GetPrim()
        UsdPhysics.ArticulationRootAPI.Apply(container)
        self._body("/Robot/base")
        self._body("/Robot/payload")
        self._joint("/Robot/weld", "/Robot/base", "/Robot/payload", fixed=True)
        report = assess_teleop_target("/Robot", "base", stage=self.stage)
        self.assertEqual(report.target_kind, "floating_articulation")
        self.assertEqual(report.root_body_path, "/Robot/base")
        self.assertIn("velocity", report.available_drive_modes)
        self._body("/Robot/unattached")
        report = assess_teleop_target("/Robot", "base", stage=self.stage, drive_mode="velocity")
        self.assertFalse(report.structural_ready)
        self.assertIn("unsupported_drive_mode", [issue.code for issue in report.issues])

    def test_relative_paths_and_non_transformable_base_targets_fail_readably(self) -> None:
        """Invalid path syntax and Scope prims cannot reach transform wrappers."""
        report = assess_teleop_target("relative", "floating", stage=self.stage)
        self.assertEqual(report.issues[0].code, "invalid_path")
        UsdGeom.Scope.Define(self.stage, "/Scope")
        report = assess_teleop_target("/Scope", "base", stage=self.stage)
        self.assertFalse(report.structural_ready)
        self.assertEqual(report.issues[0].code, "not_xformable")

    def test_ik_drive_gaps_and_disabled_links_are_visible_without_repair(self) -> None:
        """The report distinguishes missing actuator evidence from a disabled physical link."""
        _root, _base, tip = self._arm("/Robot")
        self.stage.GetPrimAtPath("/Robot/axis").RemoveAPI(UsdPhysics.DriveAPI, "angular")
        before = self._snapshot()
        report = assess_teleop_target("/Robot", "ik", stage=self.stage, search_children=True, ee_link="tip")
        self.assertTrue(report.structural_ready)
        self.assertIn("missing_joint_drive", [issue.code for issue in report.issues])
        self.assertEqual(self._snapshot(), before)
        UsdPhysics.RigidBodyAPI(self.stage.GetPrimAtPath(tip)).CreateRigidBodyEnabledAttr(False)
        report = assess_teleop_target("/Robot", "ik", stage=self.stage, search_children=True, ee_link="tip")
        self.assertFalse(report.structural_ready)
        self.assertIn("disabled_link", [issue.code for issue in report.issues])

    def test_floating_body_does_not_warn_about_unused_articulation_binding(self) -> None:
        """Direct body tracking does not bind the assembly's articulation metadata."""
        root, base, _tip = self._arm("/Robot")
        UsdPhysics.ArticulationRootAPI.Apply(self.stage.GetPrimAtPath(base))
        before = self._snapshot()
        report = assess_teleop_target(base, "floating", stage=self.stage)
        self.assertTrue(report.structural_ready, report.issues)
        codes = {issue.code for issue in report.issues}
        self.assertNotIn("ambiguous_articulation", codes)
        self.assertNotIn("body_is_articulation_root", codes)
        self.assertIsNone(report.articulation_root_path)
        self.assertTrue(assess_teleop_target(root, "articulation", stage=self.stage).structural_ready)
        self.assertEqual(self._snapshot(), before)

    def test_runtime_grasp_prefers_an_explicit_connected_assembly_body(self) -> None:
        """A retained hand root does not redirect runtime binding from its external base."""
        root, base, _tip = self._arm("/Hand")
        self._body("/Handle")
        UsdPhysics.ArticulationRootAPI.Apply(self.stage.GetPrimAtPath("/Handle"))
        UsdPhysics.Joint(self.stage.GetPrimAtPath(root)).CreateBody0Rel().SetTargets(["/Handle"])
        before = self._snapshot()
        report = assess_teleop_target("/Hand", "grasp", stage=self.stage)
        self.assertTrue(report.structural_ready, report.issues)
        self.assertEqual(report.articulation_root_path, "/Handle")
        self.assertNotIn("unresolved_grasp_articulation", {issue.code for issue in report.issues})
        self.assertEqual(GraspController._find_runtime_articulation_root("/Hand"), "/Handle")
        self.assertEqual(self._snapshot(), before)

    def test_grasp_scope_resolves_a_standalone_root_joint(self) -> None:
        """A hand container can own a descendant root joint without carrying the API itself."""
        root, _base, _tip = self._arm("/Hand")
        report = assess_teleop_target("/Hand", "grasp", stage=self.stage)
        self.assertTrue(report.structural_ready, report.issues)
        self.assertEqual(report.articulation_root_path, root)
        self.assertEqual(GraspController._find_runtime_articulation_root("/Hand"), root)
        self.assertNotIn("unresolved_grasp_articulation", {issue.code for issue in report.issues})

    def test_grasp_scope_does_not_choose_between_external_roots(self) -> None:
        """Multiple externally rooted attachments require a choice rather than traversal-order binding."""
        root, base, _tip = self._arm("/Hand")
        for name in ("First", "Second"):
            handle = self._body(f"/{name}")
            UsdPhysics.ArticulationRootAPI.Apply(handle)
        UsdPhysics.Joint(self.stage.GetPrimAtPath(root)).CreateBody0Rel().SetTargets(["/First"])
        self._joint("/Hand/other_mount", "/Second", base, fixed=True)
        report = assess_teleop_target("/Hand", "grasp", stage=self.stage)
        self.assertFalse(report.structural_ready)
        self.assertIn("ambiguous_articulation", {issue.code for issue in report.issues})
        self.assertIsNone(GraspController._find_runtime_articulation_root("/Hand"))

    def test_grasp_scope_keeps_its_root_when_the_external_mount_is_kinematic(self) -> None:
        """An anchored hand must not bind to the mount's unrelated root annotation."""
        root, _base, _tip = self._arm("/Hand")
        mount = self._body("/Mount")
        UsdPhysics.RigidBodyAPI(mount).CreateKinematicEnabledAttr(True)
        UsdPhysics.ArticulationRootAPI.Apply(mount)
        UsdPhysics.Joint(self.stage.GetPrimAtPath(root)).CreateBody0Rel().SetTargets(["/Mount"])
        report = assess_teleop_target("/Hand", "grasp", stage=self.stage)
        self.assertTrue(report.structural_ready, report.issues)
        self.assertEqual(report.articulation_root_path, root)
        self.assertEqual(GraspController._find_runtime_articulation_root("/Hand"), root)

    def _floating_rig(self) -> tuple[str, str, str]:
        """Prepare a floating handle with a fixed-jointed articulated payload."""
        body = "/Rig/Handle"
        self._body(body)
        UsdPhysics.ArticulationRootAPI.Apply(self.stage.GetPrimAtPath(body))
        root, _base, _tip = self._arm("/Rig/Hand")
        UsdPhysics.Joint(self.stage.GetPrimAtPath(root)).CreateBody0Rel().SetTargets([body])
        return body, "/Rig/Hand", root

    def _mounted_gripper(self) -> tuple[str, str, str]:
        """Prepare a world-anchored arm with a fixed-mounted, two-link gripper."""
        UsdGeom.Xform.Define(self.stage, "/Robot/Gripper")
        arm, _base, tip = self._arm("/Robot")
        mount, _hand_base, _finger = self._arm("/Robot/Gripper")
        UsdPhysics.Joint(self.stage.GetPrimAtPath(mount)).CreateBody0Rel().SetTargets([tip])
        return arm, "/Robot/Gripper", mount

    def test_arm_gripper_attachment_accepts_merged_and_separate_articulations_read_only(self) -> None:
        """A fixed arm base is allowed, and an excluded mounting joint still physically connects the hand."""
        arm, gripper, mount = self._mounted_gripper()
        joint = UsdPhysics.Joint(self.stage.GetPrimAtPath(mount))
        for excluded in (False, True):
            joint.CreateExcludeFromArticulationAttr(excluded)
            before = self._snapshot()
            report = assess_teleop_target(arm, "attachment", stage=self.stage, articulation_path=gripper)
            self.assertTrue(report.structural_ready, report.issues)
            self.assertEqual(report.attachment_joint_paths, [mount])
            (connection,) = report.gripper_attachments
            self.assertEqual(connection.arm_body_path, "/Robot/tip")
            self.assertEqual(connection.gripper_body_path, gripper + "/base")
            self.assertEqual(connection.joint_paths, (mount,))
            self.assertEqual(self._snapshot(), before)
        joint.CreateExcludeFromArticulationAttr(False)
        joint.GetPrim().RemoveAPI(UsdPhysics.ArticulationRootAPI)
        report = assess_teleop_target(arm, "attachment", stage=self.stage, articulation_path=gripper)
        self.assertTrue(report.structural_ready, report.issues)

    def test_arm_gripper_attachment_rejects_disconnected_disabled_and_movable_mounts(self) -> None:
        """Attachment evidence must come from an active fixed path, rather than hierarchy or a hinge."""
        arm, gripper, mount = self._mounted_gripper()
        joint = UsdPhysics.Joint(self.stage.GetPrimAtPath(mount))
        joint.CreateJointEnabledAttr(False)
        report = assess_teleop_target(arm, "attachment", stage=self.stage, articulation_path=gripper)
        self.assertIn("unattached_gripper", {issue.code for issue in report.issues})
        joint.CreateJointEnabledAttr(True)
        joint.GetPrim().SetTypeName("PhysicsRevoluteJoint")
        report = assess_teleop_target(arm, "attachment", stage=self.stage, articulation_path=gripper)
        self.assertIn("missing_fixed_attachment", {issue.code for issue in report.issues})

    def test_arm_gripper_attachment_rejects_extra_gripper_world_mounts(self) -> None:
        """An arm world anchor is expected; an additional hand anchor overconstrains the mount."""
        arm, gripper, _mount = self._mounted_gripper()
        extra = self._joint(gripper + "/old_mount", None, gripper + "/base", fixed=True)
        extra.CreateExcludeFromArticulationAttr(True)
        report = assess_teleop_target(arm, "attachment", stage=self.stage, articulation_path=gripper)
        self.assertFalse(report.structural_ready)
        self.assertIn("anchored_gripper", {issue.code for issue in report.issues})
        self.assertEqual(report.world_anchor_joint_paths, [str(extra.GetPath())])
        extra.CreateJointEnabledAttr(False)
        self.assertTrue(
            assess_teleop_target(arm, "attachment", stage=self.stage, articulation_path=gripper).structural_ready
        )

    def test_arm_gripper_attachment_resolves_a_fixed_adapter_chain_in_either_joint_direction(self) -> None:
        """Report the actual arm and gripper endpoints of a multi-joint mounting path."""
        arm, gripper, mount = self._mounted_gripper()
        self._body("/Adapter")
        first = self._joint("/AdapterMount", "/Robot/tip", "/Adapter", fixed=True)
        first.CreateExcludeFromArticulationAttr(True)
        joint = UsdPhysics.Joint(self.stage.GetPrimAtPath(mount))
        joint.CreateBody0Rel().SetTargets([gripper + "/base"])
        joint.CreateBody1Rel().SetTargets(["/Adapter"])
        report = assess_teleop_target(arm, "attachment", stage=self.stage, articulation_path=gripper)
        self.assertTrue(report.structural_ready, report.issues)
        (connection,) = report.gripper_attachments
        self.assertEqual(connection.arm_body_path, "/Robot/tip")
        self.assertEqual(connection.gripper_body_path, gripper + "/base")
        self.assertEqual(connection.joint_paths, (str(first.GetPath()), mount))

    def test_arm_gripper_attachment_requires_a_separate_gripper_container_and_one_arm(self) -> None:
        """Selections identify asset boundaries; the check never guesses a mounting body or changes physics."""
        arm, gripper, mount = self._mounted_gripper()
        for scope in ("", "relative", "/Missing", "/Robot", gripper + "/base", mount):
            with self.subTest(scope=scope):
                before = self._snapshot()
                report = assess_teleop_target(arm, "attachment", stage=self.stage, articulation_path=scope)
                self.assertFalse(report.structural_ready)
                self.assertEqual(self._snapshot(), before)
        UsdPhysics.RigidBodyAPI(self.stage.GetPrimAtPath(gripper + "/tip")).CreateRigidBodyEnabledAttr(False)
        report = assess_teleop_target(arm, "attachment", stage=self.stage, articulation_path=gripper)
        self.assertIn("inactive_gripper_body", {issue.code for issue in report.issues})

    def test_floating_pair_checks_an_asset_or_its_common_parent_read_only(self) -> None:
        """A parent scope can expose sibling annotations without selecting one by order."""
        body, asset, mount = self._floating_rig()
        before = self._snapshot()
        for scope in (asset, "/Rig", mount, asset + "/base"):
            with self.subTest(scope=scope):
                report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path=scope)
                self.assertTrue(report.structural_ready, report.issues)
                self.assertEqual(report.target_path, body)
                self.assertEqual(report.articulation_selection_path, scope)
                self.assertEqual(report.attachment_joint_paths, [mount])
        self.assertEqual(self._snapshot(), before)

    def test_articulation_check_accepts_links_joints_and_child_geometry_with_equivalent_roots(self) -> None:
        """Every physical selection in an assembled gripper identifies the same checked structure."""
        body, asset, mount = self._floating_rig()
        visual = asset + "/base/visual"
        UsdGeom.Cube.Define(self.stage, visual)
        before = self._snapshot()
        for path in (body, mount, asset + "/base", asset + "/tip", asset + "/axis", visual):
            with self.subTest(path=path):
                report = assess_teleop_target(path, "articulation", stage=self.stage)
                self.assertTrue(report.structural_ready, report.issues)
                self.assertEqual(report.root_body_path, body)
                self.assertEqual(report.articulation_root_paths, sorted([body, mount]))
                self.assertEqual(len(report.body_paths), 3)
                if path in (body, mount):
                    self.assertEqual(report.target_path, path)
        self.assertEqual(self._snapshot(), before)

    def test_locomotion_coalesces_equivalent_roots_without_unlocking_non_root_velocities(self) -> None:
        """An annotated floating handle remains drivable while an internal hand link does not."""
        body, asset, mount = self._floating_rig()
        root = assess_teleop_target(body, "base", stage=self.stage, drive_mode="velocity")
        self.assertTrue(root.structural_ready, root.issues)
        self.assertEqual(root.target_kind, "floating_articulation")
        self.assertEqual(root.articulation_root_paths, sorted([body, mount]))
        link = assess_teleop_target(asset + "/tip", "base", stage=self.stage, drive_mode="velocity")
        self.assertFalse(link.structural_ready)
        self.assertEqual(link.target_kind, "articulation_link")
        self.assertIn("unsupported_drive_mode", {issue.code for issue in link.issues})

    def test_structure_and_locomotion_reject_root_annotations_with_different_bases(self) -> None:
        """Sharing bodies is insufficient when annotations disagree about the actual base."""
        body, asset, _mount = self._floating_rig()
        UsdPhysics.ArticulationRootAPI.Apply(self.stage.GetPrimAtPath(asset + "/tip"))
        for kind in ("articulation", "base"):
            with self.subTest(kind=kind):
                report = assess_teleop_target(body, kind, stage=self.stage)
                self.assertFalse(report.structural_ready)
                self.assertTrue(any("bases" in issue.suggestion for issue in report.issues))

    def test_floating_pair_supports_a_single_root_on_the_handle(self) -> None:
        """A merged articulation need not retain a duplicate root inside the hand."""
        body, asset, mount = self._floating_rig()
        self.stage.GetPrimAtPath(mount).RemoveAPI(UsdPhysics.ArticulationRootAPI)
        report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path=asset)
        self.assertTrue(report.structural_ready, report.issues)
        self.assertEqual(report.asset_articulation_paths, [body])
        self.assertEqual(report.attachment_joint_paths, [mount])

    def test_floating_pair_requires_an_existing_articulation_asset(self) -> None:
        """Both selections must name existing physical parts rather than visual geometry."""
        body, asset, _mount = self._floating_rig()
        for scope, code in (
            ("", "missing_articulation_path"),
            ("relative", "invalid_articulation_path"),
            ("/Missing", "missing_articulation_prim"),
            (body, "same_floating_target"),
        ):
            with self.subTest(scope=scope):
                report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path=scope)
                self.assertFalse(report.structural_ready)
                self.assertIn(code, {issue.code for issue in report.issues})
        UsdGeom.Xform.Define(self.stage, "/Visual")
        report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path="/Visual")
        self.assertIn("missing_payload_articulation", {issue.code for issue in report.issues})

    def test_floating_pair_checks_every_sibling_articulation(self) -> None:
        """A broad asset scope must not hide a disconnected sibling behind a valid one."""
        body, _asset, first = self._floating_rig()
        second, _base, _tip = self._arm("/Rig/Second")
        report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path="/Rig")
        self.assertFalse(report.structural_ready)
        self.assertTrue(
            any(issue.prim_path == second and issue.code == "unattached_articulation" for issue in report.issues)
        )
        UsdPhysics.Joint(self.stage.GetPrimAtPath(second)).CreateBody0Rel().SetTargets([body])
        report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path="/Rig")
        self.assertTrue(report.structural_ready, report.issues)
        self.assertEqual(report.attachment_joint_paths, [first, second])
        self.assertEqual(report.articulation_attachments, {first: [first], second: [second]})

    def test_floating_pair_rejects_disabled_and_movable_mounts(self) -> None:
        """Disabling the mount detaches the payload; a movable mount does not fix its pose."""
        body, asset, mount = self._floating_rig()
        joint = UsdPhysics.Joint(self.stage.GetPrimAtPath(mount))
        joint.CreateJointEnabledAttr(False)
        report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path=asset)
        self.assertFalse(report.structural_ready)
        joint.CreateJointEnabledAttr(True)
        joint.GetPrim().SetTypeName("PhysicsRevoluteJoint")
        report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path=asset)
        self.assertIn("missing_fixed_attachment", {issue.code for issue in report.issues})

    def test_floating_pair_fixed_joint_direction_does_not_change_readiness(self) -> None:
        """Joint direction affects coordinate convention, not attachment existence."""
        body, asset, mount = self._floating_rig()
        joint = UsdPhysics.Joint(self.stage.GetPrimAtPath(mount))
        joint.CreateBody0Rel().SetTargets([asset + "/base"])
        joint.CreateBody1Rel().SetTargets([body])
        report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path=asset)
        self.assertTrue(report.structural_ready, report.issues)

    def test_floating_attachment_evidence_retains_the_ordered_fixed_joint_chain(self) -> None:
        """An intermediate adapter must remain visible in the connection explanation."""
        body, asset, mount = self._floating_rig()
        self._body("/Rig/Adapter")
        first = self._joint("/Rig/adapter_mount", body, "/Rig/Adapter", fixed=True)
        joint = UsdPhysics.Joint(self.stage.GetPrimAtPath(mount))
        joint.CreateBody0Rel().SetTargets(["/Rig/Adapter"])
        joint.GetPrim().RemoveAPI(UsdPhysics.ArticulationRootAPI)
        root = asset + "/base"
        UsdPhysics.ArticulationRootAPI.Apply(self.stage.GetPrimAtPath(root))
        report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path=asset)
        self.assertTrue(report.structural_ready, report.issues)
        self.assertEqual(report.articulation_attachments, {root: [str(first.GetPath()), mount]})

    def test_floating_pair_rejects_a_remaining_world_anchor(self) -> None:
        """A connected payload cannot remain physically anchored to the world."""
        body, asset, _mount = self._floating_rig()
        self._joint(asset + "/world_mount", None, asset + "/base", fixed=True)
        report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path=asset)
        self.assertIn("anchored_floating_asset", {issue.code for issue in report.issues})

    def test_floating_pair_accepts_excluded_fixed_mount_but_rejects_excluded_world_anchor(self) -> None:
        """A maximal joint still constrains bodies despite being outside articulation ownership."""
        body, asset, mount = self._floating_rig()
        UsdPhysics.Joint(self.stage.GetPrimAtPath(mount)).CreateExcludeFromArticulationAttr(True)
        report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path=asset)
        self.assertTrue(report.structural_ready, report.issues)
        self.assertEqual(report.attachment_joint_paths, [mount])
        anchor = self._joint(asset + "/world_mount", None, asset + "/base", fixed=True)
        anchor.CreateExcludeFromArticulationAttr(True)
        report = assess_teleop_target(body, "floating", stage=self.stage, articulation_path=asset)
        self.assertIn("anchored_floating_asset", {issue.code for issue in report.issues})

    def test_static_transform_and_kinematic_mounts_are_anchor_evidence(self) -> None:
        """A valid static endpoint differs from an unresolved joint body relationship."""
        for mount_kind in ("static", "kinematic", "disabled"):
            with self.subTest(mount_kind=mount_kind):
                scope = f"/{mount_kind}"
                self._body(f"{scope}/base")
                self._body(f"{scope}/tip")
                mount = UsdGeom.Xform.Define(self.stage, f"{scope}/mount").GetPrim()
                if mount_kind != "static":
                    body = UsdPhysics.RigidBodyAPI.Apply(mount)
                    if mount_kind == "kinematic":
                        body.CreateKinematicEnabledAttr(True)
                    else:
                        body.CreateRigidBodyEnabledAttr(False)
                anchor = self._joint(f"{scope}/anchor", f"{scope}/mount", f"{scope}/base", fixed=True)
                UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
                self._joint(f"{scope}/axis", f"{scope}/base", f"{scope}/tip")
                before = self._snapshot()
                report = assess_teleop_target(scope, "ik", stage=self.stage, search_children=True, ee_link="tip")
                self.assertTrue(report.structural_ready, report.issues)
                self.assertEqual(report.root_body_path, f"{scope}/base")
                self.assertEqual(report.world_anchor_joint_paths, [f"{scope}/anchor"])
                self.assertNotIn(f"{scope}/mount", report.body_paths)
                base = assess_teleop_target(f"{scope}/base", "base", stage=self.stage)
                self.assertNotIn("velocity", base.available_drive_modes)
                self.assertEqual(self._snapshot(), before)

    def test_world_hinge_cannot_be_velocity_driven_as_a_free_base(self) -> None:
        """A root constrained by a movable world joint still lacks free base velocities."""
        self._body("/Body")
        joint = self._joint("/hinge", None, "/Body")
        UsdPhysics.ArticulationRootAPI.Apply(joint.GetPrim())
        report = assess_teleop_target("/Body", "base", stage=self.stage, drive_mode="velocity")
        self.assertFalse(report.structural_ready)
        self.assertEqual(report.world_anchor_joint_paths, ["/hinge"])
        self.assertNotIn("velocity", report.available_drive_modes)


class TestFiniteDefinitionNumbers(omni.kit.test.AsyncTestCase):
    """Definitions and profiles consistently reject unusable controller numbers."""

    def test_nonfinite_numbers_and_booleans_fail_both_inputs(self) -> None:
        """Invalid tuning cannot be saved as a definition and fail only at runtime."""
        arm = get_arm_spec("ur3e")
        gripper = get_floating_gripper_spec("xarm")
        for value in (float("nan"), float("inf"), -float("inf"), True, 10**1000):
            with self.subTest(value=str(value)):
                spec = copy.deepcopy(arm)
                spec["ik"]["damping"] = value
                self.assertTrue(any("ik.damping" in issue and "finite" in issue for issue in validate_arm_spec(spec)))
                spec = copy.deepcopy(gripper)
                spec["floating_controller"]["position_kp"] = value
                self.assertTrue(
                    any("position_kp" in issue and "finite" in issue for issue in validate_floating_gripper_spec(spec))
                )
                profile = TeleopProfile()
                profile.ik.left.settings["damping"] = value
                self.assertTrue(
                    any(issue.path == "ik.left.settings.damping" for issue in validate_teleop_profile(profile))
                )

    def test_definition_numeric_strings_keep_their_normalization_contract(self) -> None:
        """A finite numeric definition string still normalizes while profiles require numeric fields."""
        spec = get_arm_spec("ur3e")
        spec["ik"]["damping"] = "0.1"
        self.assertEqual(validate_arm_spec(spec), [])
        profile = TeleopProfile()
        profile.ik.left.settings["damping"] = "0.1"
        self.assertIn("invalid_type", [issue.code for issue in validate_teleop_profile(profile)])
