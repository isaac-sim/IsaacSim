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

"""Regression coverage for safe mimic limits and conflicting drives."""

from __future__ import annotations

import math
import unittest

from isaacsim.asset.transformer.mimic_joints import derive_mimic_limits, disable_mimic_drives
from pxr import Sdf, Usd, UsdGeom, UsdPhysics


def _mimic(
    stage: Usd.Stage, path: str, reference: str, gearing: float = -1, offset: float = 0
) -> UsdPhysics.RevoluteJoint:
    """Create a PhysX revolute follower with explicit coupling coefficients.

    Args:
        stage: Stage receiving the follower joint.
        path: Absolute prim path of the follower to define.
        reference: Absolute prim path targeted by the mimic relationship.
        gearing: Coefficient multiplying the reference position in the PhysX mimic equation.
        offset: Constant offset in the PhysX mimic equation, in degrees.

    Returns:
        The created revolute joint with a rotZ mimic API instance and authored coefficients.
    """
    joint = UsdPhysics.RevoluteJoint.Define(stage, path)
    prim = joint.GetPrim()
    prim.AddAppliedSchema("PhysxMimicJointAPI:rotZ")
    prim.CreateRelationship("physxMimicJoint:rotZ:referenceJoint").SetTargets([reference])
    prim.CreateAttribute("physxMimicJoint:rotZ:gearing", Sdf.ValueTypeNames.Float).Set(gearing)
    prim.CreateAttribute("physxMimicJoint:rotZ:offset", Sdf.ValueTypeNames.Float).Set(offset)
    return joint


class TestMimicJoints(unittest.TestCase):
    """Verify safe mimic bounds and drive repairs on real USD stages."""

    def setUp(self) -> None:
        """Create a bounded reference joint for each independent test."""
        self.stage = Usd.Stage.CreateInMemory()
        self.source = UsdPhysics.RevoluteJoint.Define(self.stage, "/source")
        self.source.CreateLowerLimitAttr(-10)
        self.source.CreateUpperLimitAttr(20)

    def test_sign_offset_and_chain_order(self) -> None:
        """Verify sign offset and chain order."""
        tip = _mimic(self.stage, "/a_tip", "/z_middle", gearing=-0.5, offset=2)
        middle = _mimic(self.stage, "/z_middle", "/source", gearing=2, offset=3)
        self.assertEqual(derive_mimic_limits(self.stage), 2)
        self.assertEqual((middle.GetLowerLimitAttr().Get(), middle.GetUpperLimitAttr().Get()), (-43, 17))
        self.assertEqual((tip.GetLowerLimitAttr().Get(), tip.GetUpperLimitAttr().Get()), (-23.5, 6.5))
        snapshot = self.stage.GetRootLayer().ExportToString()
        self.assertEqual(derive_mimic_limits(self.stage), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)

    def test_preserve_authored_limits_and_locked_zero(self) -> None:
        """Verify preserve authored limits and locked zero."""
        for index, bounds in enumerate([(-5, 5), (0, 0), (-10, 20)]):
            follower = _mimic(self.stage, f"/follower{index}", "/source")
            follower.CreateLowerLimitAttr(bounds[0])
            follower.CreateUpperLimitAttr(bounds[1])
        snapshot = self.stage.GetRootLayer().ExportToString()
        self.assertEqual(derive_mimic_limits(self.stage), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)

    def test_one_unbounded_side_preserves_finite_bound(self) -> None:
        """Verify one unbounded side preserves finite bound."""
        follower = _mimic(self.stage, "/follower", "/source")
        follower.CreateLowerLimitAttr(-5)
        follower.CreateUpperLimitAttr(math.inf)
        self.assertEqual(derive_mimic_limits(self.stage), 1)
        self.assertEqual(follower.GetLowerLimitAttr().Get(), -5)
        self.assertEqual(follower.GetUpperLimitAttr().Get(), 20)

    def test_invalid_and_animated_references_do_not_mutate(self) -> None:
        """Verify invalid and animated references do not mutate."""
        _mimic(self.stage, "/missing", "/absent")
        _mimic(self.stage, "/cycleA", "/cycleB")
        _mimic(self.stage, "/cycleB", "/cycleA")
        _mimic(self.stage, "/animated", "/source")
        self.source.GetLowerLimitAttr().Set(-15, 1)
        snapshot = self.stage.GetRootLayer().ExportToString()
        messages = []
        self.assertEqual(derive_mimic_limits(self.stage, messages.append), 0)
        self.assertTrue(messages)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)

    def test_disable_drives_only_on_mimics_including_time_samples(self) -> None:
        """Verify disable drives only on mimics including time samples."""
        follower = _mimic(self.stage, "/follower", "/source")
        drive = UsdPhysics.DriveAPI.Apply(follower.GetPrim(), "angular")
        drive.CreateStiffnessAttr(100)
        drive.GetStiffnessAttr().Set(200, 1)
        drive.CreateDampingAttr(5)
        drive.CreateTargetPositionAttr(12)
        drive.CreateMaxForceAttr(50)
        source_drive = UsdPhysics.DriveAPI.Apply(self.source.GetPrim(), "angular")
        source_drive.CreateStiffnessAttr(300)
        self.assertEqual(disable_mimic_drives(self.stage), 0)
        self.assertEqual(derive_mimic_limits(self.stage), 1)
        self.assertEqual(disable_mimic_drives(self.stage), 1)
        self.assertEqual(drive.GetStiffnessAttr().Get(), 0)
        self.assertEqual(drive.GetStiffnessAttr().Get(1), 0)
        self.assertEqual(drive.GetDampingAttr().Get(), 0)
        self.assertEqual(drive.GetTargetPositionAttr().Get(), 12)
        self.assertEqual(drive.GetMaxForceAttr().Get(), 50)
        self.assertEqual(source_drive.GetStiffnessAttr().Get(), 300)
        self.assertEqual(disable_mimic_drives(self.stage), 0)

    def test_no_drive_created_and_newton_mimic_drive_disabled(self) -> None:
        """Verify no drive created and newton mimic drive disabled."""
        _mimic(self.stage, "/no_drive", "/source")
        prim = UsdPhysics.RevoluteJoint.Define(self.stage, "/newton").GetPrim()
        prim.AddAppliedSchema("NewtonMimicAPI")
        prim.CreateRelationship("newton:mimicJoint").SetTargets(["/source"])
        drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
        drive.CreateDampingAttr(5)
        self.assertEqual(disable_mimic_drives(self.stage), 1)
        self.assertEqual(drive.GetDampingAttr().Get(), 0)
        self.assertFalse(self.stage.GetPrimAtPath("/no_drive").GetAttribute("drive:angular:physics:stiffness"))

    def test_prismatic_and_dangling_mimic_drives_preserved(self) -> None:
        """Verify prismatic and dangling mimic drives preserved."""
        prim = UsdPhysics.PrismaticJoint.Define(self.stage, "/linear").GetPrim()
        prim.AddAppliedSchema("NewtonMimicAPI")
        prim.CreateRelationship("newton:mimicJoint").SetTargets(["/source"])
        linear = UsdPhysics.DriveAPI.Apply(prim, "linear")
        linear.CreateStiffnessAttr(200)
        dangling = _mimic(self.stage, "/dangling", "/absent")
        angular = UsdPhysics.DriveAPI.Apply(dangling.GetPrim(), "angular")
        angular.CreateStiffnessAttr(100)
        snapshot = self.stage.GetRootLayer().ExportToString()
        self.assertEqual(disable_mimic_drives(self.stage), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)

    def test_invalid_coefficients_and_coupling_cycles_preserve_drives(self) -> None:
        """Verify invalid coefficients and coupling cycles preserve drives."""
        invalid = _mimic(self.stage, "/zero", "/source", gearing=0)
        blocked = _mimic(self.stage, "/blocked", "/source")
        blocked.GetPrim().GetAttribute("physxMimicJoint:rotZ:offset").Block()
        first = _mimic(self.stage, "/cycleA", "/cycleB")
        second = _mimic(self.stage, "/cycleB", "/cycleA")
        for joint in (invalid, blocked, first, second):
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
            drive.CreateStiffnessAttr(100)
        snapshot = self.stage.GetRootLayer().ExportToString()
        self.assertEqual(derive_mimic_limits(self.stage), 0)
        self.assertEqual(disable_mimic_drives(self.stage), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)

    def test_allowlist_resolves_dependencies_without_authoring_them(self) -> None:
        """Verify allowlist resolves dependencies without authoring them."""
        tip = _mimic(self.stage, "/a_tip", "/z_middle")
        middle = _mimic(self.stage, "/z_middle", "/source")
        for joint in (tip, middle):
            UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular").CreateStiffnessAttr(100)
        paths = {"/a_tip"}
        self.assertEqual(derive_mimic_limits(self.stage, prim_paths=paths), 1)
        self.assertEqual(tip.GetLowerLimitAttr().Get(), -10)
        self.assertFalse(middle.GetLowerLimitAttr().HasAuthoredValueOpinion())
        self.assertEqual(disable_mimic_drives(self.stage, prim_paths=paths), 0)
        self.assertEqual(derive_mimic_limits(self.stage), 1)
        self.assertEqual(disable_mimic_drives(self.stage, prim_paths=paths), 1)
        self.assertEqual(UsdPhysics.DriveAPI(middle.GetPrim(), "angular").GetStiffnessAttr().Get(), 100)

    def test_mixed_linear_angular_coupling_preserved(self) -> None:
        """Verify mixed linear angular coupling preserved."""
        source = UsdPhysics.PrismaticJoint.Define(self.stage, "/linear_source")
        source.CreateLowerLimitAttr(-1)
        source.CreateUpperLimitAttr(1)
        follower = _mimic(self.stage, "/angular_follower", "/linear_source")
        UsdPhysics.DriveAPI.Apply(follower.GetPrim(), "angular").CreateStiffnessAttr(100)
        snapshot = self.stage.GetRootLayer().ExportToString()
        self.assertEqual(derive_mimic_limits(self.stage), 0)
        self.assertEqual(disable_mimic_drives(self.stage), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)

    def test_invalid_or_animated_physx_limits_preserve_drive_but_locked_limits_allow_mimic(self) -> None:
        """Verify invalid or animated physx limits preserve drive but locked limits allow mimic."""
        invalid = _mimic(self.stage, "/invalid", "/source")
        invalid.CreateLowerLimitAttr(10)
        invalid.CreateUpperLimitAttr(-10)
        animated = _mimic(self.stage, "/animated", "/source")
        animated.CreateLowerLimitAttr(-10)
        animated.CreateUpperLimitAttr(10)
        animated.GetUpperLimitAttr().Set(20, 1)
        locked = _mimic(self.stage, "/locked", "/source")
        locked.CreateLowerLimitAttr(0)
        locked.CreateUpperLimitAttr(0)
        for joint in (invalid, animated, locked):
            UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular").CreateStiffnessAttr(100)
        self.assertEqual(disable_mimic_drives(self.stage), 1)
        self.assertEqual(UsdPhysics.DriveAPI(invalid.GetPrim(), "angular").GetStiffnessAttr().Get(), 100)
        self.assertEqual(UsdPhysics.DriveAPI(animated.GetPrim(), "angular").GetStiffnessAttr().Get(), 100)
        self.assertEqual(UsdPhysics.DriveAPI(locked.GetPrim(), "angular").GetStiffnessAttr().Get(), 0)

    def test_drive_samples_are_zeroed_when_repair_layer_shadows_source_defaults(self) -> None:
        """Verify drive samples are zeroed when repair layer shadows source defaults."""
        follower = _mimic(self.stage, "/follower", "/source")
        drive = UsdPhysics.DriveAPI.Apply(follower.GetPrim(), "angular")
        drive.CreateStiffnessAttr(100)
        drive.GetStiffnessAttr().Set(200, 1)
        derive_mimic_limits(self.stage)
        before = self.stage.GetRootLayer().ExportToString()
        session = self.stage.GetSessionLayer()
        self.stage.SetEditTarget(session)
        self.assertEqual(disable_mimic_drives(self.stage), 1)
        repaired = session.GetAttributeAtPath("/follower.drive:angular:physics:stiffness")
        self.assertEqual(repaired.default, 0)
        self.assertEqual(session.QueryTimeSample(repaired.path, 1), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), before)


class TestNewtonMimicJoints(unittest.TestCase):
    """Verify Newton affine coupling in USD units without requiring optional schemas."""

    def setUp(self) -> None:
        """Create a bounded revolute leader on an in-memory stage."""
        self.stage = Usd.Stage.CreateInMemory()
        self.source = UsdPhysics.RevoluteJoint.Define(self.stage, "/source")
        self.source.CreateLowerLimitAttr(-10)
        self.source.CreateUpperLimitAttr(20)

    def _follower(
        self,
        path: str = "/follower",
        reference: str = "/source",
        multiplier: float | None = None,
        offset: float | None = None,
        prismatic: bool = False,
    ) -> Usd.Prim:
        """Create a Newton follower with optional authored coefficients.

        Args:
            path: Follower prim path.
            reference: Leader joint path.
            multiplier: Authored dimensionless coefficient, or None to use the schema default.
            offset: Authored offset in USD joint units, or None to use the schema default.
            prismatic: Whether to create a linear joint.

        Returns:
            The follower prim with its mimic schema and reference relationship.
        """
        joint_type = UsdPhysics.PrismaticJoint if prismatic else UsdPhysics.RevoluteJoint
        prim = joint_type.Define(self.stage, path).GetPrim()
        prim.AddAppliedSchema("NewtonMimicAPI")
        prim.CreateRelationship("newton:mimicJoint").SetTargets([reference])
        for name, value in (("newton:mimicCoef1", multiplier), ("newton:mimicCoef0", offset)):
            if value is not None:
                prim.CreateAttribute(name, Sdf.ValueTypeNames.Float).Set(value)
        return prim

    def test_defaults_and_signed_coefficients_use_usd_degrees(self) -> None:
        """Apply Newton defaults and both coefficient signs without radian conversion."""
        for index, (multiplier, offset, expected) in enumerate(
            [
                (None, None, (-10, 20)),
                (2, 90, (70, 130)),
                (-2, 90, (50, 110)),
                (0, 45, (45, 45)),
                (0, None, (0, 0)),
            ]
        ):
            with self.subTest(multiplier=multiplier, offset=offset):
                prim = self._follower(f"/follower{index}", multiplier=multiplier, offset=offset)
                self.assertEqual(derive_mimic_limits(self.stage, prim_paths={str(prim.GetPath())}), 1)
                joint = UsdPhysics.RevoluteJoint(prim)
                self.assertEqual((joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()), expected)
        snapshot = self.stage.GetRootLayer().ExportToString()
        self.assertEqual(derive_mimic_limits(self.stage), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)

    def test_prismatic_limits_remain_in_stage_units_and_drives_are_preserved(self) -> None:
        """Derive linear bounds while preserving an independently authored linear drive."""
        UsdGeom.SetStageMetersPerUnit(self.stage, 0.01)
        source = UsdPhysics.PrismaticJoint.Define(self.stage, "/linear_source")
        source.CreateLowerLimitAttr(-2)
        source.CreateUpperLimitAttr(3)
        prim = self._follower(reference="/linear_source", multiplier=-2, offset=4, prismatic=True)
        drive = UsdPhysics.DriveAPI.Apply(prim, "linear")
        drive.CreateStiffnessAttr(100)
        self.assertEqual(derive_mimic_limits(self.stage), 1)
        joint = UsdPhysics.PrismaticJoint(prim)
        self.assertEqual((joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()), (-2, 8))
        self.assertEqual(disable_mimic_drives(self.stage), 0)
        self.assertEqual(drive.GetStiffnessAttr().Get(), 100)

    def test_mixed_schema_chains_preserve_unsupported_descendants(self) -> None:
        """Repair an independent one-hop follower without enabling unsupported Newton chains."""
        tip = self._follower("/a_tip", "/middle", multiplier=-0.5, offset=10)
        middle = _mimic(self.stage, "/middle", "/z_newton", gearing=2, offset=3).GetPrim()
        leader = self._follower("/z_newton", multiplier=2, offset=5)
        for prim in (tip, middle, leader):
            UsdPhysics.DriveAPI.Apply(prim, "angular").CreateStiffnessAttr(100)
        self.assertEqual(derive_mimic_limits(self.stage), 1)
        joint = UsdPhysics.RevoluteJoint(leader)
        self.assertEqual((joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()), (-15, 45))
        for prim in (tip, middle):
            joint = UsdPhysics.RevoluteJoint(prim)
            self.assertFalse(joint.GetLowerLimitAttr().HasAuthoredValueOpinion())
            self.assertFalse(joint.GetUpperLimitAttr().HasAuthoredValueOpinion())
        self.assertEqual(disable_mimic_drives(self.stage), 1)
        for prim in (tip, middle):
            self.assertEqual(UsdPhysics.DriveAPI(prim, "angular").GetStiffnessAttr().Get(), 100)

    def test_zero_multiplier_derives_constant_from_unbounded_valid_leader(self) -> None:
        """A constant Newton follower does not multiply infinite leader bounds by zero."""
        self.source.GetLowerLimitAttr().Clear()
        self.source.GetUpperLimitAttr().Clear()
        prim = self._follower(multiplier=0, offset=30)
        self.assertEqual(derive_mimic_limits(self.stage), 1)
        joint = UsdPhysics.RevoluteJoint(prim)
        self.assertEqual((joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()), (30, 30))
        drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
        drive.CreateStiffnessAttr(100)
        self.assertEqual(disable_mimic_drives(self.stage), 1)
        self.assertEqual(drive.GetStiffnessAttr().Get(), 0)

    def test_finite_bounds_and_locked_zero_are_preserved(self) -> None:
        """Keep explicit finite limits and fill only an unbounded side."""
        for index, bounds in enumerate([(-5, 5), (0, 0), (-5, math.inf)]):
            prim = self._follower(f"/follower{index}")
            joint = UsdPhysics.RevoluteJoint(prim)
            joint.CreateLowerLimitAttr(bounds[0])
            joint.CreateUpperLimitAttr(bounds[1])
        self.assertEqual(derive_mimic_limits(self.stage), 1)
        for index, expected in enumerate([(-5, 5), (0, 0), (-5, 20)]):
            joint = UsdPhysics.RevoluteJoint(self.stage.GetPrimAtPath(f"/follower{index}"))
            self.assertEqual((joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()), expected)

    def test_invalid_coefficients_and_enabled_state_preserve_source_and_drives(self) -> None:
        """Reject blocked, animated, nonfinite, and disabled Newton coupling inputs."""
        for name, value_type, cases in [
            ("newton:mimicCoef0", Sdf.ValueTypeNames.Float, [math.nan, math.inf, "block", "animate"]),
            ("newton:mimicCoef1", Sdf.ValueTypeNames.Float, [math.nan, math.inf, "block", "animate"]),
            ("newton:mimicEnabled", Sdf.ValueTypeNames.Bool, [False, "block", "animate"]),
            ("physics:jointEnabled", Sdf.ValueTypeNames.Bool, [False, "block", "animate"]),
        ]:
            for value in cases:
                with self.subTest(attribute=name, value=value):
                    prim = self._follower()
                    attr = prim.CreateAttribute(name, value_type)
                    if value == "block":
                        attr.Block()
                    elif value == "animate":
                        attr.Set(True if name.endswith("Enabled") else 1, 1)
                    else:
                        attr.Set(value)
                    drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
                    drive.CreateStiffnessAttr(100)
                    snapshot = self.stage.GetRootLayer().ExportToString()
                    self.assertEqual(derive_mimic_limits(self.stage), 0)
                    self.assertEqual(disable_mimic_drives(self.stage), 0)
                    self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)
                    self.stage.RemovePrim("/follower")

    def test_missing_multiple_cyclic_and_mixed_type_references_are_rejected(self) -> None:
        """Skip invalid reference graphs, including a cycle hidden by finite bounds."""
        for reference in ("/absent", "/linear"):
            UsdPhysics.PrismaticJoint.Define(self.stage, "/linear")
            self._follower(reference=reference)
            snapshot = self.stage.GetRootLayer().ExportToString()
            self.assertEqual(derive_mimic_limits(self.stage), 0)
            self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)
            self.stage.RemovePrim("/follower")
        self._follower("/first", "/second", multiplier=0)
        second = self._follower("/second", "/first")
        joint = UsdPhysics.RevoluteJoint(second)
        joint.CreateLowerLimitAttr(-10)
        joint.CreateUpperLimitAttr(20)
        snapshot = self.stage.GetRootLayer().ExportToString()
        self.assertEqual(derive_mimic_limits(self.stage), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)
        self.stage.RemovePrim("/first")
        self.stage.RemovePrim("/second")
        prim = self._follower()
        prim.GetRelationship("newton:mimicJoint").SetTargets([])
        self.assertEqual(derive_mimic_limits(self.stage), 0)
        prim.GetRelationship("newton:mimicJoint").SetTargets(["/source", "/linear"])
        self.assertEqual(derive_mimic_limits(self.stage), 0)

    def test_newton_takes_precedence_over_physx_even_when_disabled(self) -> None:
        """A Newton schema selects its own equation and never falls back when disabled."""
        prim = self._follower(multiplier=-2, offset=90)
        _mimic(self.stage, "/follower", "/source", gearing=-3, offset=-20)
        self.assertEqual(derive_mimic_limits(self.stage), 1)
        joint = UsdPhysics.RevoluteJoint(prim)
        self.assertEqual((joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()), (50, 110))
        self.stage.RemovePrim("/follower")
        prim = self._follower()
        _mimic(self.stage, "/follower", "/source")
        prim.CreateAttribute("newton:mimicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
        drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
        drive.CreateStiffnessAttr(100)
        snapshot = self.stage.GetRootLayer().ExportToString()
        self.assertEqual(derive_mimic_limits(self.stage), 0)
        self.assertEqual(disable_mimic_drives(self.stage), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)

    def test_disabled_newton_reference_is_an_independent_leader(self) -> None:
        """A disabled mimic schema does not invalidate a bounded independent leader."""
        leader = self._follower("/leader")
        leader.CreateAttribute("newton:mimicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
        joint = UsdPhysics.RevoluteJoint(leader)
        joint.CreateLowerLimitAttr(-5)
        joint.CreateUpperLimitAttr(10)
        prim = self._follower(reference="/leader", multiplier=-2, offset=3)
        self.assertEqual(derive_mimic_limits(self.stage), 1)
        joint = UsdPhysics.RevoluteJoint(prim)
        self.assertEqual((joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()), (-17, 13))

    def test_linear_mjc_equalities_use_newton_coefficients_and_skip_polynomials(self) -> None:
        """Support affine imported equalities while preserving nonlinear or invalid equalities."""
        prim = self._follower(multiplier=2, offset=5)
        prim.AddAppliedSchema("MjcEqualityJointAPI")
        self.assertEqual(derive_mimic_limits(self.stage), 1)
        joint = UsdPhysics.RevoluteJoint(prim)
        self.assertEqual((joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()), (-15, 45))
        self.stage.RemovePrim("/follower")
        for name in ("mjc:coef2", "mjc:coef3", "mjc:coef4"):
            for value in (1.0, math.nan, "block", "animate"):
                with self.subTest(coefficient=name, value=value):
                    prim = self._follower()
                    prim.AddAppliedSchema("MjcEqualityJointAPI")
                    attr = prim.CreateAttribute(name, Sdf.ValueTypeNames.Double)
                    if value == "block":
                        attr.Block()
                    elif value == "animate":
                        attr.Set(0, 1)
                    else:
                        attr.Set(value)
                    drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
                    drive.CreateStiffnessAttr(100)
                    snapshot = self.stage.GetRootLayer().ExportToString()
                    self.assertEqual(derive_mimic_limits(self.stage), 0)
                    self.assertEqual(disable_mimic_drives(self.stage), 0)
                    self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)
                    self.stage.RemovePrim("/follower")

    def test_animated_or_nan_leader_bounds_prevent_inference(self) -> None:
        """Invalid leader limits are rejected even when a zero coefficient would mask their values."""
        self._follower(multiplier=0, offset=20)
        self.source.GetUpperLimitAttr().Set(30, 1)
        snapshot = self.stage.GetRootLayer().ExportToString()
        self.assertEqual(derive_mimic_limits(self.stage), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)
        self.source.GetUpperLimitAttr().ClearAtTime(1)
        self.source.GetLowerLimitAttr().Set(math.nan)
        self.assertEqual(derive_mimic_limits(self.stage), 0)

    def test_bounded_newton_intermediate_does_not_authorize_a_chain(self) -> None:
        """Finite intermediate bounds do not make a Newton mimic chain supported."""
        middle = self._follower("/middle")
        joint = UsdPhysics.RevoluteJoint(middle)
        joint.CreateLowerLimitAttr(-10)
        joint.CreateUpperLimitAttr(20)
        follower = self._follower(reference="/middle")
        UsdPhysics.DriveAPI.Apply(follower, "angular").CreateStiffnessAttr(100)
        snapshot = self.stage.GetRootLayer().ExportToString()
        self.assertEqual(derive_mimic_limits(self.stage), 0)
        self.assertEqual(disable_mimic_drives(self.stage), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)

    def test_malformed_bound_types_do_not_abort_repairs(self) -> None:
        """Reject wrongly typed bound values without mutating the stage."""
        self._follower()
        spec = self.stage.GetRootLayer().GetPrimAtPath("/source")
        spec.RemoveProperty(spec.properties["physics:lowerLimit"])
        Sdf.AttributeSpec(spec, "physics:lowerLimit", Sdf.ValueTypeNames.String).default = "invalid"
        snapshot = self.stage.GetRootLayer().ExportToString()
        self.assertEqual(derive_mimic_limits(self.stage), 0)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), snapshot)
