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

"""Tests for locomotion drive-mode resolution and mobile-base readiness.

Two claims carry the whole locomotion layer and both are only settleable by
measurement, so both are pinned here rather than described.

The first is that a Velocity request the target cannot honour is refused. A
substitution would hand a caller kinematic motion under a physics label, which
is the same shape of defect as an IK partition taken by position or a
``reachable`` flag that is a tracking threshold.

The second is the composition rule, and it is the one that decides how a rig has
to be built. Teleport carries USD parenting and breaks physics joints; Velocity
carries physics joints and ignores USD parenting. The fixture below holds one
base with a payload of each kind so a single run separates them.
"""

from __future__ import annotations

import asyncio
import math
from unittest.mock import patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.kit.test
import omni.replicator.core
import omni.timeline
import omni.usd
from isaacsim.core.experimental.objects import Cube
from isaacsim.core.experimental.prims import GeomPrim, RigidPrim, XformPrim
from isaacsim.replicator.teleop import (
    LOCOMOTION_MODE_VALIDITY,
    LOCOMOTION_TARGET_KINDS,
    MOBILE_BASE_GATES,
    LocomotionController,
    LocomotionDriveMode,
    classify_locomotion_target,
    inspect_mobile_base,
    move_base_to_pose_async,
    verify_mobile_base_async,
)
from pxr import Gf, PhysxSchema, UsdPhysics

WORLD = "/World"
DYNAMIC_BASE = "/World/dynamic_base"
KINEMATIC_BASE = "/World/kinematic_base"
DISABLED_BASE = "/World/disabled_base"
PLAIN_XFORM = "/World/plain_xform"

RIG = "/World/rig"
RIG_BASE = "/World/rig/base"
PAYLOAD_JOINTED = "/World/rig/payload_jointed"
PAYLOAD_PARENTED = "/World/rig/payload_parented"

# A base with nothing attached to it, kept apart from the rig so the claims that
# are about a body on its own are not measured on one a joint is pulling.
BARE_BASE = "/World/bare_base"

# Displacement the composition tests drive the base through. Large enough that a
# payload left behind and a payload carried are separated by two orders of
# magnitude rather than by a threshold.
PROBE_DISTANCE = 0.3

# Speed a body is pushed to before it is teleported. The claim under test is that
# the pose write leaves nothing of it.
PUSH_SPEED = 2.0


def _build_world() -> None:
    """Author a floor and a physics scene with earth gravity."""
    stage_utils.define_prim(WORLD, "Xform")
    scene = UsdPhysics.Scene(stage_utils.define_prim(f"{WORLD}/PhysicsScene", "PhysicsScene"))
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr(9.81)
    Cube(f"{WORLD}/floor", sizes=200.0, positions=(0.0, 0.0, -100.0))
    GeomPrim(f"{WORLD}/floor", apply_collision_apis=True)


def _build_body(path: str, position: tuple[float, float, float], *, size: float = 0.2, mass: float = 10.0) -> None:
    """Author one colliding dynamic rigid body."""
    Cube(path, sizes=size, positions=position)
    GeomPrim(path, apply_collision_apis=True)
    RigidPrim(path, masses=[mass])


def _build_rig() -> None:
    """Author a base with one jointed payload and one merely parented payload.

    Gravity is off on both payloads so neither is dragged by a contact the test
    is not about, which is what makes a payload that did not move read as zero
    rather than as a fall.
    """
    stage = stage_utils.get_current_stage()
    stage_utils.define_prim(RIG, "Xform")
    XformPrim(RIG, reset_xform_op_properties=True).set_world_poses(positions=np.zeros((1, 3)))
    _build_body(RIG_BASE, (0.0, 0.0, 0.1))

    for path, lateral in ((PAYLOAD_JOINTED, -0.3), (PAYLOAD_PARENTED, 0.3)):
        Cube(path, sizes=0.1, positions=(0.0, lateral, 0.6))
        RigidPrim(path, masses=[1.0])
        PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(path)).CreateDisableGravityAttr(True)

    joint = UsdPhysics.FixedJoint.Define(stage, f"{RIG}/payload_joint")
    joint.CreateBody0Rel().SetTargets([RIG_BASE])
    joint.CreateBody1Rel().SetTargets([PAYLOAD_JOINTED])
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, -0.3, 0.5))


def _read_position(path: str) -> np.ndarray:
    """Read a prim's simulated world position."""
    positions, _orientations = RigidPrim(path, reset_xform_op_properties=False).get_world_poses()
    return np.asarray(positions.numpy(), dtype=np.float64).reshape(-1, 3)[0]


def _read_velocities(path: str) -> tuple[np.ndarray, np.ndarray]:
    """Read a rigid body's linear and angular velocity."""
    linear, angular = RigidPrim(path, reset_xform_op_properties=False).get_velocities()
    return (
        np.asarray(linear.numpy(), dtype=np.float64).reshape(-1, 3)[0],
        np.asarray(angular.numpy(), dtype=np.float64).reshape(-1, 3)[0],
    )


class TestLocomotionTargetClassification(omni.kit.test.AsyncTestCase):
    """Characterize which drive modes a prim can honour, before anything runs."""

    async def setUp(self) -> None:
        """Author one prim of each kind a locomotion target can be."""
        await stage_utils.create_new_stage_async()
        _build_world()
        _build_body(DYNAMIC_BASE, (0.0, 0.0, 0.1))
        _build_body(KINEMATIC_BASE, (2.0, 0.0, 0.1))
        _build_body(DISABLED_BASE, (4.0, 0.0, 0.1))
        stage = stage_utils.get_current_stage()
        UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(KINEMATIC_BASE)).CreateKinematicEnabledAttr(True)
        UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(DISABLED_BASE)).CreateRigidBodyEnabledAttr(False)
        stage_utils.define_prim(PLAIN_XFORM, "Xform")
        await app_utils.update_app_async()

    async def tearDown(self) -> None:
        """Release the stage."""
        stage_utils.close_stage()
        await app_utils.update_app_async()

    async def test_every_reported_kind_is_a_declared_one(self) -> None:
        """A classification only ever names a kind the module lists."""
        for path in (DYNAMIC_BASE, KINEMATIC_BASE, DISABLED_BASE, PLAIN_XFORM, "/World/absent"):
            self.assertIn(classify_locomotion_target(path)["kind"], LOCOMOTION_TARGET_KINDS)

    async def test_only_a_simulated_non_kinematic_body_offers_velocity(self) -> None:
        """Velocity needs a body PhysX integrates, and nothing else is one."""
        expected = {
            DYNAMIC_BASE: ("dynamic_rigid_body", ("teleport", "velocity")),
            KINEMATIC_BASE: ("kinematic_rigid_body", ("teleport",)),
            DISABLED_BASE: ("disabled_rigid_body", ("teleport",)),
            PLAIN_XFORM: ("non_physics_prim", ("teleport",)),
        }
        for path, (kind, modes) in expected.items():
            result = classify_locomotion_target(path)
            self.assertEqual(result["kind"], kind, path)
            self.assertEqual(result["available_drive_modes"], modes, path)

    async def test_auto_resolves_to_the_strongest_mode_the_target_offers(self) -> None:
        """AUTO picks Velocity where it exists and Teleport where it does not."""
        self.assertEqual(classify_locomotion_target(DYNAMIC_BASE)["resolved_auto_mode"], "velocity")
        for path in (KINEMATIC_BASE, DISABLED_BASE, PLAIN_XFORM):
            self.assertEqual(classify_locomotion_target(path)["resolved_auto_mode"], "teleport", path)

    async def test_a_missing_prim_offers_no_mode_at_all(self) -> None:
        """A path naming nothing cannot be teleported either, and says so."""
        result = classify_locomotion_target("/World/absent")
        self.assertEqual(result["kind"], "missing")
        self.assertEqual(result["available_drive_modes"], ())
        self.assertIsNone(result["resolved_auto_mode"])
        self.assertIn("/World/absent", result["reason"])


class TestDriveModeResolution(omni.kit.test.AsyncTestCase):
    """Characterize what the controller does with a mode its target cannot honour."""

    async def setUp(self) -> None:
        """Author a dynamic base and a plain Xform."""
        await stage_utils.create_new_stage_async()
        _build_world()
        _build_body(DYNAMIC_BASE, (0.0, 0.0, 0.1))
        stage_utils.define_prim(PLAIN_XFORM, "Xform")
        await app_utils.update_app_async()

    async def tearDown(self) -> None:
        """Release the stage."""
        stage_utils.close_stage()
        await app_utils.update_app_async()

    def _controller(self, path: str, mode: LocomotionDriveMode) -> LocomotionController:
        """Build a controller pointed at one prim with one requested mode."""
        controller = LocomotionController()
        controller.set_prim_path(path)
        controller.set_drive_mode(mode)
        return controller

    async def test_the_report_says_so_before_the_mode_is_resolved(self) -> None:
        """Reading the report before validate names the missing step."""
        report = self._controller(DYNAMIC_BASE, LocomotionDriveMode.AUTO).drive_mode_report
        self.assertIsNone(report["effective"])
        self.assertIsNone(report["honored"])
        self.assertIn("validate", report["reason"])

    async def test_auto_is_always_honored_because_choosing_is_its_job(self) -> None:
        """AUTO resolving to Teleport is the contract, not a substitution."""
        for path, effective in ((DYNAMIC_BASE, "velocity"), (PLAIN_XFORM, "teleport")):
            controller = self._controller(path, LocomotionDriveMode.AUTO)
            ok, message = controller.validate()
            self.assertTrue(ok, message)
            self.assertTrue(controller.drive_mode_report["honored"], path)
            self.assertEqual(controller.drive_mode_report["effective"], effective, path)

    async def test_velocity_on_a_body_that_can_be_driven_is_honored(self) -> None:
        """The mode that can be delivered is delivered."""
        controller = self._controller(DYNAMIC_BASE, LocomotionDriveMode.VELOCITY)
        ok, _message = controller.validate()
        self.assertTrue(ok)
        self.assertEqual(controller.effective_drive_mode, LocomotionDriveMode.VELOCITY)
        self.assertTrue(controller.drive_mode_report["honored"])

    async def test_velocity_on_a_prim_that_cannot_be_driven_is_refused(self) -> None:
        """A caller that asked for physics is told it is not getting physics."""
        controller = self._controller(PLAIN_XFORM, LocomotionDriveMode.VELOCITY)
        ok, message = controller.validate()

        self.assertFalse(ok, "An unhonorable Velocity request must not validate")
        self.assertIn("Velocity mode was requested", message)
        self.assertIn("TELEPORT", message, "The refusal has to name the mode that would work")
        report = controller.drive_mode_report
        self.assertFalse(report["honored"])
        self.assertEqual(report["requested"], "velocity")
        self.assertEqual(report["effective"], "teleport")

    async def test_the_refusal_reaches_enable_as_well_as_validate(self) -> None:
        """Enabling runs the same resolution, so it refuses the same request."""
        controller = self._controller(PLAIN_XFORM, LocomotionDriveMode.VELOCITY)
        ok, message = controller.enable()
        self.assertFalse(ok, message)
        self.assertFalse(controller.is_running)

    async def test_the_vr_origin_workflow_refuses_velocity_for_its_own_reason(self) -> None:
        """Carry is implicit there, and the remedy is a different one."""
        controller = self._controller(PLAIN_XFORM, LocomotionDriveMode.VELOCITY)
        controller.set_tracking_space_prim_path(PLAIN_XFORM)
        ok, message = controller.validate()

        self.assertFalse(ok)
        self.assertIn("tracking-space prim", message)
        self.assertIn("Carry Tracking Space", message)

    async def test_teleport_is_honored_on_every_prim_that_exists(self) -> None:
        """A pose write needs no physics, so nothing can refuse it."""
        for path in (DYNAMIC_BASE, PLAIN_XFORM):
            controller = self._controller(path, LocomotionDriveMode.TELEPORT)
            ok, message = controller.validate()
            self.assertTrue(ok, message)
            self.assertEqual(controller.effective_drive_mode, LocomotionDriveMode.TELEPORT, path)


class TestLocomotionModeValidity(omni.kit.test.AsyncTestCase):
    """Characterize the shipped statement of what each mode is good for."""

    async def test_every_shipped_mode_is_described(self) -> None:
        """The concrete modes and the validity statement cannot drift apart."""
        concrete = {mode.value for mode in LocomotionDriveMode} - {LocomotionDriveMode.AUTO.value}
        self.assertEqual(set(LOCOMOTION_MODE_VALIDITY), concrete)

    async def test_each_entry_states_both_halves(self) -> None:
        """A mode is only characterized once what it cannot do is written down."""
        for mode, entry in LOCOMOTION_MODE_VALIDITY.items():
            for key in ("mechanism", "physics", "valid_for", "invalid_for", "caveats"):
                self.assertIn(key, entry, mode)
            self.assertTrue(entry["valid_for"], mode)
            self.assertTrue(entry["invalid_for"], mode)

    async def test_neither_mode_claims_traversal_dynamics(self) -> None:
        """Wheel-ground behaviour is out of scope, and the statement says so."""
        for mode, entry in LOCOMOTION_MODE_VALIDITY.items():
            claimed = " ".join(entry["valid_for"]).lower()
            self.assertNotIn("traversal", claimed, mode)
            self.assertNotIn("slip", claimed, mode)


class TestMobileBaseInspection(omni.kit.test.AsyncTestCase):
    """Characterize the pre-play reading of a candidate locomotion target."""

    async def setUp(self) -> None:
        """Author a sound base and one with nothing to stand on."""
        await stage_utils.create_new_stage_async()
        _build_world()
        _build_body(DYNAMIC_BASE, (0.0, 0.0, 0.1))
        Cube("/World/no_collider", sizes=0.2, positions=(2.0, 0.0, 0.1))
        RigidPrim("/World/no_collider", masses=[1.0])
        await app_utils.update_app_async()

    async def tearDown(self) -> None:
        """Release the stage."""
        stage_utils.close_stage()
        await app_utils.update_app_async()

    async def test_a_sound_base_reports_no_issues(self) -> None:
        """A colliding dynamic body is everything a locomotion target has to be."""
        inspection = inspect_mobile_base(DYNAMIC_BASE)
        self.assertEqual(inspection["issues"], [])
        self.assertEqual(inspection["target"]["kind"], "dynamic_rigid_body")
        self.assertEqual(inspection["collider_count"], 1)

    async def test_a_body_with_no_collider_is_named_before_it_is_simulated(self) -> None:
        """A base that cannot rest on the ground falls for the whole run."""
        issues = inspect_mobile_base("/World/no_collider")["issues"]
        self.assertTrue(issues)
        self.assertIn("collider", issues[0])

    async def test_a_missing_prim_is_reported_rather_than_raising(self) -> None:
        """Inspecting a path that names nothing is a report, not an error."""
        inspection = inspect_mobile_base("/World/absent")
        self.assertEqual(inspection["target"]["kind"], "missing")
        self.assertTrue(inspection["issues"])


class TestLocomotionModesOnASimulatedBase(omni.kit.test.AsyncTestCase):
    """Characterize what each mode does to a base, and to what is attached to it."""

    async def setUp(self) -> None:
        """Author the rig and start physics."""
        await app_utils.update_app_async()
        omni.replicator.core.orchestrator.set_capture_on_play(False)
        await stage_utils.create_new_stage_async()
        _build_world()
        _build_rig()
        _build_body(BARE_BASE, (6.0, 0.0, 0.1))
        await app_utils.update_app_async(steps=3)
        omni.timeline.get_timeline_interface().play()
        for _ in range(60):
            await app_utils.update_app_async(steps=1)

    async def tearDown(self) -> None:
        """Stop the timeline and release the stage."""
        omni.timeline.get_timeline_interface().stop()
        await app_utils.update_app_async()
        await omni.replicator.core.orchestrator.wait_until_complete_async()
        if stage_utils.is_stage_set() or omni.usd.get_context().get_stage() is not None:
            stage_utils.close_stage()
            await app_utils.update_app_async()

    async def test_velocity_reaches_a_yaw_only_target_including_across_pi(self) -> None:
        """Already-correct position does not suppress a requested turn or yaw wrapping."""
        prim = stage_utils.get_current_stage().GetPrimAtPath(BARE_BASE)
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)
        body = RigidPrim(BARE_BASE, reset_xform_op_properties=False)
        for start_yaw, target_yaw in ((0.0, math.pi / 2), (math.pi - 0.03, -math.pi + 0.03)):
            body.set_world_poses(
                positions=np.asarray([[6.0, 0.0, 1.0]]),
                orientations=np.asarray([[math.cos(start_yaw / 2), 0.0, 0.0, math.sin(start_yaw / 2)]]),
            )
            await app_utils.update_app_async()
            result = await move_base_to_pose_async(
                BARE_BASE,
                _read_position(BARE_BASE),
                (math.cos(target_yaw / 2), 0.0, 0.0, math.sin(target_yaw / 2)),
                drive_mode=LocomotionDriveMode.VELOCITY,
                yaw_tolerance=0.01,
                settle_steps=0,
            )
            self.assertEqual(result["status"], "moved", result)
            self.assertGreater(result["steps"], 0, result)
            self.assertLessEqual(abs(result["yaw_error"]), 0.01, result)
            self.assertLessEqual(result["position_error"], 0.01, result)

    async def test_unfinished_yaw_is_stalled_even_when_position_has_arrived(self) -> None:
        """A blocked turn cannot report a completed pose just because translation finished."""
        result = await move_base_to_pose_async(
            BARE_BASE,
            _read_position(BARE_BASE),
            (math.cos(0.5), 0.0, 0.0, math.sin(0.5)),
            drive_mode=LocomotionDriveMode.VELOCITY,
            angular_speed=0.0,
            max_steps=3,
            settle_steps=0,
        )
        self.assertEqual(result["status"], "stalled", result)
        self.assertLessEqual(result["position_error"], 0.01, result)
        self.assertGreater(abs(result["yaw_error"]), 0.5, result)

    async def test_interrupted_velocity_move_stops_linear_and_angular_motion(self) -> None:
        """Cancellation and frame errors stop the base while physics continues running."""
        prim = stage_utils.get_current_stage().GetPrimAtPath(BARE_BASE)
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)
        body = RigidPrim(BARE_BASE, reset_xform_op_properties=False)
        update_app = app_utils.update_app_async
        for error in (asyncio.CancelledError(), RuntimeError("Frame update failed")):
            with self.subTest(error=type(error).__name__):
                body.set_world_poses(
                    positions=np.asarray([[6.0, 0.0, 1.0]]),
                    orientations=np.asarray([[1.0, 0.0, 0.0, 0.0]]),
                )
                await update_app()
                waiting = asyncio.Event()
                resume = asyncio.Event()

                async def interrupted_frame(*, steps: int = 1) -> None:
                    await update_app(steps=steps)
                    waiting.set()
                    await resume.wait()
                    raise error

                with patch("isaacsim.replicator.teleop.scripted_base.app_utils.update_app_async", interrupted_frame):
                    task = asyncio.create_task(
                        move_base_to_pose_async(
                            BARE_BASE,
                            (7.0, 0.0, 1.0),
                            (math.cos(0.5), 0.0, 0.0, math.sin(0.5)),
                            drive_mode=LocomotionDriveMode.VELOCITY,
                            settle_steps=0,
                        )
                    )
                    try:
                        await asyncio.wait_for(waiting.wait(), timeout=5.0)
                        linear, angular = _read_velocities(BARE_BASE)
                        self.assertGreater(float(np.linalg.norm(linear)), 0.1)
                        self.assertGreater(float(np.linalg.norm(angular)), 0.1)
                        if isinstance(error, asyncio.CancelledError):
                            task.cancel()
                        else:
                            resume.set()
                        with self.assertRaises(type(error)):
                            await task
                    finally:
                        if not task.done():
                            task.cancel()
                            try:
                                await task
                            except asyncio.CancelledError:
                                pass

                linear, angular = _read_velocities(BARE_BASE)
                np.testing.assert_allclose(linear, 0.0, atol=1e-6)
                np.testing.assert_allclose(angular, 0.0, atol=1e-6)
                stopped_position = _read_position(BARE_BASE)
                await update_app(steps=20)
                self.assertTrue(app_utils.is_playing())
                np.testing.assert_allclose(_read_position(BARE_BASE), stopped_position, atol=1e-4)

    async def test_a_pose_write_leaves_an_unattached_body_at_rest(self) -> None:
        """Teleport resets velocity, so a base never arrives carrying momentum.

        MobilityGen zeroes velocities explicitly before it writes a 2D pose. The
        teleport path does not, and on an unattached body it does not have to:
        the write itself resets both the linear and the angular velocity. A body
        with something jointed to it is a different case, covered below.
        """
        RigidPrim(BARE_BASE, reset_xform_op_properties=False).set_velocities(
            linear_velocities=np.asarray([[PUSH_SPEED, 0.0, 0.0]], dtype=np.float32),
            angular_velocities=np.asarray([[0.0, 0.0, PUSH_SPEED]], dtype=np.float32),
        )
        await app_utils.update_app_async(steps=1)
        pushed_linear, pushed_angular = _read_velocities(BARE_BASE)
        self.assertGreater(float(np.linalg.norm(pushed_linear)), 0.5 * PUSH_SPEED, "The fixture never got moving")

        position = _read_position(BARE_BASE)
        XformPrim(BARE_BASE, reset_xform_op_properties=False).set_world_poses(
            positions=np.asarray([position + np.asarray([PROBE_DISTANCE, 0.0, 0.0])], dtype=np.float64)
        )
        await app_utils.update_app_async(steps=1)
        settled_linear, settled_angular = _read_velocities(BARE_BASE)

        self.assertLess(
            float(np.linalg.norm(settled_linear)),
            0.25 * float(np.linalg.norm(pushed_linear)),
            "A pose write left the base carrying the momentum it was pushed with",
        )
        self.assertLess(float(np.linalg.norm(settled_angular)), 0.25 * float(np.linalg.norm(pushed_angular)))

    async def test_velocity_carries_a_jointed_payload_and_leaves_a_parented_one(self) -> None:
        """The composition trap, measured rather than quoted.

        Velocity writes one body's velocity, so the payload bolted on with a
        fixed joint travels and the payload that is only a USD sibling under the
        same wrapper does not move at all.
        """
        start = {path: _read_position(path) for path in (RIG_BASE, PAYLOAD_JOINTED, PAYLOAD_PARENTED)}
        target = start[RIG_BASE] + np.asarray([PROBE_DISTANCE, 0.0, 0.0])
        result = await move_base_to_pose_async(
            RIG_BASE, target, drive_mode=LocomotionDriveMode.VELOCITY, position_tolerance=0.01
        )
        self.assertEqual(result["drive_mode"], "velocity", result)

        base_travel = float(np.linalg.norm(_read_position(RIG_BASE) - start[RIG_BASE]))
        jointed = float(np.linalg.norm(_read_position(PAYLOAD_JOINTED) - start[PAYLOAD_JOINTED]))
        parented = float(np.linalg.norm(_read_position(PAYLOAD_PARENTED) - start[PAYLOAD_PARENTED]))

        self.assertGreater(base_travel, 0.5 * PROBE_DISTANCE, "The base did not move, so nothing is under test")
        self.assertGreater(jointed, 0.8 * base_travel, "A physically jointed payload has to travel with the base")
        self.assertLess(
            parented,
            0.05 * base_travel,
            "A merely parented payload followed a velocity-driven base, which physics has no mechanism for",
        )

    async def test_teleporting_the_wrapper_carries_the_whole_subtree(self) -> None:
        """The other half of the composition rule, on the same rig.

        Nothing about the rig changes between this and the Velocity case except
        which prim is driven, and the payload that was left behind now arrives
        with everything else.
        """
        start = {path: _read_position(path) for path in (RIG_BASE, PAYLOAD_JOINTED, PAYLOAD_PARENTED)}
        result = await move_base_to_pose_async(RIG, (PROBE_DISTANCE, 0.0, 0.0), drive_mode=LocomotionDriveMode.TELEPORT)
        self.assertEqual(result["status"], "moved", result)

        for path in (RIG_BASE, PAYLOAD_JOINTED, PAYLOAD_PARENTED):
            travel = _read_position(path) - start[path]
            self.assertAlmostEqual(
                float(travel[0]),
                PROBE_DISTANCE,
                delta=0.05 * PROBE_DISTANCE,
                msg=f"{path} did not ride the wrapper Xform: {travel}",
            )

    async def test_a_teleported_base_reports_the_joint_it_left_behind(self) -> None:
        """A base bolted to something cannot be teleported, and the gate says so.

        The write moves one body; the fixed joint drags it back and the base
        comes out spinning harder than it went in. That reaction is the evidence,
        and the remedy is to teleport the wrapper prim instead.
        """
        report = await verify_mobile_base_async(RIG_BASE, drive_mode=LocomotionDriveMode.VELOCITY)
        gate = report["gates"]["teleport_reset"]

        self.assertTrue(gate["checked"], gate)
        self.assertLess(gate["momentum_retained"], 0.25, "The pose write should still have reset linear momentum")
        self.assertTrue(gate["constraint_reaction"], gate)
        self.assertFalse(gate["passed"])
        self.assertIn("teleport_reset", report["failed_gates"])

    async def test_a_bare_base_passes_every_gate(self) -> None:
        """A colliding, settled, unattached dynamic body is ready as it stands."""
        report = await verify_mobile_base_async(BARE_BASE, drive_mode=LocomotionDriveMode.VELOCITY)

        self.assertEqual(set(report["gates"]), set(MOBILE_BASE_GATES))
        self.assertTrue(report["passed"], report["gates"])
        self.assertEqual(report["failed_gates"], [])

    async def test_an_interrupted_check_restores_the_base_pose(self) -> None:
        """A failing or cancelled probe must not leave the base displaced."""
        start = _read_position(BARE_BASE)
        for error in (RuntimeError("probe failed"), asyncio.CancelledError()):

            async def interrupt_probe(*_args: object) -> dict:
                XformPrim(BARE_BASE, reset_xform_op_properties=False).set_world_poses(
                    positions=np.asarray([start + [0.5, 0.0, 0.0]])
                )
                await app_utils.update_app_async()
                self.assertGreater(float(np.linalg.norm(_read_position(BARE_BASE) - start)), 0.4)
                raise error

            with patch("isaacsim.replicator.teleop.scripted_base._gate_ground_contact", interrupt_probe):
                with self.assertRaises(type(error)):
                    await verify_mobile_base_async(BARE_BASE)
            # Contact settling can shift the restored body by a few millimeters.
            np.testing.assert_allclose(_read_position(BARE_BASE), start, atol=5e-3)

    async def test_the_payload_gate_separates_carried_from_left_behind(self) -> None:
        """One run reports both outcomes, with the lag behind each."""
        report = await verify_mobile_base_async(
            RIG_BASE,
            drive_mode=LocomotionDriveMode.VELOCITY,
            payloads=[PAYLOAD_JOINTED, PAYLOAD_PARENTED],
        )
        payloads = report["gates"]["payload_follows"]["payloads"]

        self.assertTrue(payloads[PAYLOAD_JOINTED]["followed"], payloads[PAYLOAD_JOINTED])
        self.assertFalse(payloads[PAYLOAD_PARENTED]["followed"], payloads[PAYLOAD_PARENTED])
        self.assertAlmostEqual(payloads[PAYLOAD_PARENTED]["transfer_ratio"], 0.0, places=3)
        self.assertIn("payload_follows", report["failed_gates"])

    async def test_an_unhonorable_request_fails_only_the_mode_gate(self) -> None:
        """The refusal is reported where it belongs and does not mask the rest."""
        report = await verify_mobile_base_async(RIG, drive_mode=LocomotionDriveMode.VELOCITY)

        self.assertEqual(report["failed_gates"], ["drive_modes"])
        gate = report["gates"]["drive_modes"]
        self.assertFalse(gate["honored"])
        self.assertEqual(gate["available_drive_modes"], ["teleport"])
        self.assertFalse(gate["wheel_actuation"]["driven_by_teleop"])

    async def test_moving_a_base_refuses_a_mode_it_cannot_deliver(self) -> None:
        """A scripted move refuses the same request the controller refuses."""
        result = await move_base_to_pose_async(RIG, (1.0, 0.0, 0.0), drive_mode=LocomotionDriveMode.VELOCITY)

        self.assertEqual(result["status"], "refused")
        self.assertEqual(result["steps"], 0)
        self.assertFalse(result["drive_mode_report"]["honored"])
        self.assertAlmostEqual(float(_read_position(RIG_BASE)[0]), 0.0, delta=1e-3)

    async def test_a_teleported_wrapper_lands_exactly_where_it_was_sent(self) -> None:
        """Teleport is placement, so the only error it can have is none."""
        result = await move_base_to_pose_async(RIG, (0.4, -0.2, 0.0), drive_mode=LocomotionDriveMode.TELEPORT)

        self.assertEqual(result["status"], "moved")
        self.assertLess(result["position_error"], 1e-6, result)
