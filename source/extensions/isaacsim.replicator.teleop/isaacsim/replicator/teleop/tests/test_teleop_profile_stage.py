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

r"""Tests for a teleop profile that names definitions instead of prim paths.

The controlled test is the five shipped profiles. None of them names a
definition, so every one of them is a statement about what this addition must
not change, and the first class here is entirely about that\\: the serializer
that had to learn to drop an absent field has to keep producing exactly what it
produced when it could not.

The rest pins the precedence rule. A prim path recorded beside a definition
reference is derivable from that reference, so the reference decides and the
recorded path is overwritten. That is only testable by recording a path that
contradicts the definition and watching it lose.
"""

from __future__ import annotations

import os
import re
from dataclasses import asdict
from tempfile import TemporaryDirectory
from unittest.mock import patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.kit.test
import omni.replicator.core
import omni.timeline
import omni.usd
import yaml
from isaacsim.replicator.teleop import (
    DEFAULT_TELEOP_ROOT,
    TELEOP_DEFINITION_KINDS,
    ControllerSideProfile,
    GraspSideProfile,
    MarkersManager,
    StageProfile,
    StageSideProfile,
    TeleopProfile,
    build_teleop_profile_stage_async,
    capture_teleop_profile_stage,
    clear_teleop_profile_stage_async,
    get_arm_paths,
    get_arm_spec,
    get_builtin_teleop_profiles_dir,
    get_floating_gripper_paths,
    get_floating_gripper_spec,
    get_supported_arms,
    get_supported_floating_grippers,
    load_teleop_profile,
    resolve_teleop_profile_stage,
    save_teleop_profile,
    scan_teleop_profiles,
    scripted_arm,
    stop_teleop_profile_stage,
    validate_teleop_profile_stage,
)

# Every shipped profile, all of which bind to prim paths on hand-authored stages.
SHIPPED_PROFILES = (
    "floating_xarm",
    "floating_xarm_dex3",
    "floating_xarm_dex3_retargeted",
    "ik_solo_ur3_xarm",
    "ik_dual_ur3_xarm_dex3",
)

# Top-level blocks of the prim-path schema, in declaration order. A profile that
# names no definition writes these and nothing else.
PRIM_PATH_BLOCKS = ("session", "floating", "ik", "grasp", "locomotion", "visual_cues", "schema_version")

# A key naming a position in the DOF array rather than a joint. A profile is
# persisted, so it is held to the same guard a shipped definition is\\: PhysX
# orders DOFs by kinematic depth, and a written index is a stale copy of a
# partition that only exists at runtime.
_INDEX_LIKE_KEY = re.compile(r"(^|_)(num|count|counts|index|indices|dof|dofs)(_|$)")

# Definitions that must reach a driveable session from an empty stage.
SHIPPED_GRIPPER = "xarm"
SHIPPED_ARM = "ur3e"

# A gripper built live beside `SHIPPED_GRIPPER` to keep the build path honest
# about reading the definition rather than special-casing one asset. The Dex3
# differs where it matters: many joints instead of one drive joint, and a
# tool-frame offset that is not the arm's.
SECOND_GRIPPER = "dex3"

# Spawn poses used by the live tests. All are off the origin on more than one
# axis, so a pose read back from the wrong frame cannot agree by coincidence.
GRIPPER_SPAWN = [0.35, -0.15, 0.60]
ARM_SPAWN = [-0.25, 0.30, 0.05]

# How far a declared spawn position may sit from where the component lands. A
# wrapper Xform's translate op holds single precision, so a declared value is
# quantized on the way in and comes back a few parts in ten million out.
DECLARED_SPAWN_TOLERANCE = 1.0e-7

# A captured position is already the quantized one, so authoring it again and
# reading it back is idempotent and the round trip is compared exactly.


def _persisted_keys(value: object) -> list[str]:
    """Collect every key a profile writes, treating joint alias maps as leaves.

    Args:
        value: Serialized profile or nested fragment.

    Returns:
        Key names.
    """
    keys: list[str] = []
    if isinstance(value, dict):
        for key, item in value.items():
            keys.append(str(key))
            if str(key) != "joint_aliases":
                keys += _persisted_keys(item)
    elif isinstance(value, (list, tuple)):
        for item in value:
            keys += _persisted_keys(item)
    return keys


def _load_shipped(name: str) -> TeleopProfile:
    """Load one shipped profile by name."""
    profiles = dict(scan_teleop_profiles(get_builtin_teleop_profiles_dir()))
    profile, errors = load_teleop_profile(profiles[name])
    assert profile is not None, errors
    return profile


class TestShippedProfilesAreUnaffected(omni.kit.test.AsyncTestCase):
    """Characterize the five shipped profiles against the addition they do not use."""

    async def test_serialization_is_identical_to_a_plain_field_walk(self) -> None:
        """The serializer only had to learn to drop None, so on these it must change nothing.

        `dataclasses.asdict` is the behaviour being preserved. The one field any
        of these holds None in is the block none of them declares, so dropping
        it is the whole difference.
        """
        for name in SHIPPED_PROFILES:
            profile = _load_shipped(name)
            self.assertIsNone(profile.stage, name)
            walked = {key: value for key, value in asdict(profile).items() if value is not None}
            self.assertEqual(profile.to_dict(), walked, name)
            self.assertEqual(list(profile.to_dict()), list(PRIM_PATH_BLOCKS), name)

    async def test_resolution_returns_a_profile_that_names_no_definition_unchanged(
        self,
    ) -> None:
        """A profile with no definitions to resolve is the identity case, and it has to be one."""
        for name in SHIPPED_PROFILES:
            profile = _load_shipped(name)
            self.assertEqual(resolve_teleop_profile_stage(profile).to_dict(), profile.to_dict(), name)
            self.assertEqual(validate_teleop_profile_stage(profile), [], name)

    async def test_a_default_profile_writes_no_stage_block(self) -> None:
        """An absent optional field leaves no key behind, so absent stays distinguishable."""
        self.assertNotIn("stage", TeleopProfile().to_dict())


class TestStageBlockSchema(omni.kit.test.AsyncTestCase):
    """Characterize what a profile may say about the definitions it loads."""

    async def test_a_side_names_exactly_one_definition(self) -> None:
        """Each kind already resolves to a complete component, so two of them contradict."""
        self.assertEqual(
            StageSideProfile(floating_gripper="xarm").resolve_definition(),
            ("floating_gripper", "xarm"),
        )
        with self.assertRaises(ValueError):
            StageSideProfile().resolve_definition()
        with self.assertRaises(ValueError):
            StageSideProfile(arm="ur3e", floating_gripper="xarm").resolve_definition()

    async def test_a_blank_name_counts_as_no_name(self) -> None:
        """A field a UI has cleared is undeclared, not a definition called nothing."""
        with self.assertRaises(ValueError):
            StageSideProfile(arm="   ").resolve_definition()

    async def test_validation_reports_every_problem_at_once(self) -> None:
        """A caller fixing a profile should see all of it, not the first line that failed."""
        profile = TeleopProfile(
            stage=StageProfile(
                teleop_root="  ",
                left=StageSideProfile(arm="ur3e", floating_gripper="xarm"),
                right=StageSideProfile(floating_gripper="xarm", spawn_position=[0.0, 1.0]),
            )
        )
        issues = validate_teleop_profile_stage(profile)
        self.assertEqual(len(issues), 4, issues)
        self.assertTrue(any("teleop_root" in issue for issue in issues), issues)
        self.assertTrue(any("stage.left.spawn_position' is required" in issue for issue in issues), issues)
        self.assertTrue(any("loads exactly one" in issue for issue in issues), issues)
        self.assertTrue(any("must be three numbers" in issue for issue in issues), issues)

    async def test_a_spawn_position_is_required_and_an_orientation_is_not(self) -> None:
        """A definition states what a component is and never where it goes.

        The orientation is the one part of a placement with a meaningful default,
        so it is optional and its absence means unrotated.
        """
        side = StageSideProfile(floating_gripper="xarm")
        self.assertEqual(len(validate_teleop_profile_stage(TeleopProfile(stage=StageProfile(right=side)))), 1)
        side.spawn_position = [0.1, 0.2, 0.3]
        self.assertEqual(validate_teleop_profile_stage(TeleopProfile(stage=StageProfile(right=side))), [])
        side.spawn_orientation = [0.0, 0.0, 0.0, 0.0]
        self.assertIn(
            "nonzero length",
            validate_teleop_profile_stage(TeleopProfile(stage=StageProfile(right=side)))[0],
        )

    async def test_a_stage_block_naming_no_side_is_reported(self) -> None:
        """A block that loads nothing is a profile that failed to say what it wanted."""
        self.assertEqual(
            validate_teleop_profile_stage(TeleopProfile(stage=StageProfile(teleop_root="/World/Rig"))),
            ["'stage' names no definition on either side"],
        )

    async def test_the_block_round_trips_through_yaml(self) -> None:
        """The file format mirrors the dataclasses, so the new block needs no parser of its own."""
        profile = TeleopProfile(
            stage=StageProfile(
                teleop_root="/World/Rig",
                left=StageSideProfile(arm="ur3e", spawn_position=[0.1, 0.2, 0.3]),
                right=StageSideProfile(
                    floating_gripper="xarm",
                    spawn_position=[0.4, 0.5, 0.6],
                    spawn_orientation=[0.0, 1.0, 0.0, 0.0],
                ),
            )
        )
        with TemporaryDirectory() as tmp_dir:
            path = f"{tmp_dir}/named.yaml"
            ok, message = save_teleop_profile(path, profile)
            self.assertTrue(ok, message)
            loaded, errors = load_teleop_profile(path)
            self.assertEqual(errors, [])
            assert loaded is not None
            self.assertEqual(loaded.to_dict(), profile.to_dict())
            self.assertIsNone(loaded.stage.left.spawn_orientation)
            self.assertNotIn("spawn_orientation", loaded.to_dict()["stage"]["left"])
            self.assertNotIn("arm", loaded.to_dict()["stage"]["right"])

    async def test_a_malformed_block_reports_an_error(self) -> None:
        """Substituting an empty block would read as a profile that declared one and meant nothing."""
        with TemporaryDirectory() as tmp_dir:
            path = os.path.join(tmp_dir, "malformed.yaml")
            with open(path, "w") as handle:
                yaml.dump({"schema_version": 2, "locomotion": {"enabled": True}, "stage": "not a mapping"}, handle)
            loaded, errors = load_teleop_profile(path)
            self.assertIsNone(loaded)
            self.assertTrue(any("stage" in error and "mapping" in error for error in errors))


class TestDefinitionReferencePrecedence(omni.kit.test.AsyncTestCase):
    """Characterize what a definition reference derives, and what it overrules."""

    async def test_a_floating_gripper_derives_its_own_bindings(self) -> None:
        """Everything the floating and grasp blocks need is a function of the definition."""
        profile = resolve_teleop_profile_stage(
            TeleopProfile(
                stage=StageProfile(
                    right=StageSideProfile(floating_gripper=SHIPPED_GRIPPER, spawn_position=GRIPPER_SPAWN)
                )
            )
        )
        spec = get_floating_gripper_spec(SHIPPED_GRIPPER)
        paths = get_floating_gripper_paths(DEFAULT_TELEOP_ROOT, "right", spec)
        self.assertTrue(profile.floating.right.enabled)
        self.assertFalse(profile.ik.right.enabled)
        self.assertEqual(profile.floating.right.settings["prim_path"], paths["rigid_root"])
        self.assertEqual(profile.floating.right.settings["pos_kp"], spec["floating_controller"]["position_kp"])
        self.assertEqual(
            [profile.floating.right.settings[f"target_rot_{axis}_deg"] for axis in "xyz"],
            list(spec["floating_controller"]["rotation_offset_degrees"]),
        )
        self.assertTrue(profile.grasp.right.enabled)
        self.assertEqual(profile.grasp.right.prim_path, paths["gripper"])
        self.assertEqual(profile.grasp.right.config_path, spec["grasp_controller"]["config_path"])
        self.assertEqual(profile.visual_cues.right.prim_path, paths["tcp"])

    async def test_an_arm_derives_ik_bindings_and_no_grasp(self) -> None:
        """Selecting a bare arm clears grasp bindings retained from another robot."""
        source = TeleopProfile(
            stage=StageProfile(left=StageSideProfile(arm=SHIPPED_ARM, spawn_position=[0.0, 0.0, 0.0]))
        )
        source.grasp.left = GraspSideProfile(enabled=True, prim_path="/Old/hand", config_path="builtin://dex3_grasp")
        profile = resolve_teleop_profile_stage(source)
        spec = get_arm_spec(SHIPPED_ARM)
        paths = get_arm_paths(DEFAULT_TELEOP_ROOT, "left", spec)
        self.assertTrue(profile.ik.left.enabled)
        self.assertFalse(profile.floating.left.enabled)
        self.assertEqual(profile.ik.left.settings["robot_path"], paths["articulation_root"])
        self.assertEqual(profile.ik.left.settings["ee_link"], spec["end_effector"]["link_name"])
        self.assertEqual(profile.ik.left.settings["solver"], spec["ik"]["solver"])
        self.assertFalse(profile.grasp.left.enabled)
        self.assertEqual(profile.grasp.left.prim_path, "")
        self.assertEqual(profile.grasp.left.config_path, "")

    async def test_an_integrated_hand_derives_its_grasp_bindings(self) -> None:
        """An arm with its own hand binds grasp to the arm articulation."""
        profile = resolve_teleop_profile_stage(
            TeleopProfile(stage=StageProfile(left=StageSideProfile(arm="franka", spawn_position=[0.0, 0.0, 0.0])))
        )
        spec = get_arm_spec("franka")
        paths = get_arm_paths(DEFAULT_TELEOP_ROOT, "left", spec)
        self.assertTrue(profile.grasp.left.enabled)
        self.assertEqual(profile.grasp.left.prim_path, paths["arm"])
        self.assertEqual(profile.grasp.left.config_path, spec["grasp_controller"]["config_path"])

    async def test_a_recorded_prim_path_loses_to_the_definition_beside_it(self) -> None:
        """Every path is a function of the definition, the side, and the root.

        A recorded path is therefore equal to the derived one or contradicts it,
        and a profile whose meaning depended on which stage happened to be open
        would not be reproducible at all.
        """
        profile = TeleopProfile(
            stage=StageProfile(right=StageSideProfile(floating_gripper=SHIPPED_GRIPPER, spawn_position=GRIPPER_SPAWN))
        )
        profile.floating.right = ControllerSideProfile(
            enabled=False,
            settings={"prim_path": "/World/SomeOtherStage/gripper", "pos_kp": 1.0},
        )
        profile.grasp.right = GraspSideProfile(
            enabled=False,
            prim_path="/World/SomeOtherStage/hand",
            config_path="builtin://dex3_grasp",
            drive_mode="retargeted",
            retargeter_kind="trihand",
            joint_aliases={"index_proximal": "right_hand_index_0_joint"},
        )

        resolved = resolve_teleop_profile_stage(profile)
        paths = get_floating_gripper_paths(DEFAULT_TELEOP_ROOT, "right", SHIPPED_GRIPPER)
        self.assertEqual(resolved.floating.right.settings["prim_path"], paths["rigid_root"])
        self.assertEqual(resolved.grasp.right.prim_path, paths["gripper"])
        self.assertEqual(
            resolved.grasp.right.config_path,
            get_floating_gripper_spec(SHIPPED_GRIPPER)["grasp_controller"]["config_path"],
        )
        # How an input maps onto the jaws is a choice about the session and not a
        # property of the gripper, so a retargeting setup survives resolution.
        self.assertEqual(resolved.grasp.right.drive_mode, "retargeted")
        self.assertEqual(resolved.grasp.right.retargeter_kind, "trihand")
        self.assertEqual(resolved.grasp.right.joint_aliases, {"index_proximal": "right_hand_index_0_joint"})

    async def test_resolution_leaves_the_profile_it_was_given_alone(self) -> None:
        """A caller holding a loaded profile should not find it rewritten underneath."""
        profile = TeleopProfile(
            stage=StageProfile(right=StageSideProfile(floating_gripper=SHIPPED_GRIPPER, spawn_position=GRIPPER_SPAWN))
        )
        before = profile.to_dict()
        resolve_teleop_profile_stage(profile)
        self.assertEqual(profile.to_dict(), before)

    async def test_a_declared_root_moves_every_derived_path(self) -> None:
        """The root is the one part of a path a profile chooses, and absence means the default."""
        side = StageSideProfile(floating_gripper=SHIPPED_GRIPPER, spawn_position=GRIPPER_SPAWN)
        default = resolve_teleop_profile_stage(TeleopProfile(stage=StageProfile(right=side)))
        moved = resolve_teleop_profile_stage(TeleopProfile(stage=StageProfile(teleop_root="/World/Rig", right=side)))
        self.assertTrue(default.floating.right.settings["prim_path"].startswith(DEFAULT_TELEOP_ROOT))
        self.assertTrue(moved.floating.right.settings["prim_path"].startswith("/World/Rig"))

    async def test_an_undefined_definition_is_refused(self) -> None:
        """A name is only useful if a name that resolves to nothing is an error."""
        for kind in TELEOP_DEFINITION_KINDS:
            side = StageSideProfile(spawn_position=[0.0, 0.0, 0.0])
            setattr(side, kind, "no_such_definition")
            with self.assertRaises(ValueError, msg=kind):
                resolve_teleop_profile_stage(TeleopProfile(stage=StageProfile(right=side)))

    async def test_a_definition_named_profile_names_no_dof_index_or_count(self) -> None:
        """A profile is persisted, so a written index would be a stale runtime partition."""
        catalog = (
            ("floating_gripper", get_supported_floating_grippers()),
            ("arm", get_supported_arms()),
        )
        for kind, names in catalog:
            for name in names:
                side = StageSideProfile(spawn_position=[0.0, 0.0, 0.0])
                setattr(side, kind, name)
                data = resolve_teleop_profile_stage(TeleopProfile(stage=StageProfile(right=side))).to_dict()
                offenders = [key for key in _persisted_keys(data) if _INDEX_LIKE_KEY.search(key)]
                self.assertEqual(
                    offenders,
                    [],
                    f"'{name}' writes positional DOF fields {offenders}; PhysX orders DOFs by kinematic "
                    "depth, so a persisted index or count is a stale copy of a runtime partition",
                )


class TestBuildIntoAnEmptyStage(omni.kit.test.AsyncTestCase):
    """Characterize a profile that builds the stage it describes instead of binding to one."""

    async def setUp(self) -> None:
        """Create an empty stage with nothing on it but a physics scene."""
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

    async def _fresh_stage(self) -> None:
        """Replace the open stage with an empty one carrying a physics scene."""
        await stage_utils.create_new_stage_async()
        stage_utils.define_prim("/World", "Xform")
        stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")
        await app_utils.update_app_async()

    def _assert_driveable(self, session: dict, side: str) -> None:
        """Check that every prim the session's own bindings name exists and is bound."""
        stage = stage_utils.get_current_stage()
        for path in session["sides"][side]["paths"].values():
            self.assertTrue(stage.GetPrimAtPath(path).IsValid(), path)
        kind = session["sides"][side]["kind"]
        if kind == "floating_gripper":
            controller = session["contexts"][kind]["floating"]
            self.assertTrue(controller.is_configured(side))
            self.assertEqual(
                controller.get_prim_path(side),
                getattr(session["profile"].floating, side).settings["prim_path"],
            )
        else:
            validation = session["contexts"][kind]["controller"].validate(side)
            self.assertTrue(validation.valid, validation.message)

    async def test_an_existing_root_is_refused_without_editing_shared_content(self) -> None:
        """Building under an existing rig must not claim or alter another user's prims."""
        stage = stage_utils.get_current_stage()
        stage_utils.define_prim("/World/Rig/UserObject", "Xform")
        before = stage.GetRootLayer().ExportToString()
        profile = TeleopProfile(
            stage=StageProfile(
                teleop_root="/World/Rig",
                right=StageSideProfile(floating_gripper=SHIPPED_GRIPPER, spawn_position=GRIPPER_SPAWN),
            )
        )
        with self.assertRaisesRegex(ValueError, "already exists"):
            await build_teleop_profile_stage_async(profile)
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    async def test_a_failed_controller_setup_is_rolled_back_and_can_be_rebuilt(self) -> None:
        """A build that fails after loading leaves nothing behind that would refuse a retry."""
        profile = TeleopProfile(
            stage=StageProfile(
                left=StageSideProfile(arm=SHIPPED_ARM, spawn_position=ARM_SPAWN),
                right=StageSideProfile(floating_gripper=SHIPPED_GRIPPER, spawn_position=GRIPPER_SPAWN),
            )
        )
        with (
            patch(
                "isaacsim.replicator.teleop.scripted_arm._check_declared_chain",
                side_effect=RuntimeError("Forced chain mismatch"),
            ),
            patch(
                "isaacsim.replicator.teleop.scripted_arm.stop_arm_controllers",
                wraps=scripted_arm.stop_arm_controllers,
            ) as stop_arm,
        ):
            with self.assertRaisesRegex(RuntimeError, "Forced chain mismatch"):
                await build_teleop_profile_stage_async(profile, measure_workspace=False)
        stop_arm.assert_called_once()

        stage = stage_utils.get_current_stage()
        self.assertFalse(stage.GetPrimAtPath(DEFAULT_TELEOP_ROOT).IsValid())
        self.assertFalse(stage.GetPrimAtPath(MarkersManager.MARKERS_SCOPE).IsValid())
        self.assertFalse(omni.timeline.get_timeline_interface().is_playing())

        session = await build_teleop_profile_stage_async(profile, measure_workspace=False)
        try:
            for side in ("left", "right"):
                self._assert_driveable(session, side)
        finally:
            stop_teleop_profile_stage(session)

    async def test_a_failed_load_removes_the_assets_already_loaded(self) -> None:
        """An arm loaded before a gripper fails to load is removed with the root."""
        profile = TeleopProfile(
            stage=StageProfile(
                left=StageSideProfile(arm=SHIPPED_ARM, spawn_position=ARM_SPAWN),
                right=StageSideProfile(floating_gripper=SHIPPED_GRIPPER, spawn_position=GRIPPER_SPAWN),
            )
        )
        stage_utils.define_prim("/World/UserObject", "Xform")
        with patch(
            "isaacsim.replicator.teleop.teleop_profile_stage.load_floating_grippers_async",
            side_effect=RuntimeError("Forced load failure"),
        ):
            with self.assertRaisesRegex(RuntimeError, "Forced load failure"):
                await build_teleop_profile_stage_async(profile, measure_workspace=False)
        stage = stage_utils.get_current_stage()
        self.assertFalse(stage.GetPrimAtPath(DEFAULT_TELEOP_ROOT).IsValid())
        self.assertTrue(stage.GetPrimAtPath("/World/UserObject").IsValid())

    async def test_cleanup_preserves_neighbors_of_its_owned_root(self) -> None:
        """Clearing a session removes its hierarchy and leaves neighboring scene content."""
        stage_utils.define_prim("/World/UserObject", "Xform")
        profile = TeleopProfile(
            stage=StageProfile(right=StageSideProfile(floating_gripper=SHIPPED_GRIPPER, spawn_position=GRIPPER_SPAWN))
        )
        session = await build_teleop_profile_stage_async(profile)
        await clear_teleop_profile_stage_async(session)
        stage = stage_utils.get_current_stage()
        self.assertTrue(stage.GetPrimAtPath("/World/UserObject").IsValid())
        self.assertFalse(stage.GetPrimAtPath(DEFAULT_TELEOP_ROOT).IsValid())

    async def test_cleanup_does_not_remove_a_root_on_a_replacement_stage(self) -> None:
        """A saved session's ownership does not transfer to another stage at the same path."""
        profile = TeleopProfile(
            stage=StageProfile(right=StageSideProfile(floating_gripper=SHIPPED_GRIPPER, spawn_position=GRIPPER_SPAWN))
        )
        session = await build_teleop_profile_stage_async(profile)
        stop_teleop_profile_stage(session)
        await self._fresh_stage()
        path = f"{DEFAULT_TELEOP_ROOT}/UserObject"
        stage_utils.define_prim(path, "Xform")
        await clear_teleop_profile_stage_async(session)
        self.assertTrue(stage_utils.get_current_stage().GetPrimAtPath(path).IsValid())

    async def test_a_profile_naming_a_floating_gripper_builds_a_driveable_session(
        self,
    ) -> None:
        """Nothing but the profile is needed, which is the whole point of naming a definition."""
        profile = TeleopProfile(
            stage=StageProfile(right=StageSideProfile(floating_gripper=SHIPPED_GRIPPER, spawn_position=GRIPPER_SPAWN))
        )
        session = await build_teleop_profile_stage_async(profile)
        try:
            self.assertEqual(session["teleop_root"], DEFAULT_TELEOP_ROOT)
            self.assertEqual(session["sides"]["right"]["name"], SHIPPED_GRIPPER)
            self.assertEqual(session["discarded"], [])
            self._assert_driveable(session, "right")
        finally:
            stop_teleop_profile_stage(session)

    async def test_a_profile_naming_an_arm_alone_builds_a_driveable_session(self) -> None:
        """A bare arm definition can build a complete session."""
        profile = TeleopProfile(stage=StageProfile(left=StageSideProfile(arm=SHIPPED_ARM, spawn_position=ARM_SPAWN)))
        session = await build_teleop_profile_stage_async(profile, measure_workspace=False)
        try:
            self.assertEqual(session["sides"]["left"]["name"], SHIPPED_ARM)
            self.assertEqual(session["sides"]["left"]["kind"], "arm")
            # No tool is bolted on, so nothing is stitched and nothing is
            # discarded; an arm takes the spawn orientation a gripper cannot.
            self.assertEqual(session["discarded"], [])
            self._assert_driveable(session, "left")
        finally:
            stop_teleop_profile_stage(session)

    async def test_an_integrated_hand_keeps_the_loaded_tcp(self) -> None:
        """The stage builder preserves the TCP resolved from the actual asset."""
        profile = TeleopProfile(stage=StageProfile(left=StageSideProfile(arm="franka", spawn_position=ARM_SPAWN)))
        session = await build_teleop_profile_stage_async(profile, measure_workspace=False)
        try:
            paths = session["sides"]["left"]["paths"]
            context = session["contexts"]["arm"]
            self._assert_driveable(session, "left")
            self.assertEqual(context["paths"]["left"]["tcp"], paths["tcp"])
            self.assertIn("left", context["tool_to_tcp"])
            self.assertIn("left", context["grasp_sides"])
            self.assertEqual(session["profile"].visual_cues.left.prim_path, paths["tcp"])
        finally:
            stop_teleop_profile_stage(session)

    async def test_an_arm_alone_session_rebuilds_into_a_fresh_stage_as_itself(self) -> None:
        """A bare arm preserves its definition, pose, and controller settings on rebuild."""
        profile = TeleopProfile(stage=StageProfile(left=StageSideProfile(arm=SHIPPED_ARM, spawn_position=ARM_SPAWN)))
        first = await build_teleop_profile_stage_async(profile, measure_workspace=False)
        try:
            captured = capture_teleop_profile_stage(first)
        finally:
            await clear_teleop_profile_stage_async(first)

        await self._fresh_stage()
        second = await build_teleop_profile_stage_async(captured, measure_workspace=False)
        try:
            self.assertEqual(capture_teleop_profile_stage(second).to_dict(), captured.to_dict())
            self._assert_driveable(second, "left")
        finally:
            stop_teleop_profile_stage(second)

    async def test_a_second_gripper_definition_builds_the_same_way(self) -> None:
        """The build path reads the definition rather than branching on which gripper it names."""
        profile = TeleopProfile(
            stage=StageProfile(right=StageSideProfile(floating_gripper=SECOND_GRIPPER, spawn_position=GRIPPER_SPAWN))
        )
        session = await build_teleop_profile_stage_async(profile)
        try:
            self.assertEqual(session["sides"]["right"]["name"], SECOND_GRIPPER)
            self.assertEqual(session["discarded"], [])
            self._assert_driveable(session, "right")
            np.testing.assert_allclose(
                capture_teleop_profile_stage(session).stage.right.spawn_position,
                GRIPPER_SPAWN,
                rtol=0.0,
                atol=DECLARED_SPAWN_TOLERANCE,
            )
        finally:
            stop_teleop_profile_stage(session)

    async def test_a_declared_spawn_position_is_where_the_component_lands(self) -> None:
        """The one placement fact no definition can supply has to be the one that is applied."""
        profile = TeleopProfile(stage=StageProfile(right=StageSideProfile(arm=SHIPPED_ARM, spawn_position=ARM_SPAWN)))
        session = await build_teleop_profile_stage_async(profile, measure_workspace=False)
        try:
            captured = capture_teleop_profile_stage(session)
            np.testing.assert_allclose(
                captured.stage.right.spawn_position,
                ARM_SPAWN,
                rtol=0.0,
                atol=DECLARED_SPAWN_TOLERANCE,
            )
            self.assertIsNone(captured.stage.right.spawn_orientation)
            self.assertIsNone(captured.stage.teleop_root)
        finally:
            stop_teleop_profile_stage(session)

    async def test_a_floating_gripper_does_not_take_a_spawn_orientation_and_says_so(
        self,
    ) -> None:
        """The wrapper Xform is held unrotated so the tool-frame offset is applied exactly once.

        A declared orientation therefore has nothing to act on. Reporting it is
        better than appearing to honour it, and the capture never writes one
        back, so a round trip does not keep reintroducing a value that is
        ignored.
        """
        profile = TeleopProfile(
            stage=StageProfile(
                right=StageSideProfile(
                    floating_gripper=SHIPPED_GRIPPER,
                    spawn_position=GRIPPER_SPAWN,
                    spawn_orientation=[0.0, 1.0, 0.0, 0.0],
                )
            )
        )
        session = await build_teleop_profile_stage_async(profile)
        try:
            self.assertEqual(len(session["discarded"]), 1, session["discarded"])
            self.assertIn("spawn_orientation is not applied", session["discarded"][0])
            captured = capture_teleop_profile_stage(session)
            np.testing.assert_allclose(
                captured.stage.right.spawn_position,
                GRIPPER_SPAWN,
                rtol=0.0,
                atol=DECLARED_SPAWN_TOLERANCE,
            )
            self.assertIsNone(captured.stage.right.spawn_orientation)
        finally:
            stop_teleop_profile_stage(session)

    async def test_a_captured_session_rebuilds_into_a_fresh_stage_as_itself(self) -> None:
        """Equality is which definitions are loaded, where, and with what controller settings.

        What is compared is the captured profile, which carries the definitions,
        the root they were built under, the measured spawn poses, and every
        controller setting the session drives with. Prim paths are inside that
        comparison but prove nothing on their own, because they are derived from
        the definition and the root.

        The comparison is exact. A captured position is one that has already been
        through the stage, so authoring it again changes nothing.
        """
        profile = TeleopProfile(
            stage=StageProfile(
                left=StageSideProfile(arm=SHIPPED_ARM, spawn_position=ARM_SPAWN),
                right=StageSideProfile(floating_gripper=SHIPPED_GRIPPER, spawn_position=GRIPPER_SPAWN),
            )
        )
        first = await build_teleop_profile_stage_async(profile, measure_workspace=False)
        try:
            captured = capture_teleop_profile_stage(first)
        finally:
            await clear_teleop_profile_stage_async(first)

        await self._fresh_stage()
        second = await build_teleop_profile_stage_async(captured, measure_workspace=False)
        try:
            recaptured = capture_teleop_profile_stage(second)
            self.assertEqual(recaptured.to_dict(), captured.to_dict())
            for side in ("left", "right"):
                self.assertEqual(
                    getattr(recaptured.stage, side).spawn_position,
                    getattr(captured.stage, side).spawn_position,
                )
                self._assert_driveable(second, side)
        finally:
            stop_teleop_profile_stage(second)

    async def test_a_profile_that_names_nothing_builds_nothing(self) -> None:
        """A prim-path profile keeps binding to what is there, and loads no assets of its own."""
        stage = stage_utils.get_current_stage()
        before = sorted(str(prim.GetPath()) for prim in stage.Traverse())
        session = await build_teleop_profile_stage_async(_load_shipped("floating_xarm"))
        self.assertEqual(session["sides"], {})
        self.assertEqual(session["contexts"], {})
        self.assertEqual(sorted(str(prim.GetPath()) for prim in stage.Traverse()), before)
