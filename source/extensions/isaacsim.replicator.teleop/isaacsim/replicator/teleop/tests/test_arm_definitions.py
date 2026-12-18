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

"""Tests for the arm definition layer - schema, registry, and the scripted move API.

An arm definition names joints and links and never a DOF index or a DOF count,
because PhysX orders DOFs by kinematic depth rather than by authored order. The
schema tests assert that no field can carry one, and the articulation tests build
an arm whose end effector shares its articulation with a branch joint, so a
partition taken as a positional prefix drives the branch and misses the last arm
joint.

Jacobian-based arm IK also requires a fixed-base articulation, which only the
simulated Jacobian layout reveals.
"""

from __future__ import annotations

import re
import shutil
import tempfile
from collections.abc import Mapping
from pathlib import Path
from typing import Any
from unittest.mock import patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.kit.test
import omni.replicator.core
import omni.timeline
import omni.usd
from isaacsim.core.experimental.prims import Articulation
from isaacsim.replicator.teleop import (
    ARM_MOVE_STATUSES,
    get_arm_paths,
    get_arm_search_path,
    get_arm_spec,
    get_supported_arms,
    is_position_in_workspace,
    load_arms_async,
    load_grasp_config,
    measure_arm_manipulability,
    move_arm_tcp_targets,
    move_arms_to_targets_async,
    register_arm_definitions,
    register_arm_spec,
    set_arm_grasp_async,
    setup_arm_controllers_async,
    stop_arm_controllers,
    unregister_arm_definitions,
    unregister_arm_spec,
    validate_arm_spec,
    workspace_anchor_position,
)
from isaacsim.replicator.teleop._definitions import DefinitionDirectorySearchPath
from pxr import Gf, Usd, UsdGeom, UsdPhysics

SHIPPED_ARMS = ("franka", "gen3", "iiwa", "ur3e")

# Arms whose authored default pose is exactly singular, so a declared
# `home_joint_positions` is what a differential solver starts from rather than a
# convenience. Every arm here would otherwise begin with no conditioned
# direction to move in.
SINGULAR_AT_AUTHORED_DEFAULT = ("gen3", "iiwa", "ur3e")

# The one shipped arm whose mount link and end-effector link genuinely differ:
# it ships a fixed frame past its own flange, so the link a tool bolts onto is
# not the link IK tracks.
SPLIT_MOUNT_ARM = "gen3"

# A key naming a position in the DOF array rather than a joint. No arm
# definition field may be one, which is what keeps a definition from carrying a
# stale copy of a partition that has to be resolved at runtime.
_INDEX_LIKE_KEY = re.compile(r"(^|_)(num|count|counts|index|indices|dof|dofs)(_|$)")

PROCEDURAL_ROBOT_PATH = "/World/Robot"
PROCEDURAL_BASE_PATH = f"{PROCEDURAL_ROBOT_PATH}/base_link"
PROCEDURAL_ANCHOR_PATH = f"{PROCEDURAL_ROBOT_PATH}/root_joint"
PROCEDURAL_EE_LINK = "link_3"
PROCEDURAL_BRANCH_JOINT = "tool_joint"
PROCEDURAL_CHAIN_JOINTS = ("joint_1", "joint_2", "joint_3")
# The branch hangs off the first arm link, so PhysX orders it at kinematic depth
# two and it lands between the arm's own joints.
PROCEDURAL_DOF_NAMES = ["joint_1", "joint_2", "tool_joint", "joint_3"]
PROCEDURAL_CHAIN_INDICES = [0, 1, 3]
PROCEDURAL_BRANCH_INDEX = 2
# Distance between consecutive links, and therefore the arm's reach when it is
# laid out straight.
PROCEDURAL_SEGMENT = 0.25
# Rotation axis per chain joint. They differ so the three Jacobian columns are
# independent: joints sharing one axis are rank deficient at every posture, which
# is a degenerate arm rather than a small one.
PROCEDURAL_CHAIN_AXES = ("Z", "Y", "Y")

TEST_ARM_NAME = "test_branched_arm"
UR3E_MOVE_DISTANCE = 0.10


def _make_test_arm_spec(**overrides: object) -> dict[str, object]:
    """Build an arm definition for the procedural articulation.

    ``asset_path`` is required by the schema and unused by these tests, because
    the articulation is authored on the stage rather than referenced from an
    asset.

    Args:
        **overrides: Top-level fields replacing the defaults.

    Returns:
        Arm definition mapping.
    """
    spec: dict[str, object] = {
        "name": TEST_ARM_NAME,
        "asset_path": "/Isaac/Robots/UniversalRobots/ur3e/ur3e.usd",
        "root_xform_name": "test_arm_root_xform",
        "arm_prim_name": "test_arm",
        "end_effector": {
            "link_name": PROCEDURAL_EE_LINK,
            "rotation_offset_degrees": [0.0, 0.0, 0.0],
            "chain_joints": list(PROCEDURAL_CHAIN_JOINTS),
        },
        "ik": {"solver": "position-based", "settle_steps": 5},
    }
    spec.update(overrides)
    return spec


def _apply_position_drive(joint: UsdPhysics.RevoluteJoint) -> None:
    """Give one revolute joint a position drive stiff enough to follow a target.

    A joint with no drive ignores a position target, so IK would command the arm
    every frame and nothing would move. The scene has no gravity, so the only
    load is the links' own inertia.

    Args:
        joint: Revolute joint to drive.
    """
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(1.0e5)
    drive.CreateDampingAttr(6.0e2)
    drive.CreateMaxForceAttr(1.0e6)


def _build_procedural_arm(*, branch: bool = True, articulation_root_on_anchor: bool = True) -> str:
    """Author a 3-DOF chain, optionally with an off-chain branch joint.

    Args:
        branch: Add a joint hanging off the first arm link, standing in for a
            gripper sharing the articulation.
        articulation_root_on_anchor: Apply the articulation root to the
            world-anchoring joint rather than to the base rigid body. Only the
            first gives a fixed base.

    Returns:
        Prim path of the articulation root.
    """
    stage = stage_utils.get_current_stage()
    UsdPhysics.Scene(stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")).CreateGravityMagnitudeAttr(0.0)
    stage_utils.define_prim(PROCEDURAL_ROBOT_PATH, "Xform")

    base = UsdGeom.Cube.Define(stage, PROCEDURAL_BASE_PATH)
    base.CreateSizeAttr(0.2)
    UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
    UsdPhysics.MassAPI.Apply(base.GetPrim()).CreateMassAttr(5.0)

    previous = base.GetPath()
    first_link = None
    for index in (1, 2, 3):
        link = UsdGeom.Cube.Define(stage, f"{PROCEDURAL_ROBOT_PATH}/link_{index}")
        link.CreateSizeAttr(0.2)
        link.AddTranslateOp().Set(Gf.Vec3d(PROCEDURAL_SEGMENT * index, 0.0, 0.0))
        UsdPhysics.RigidBodyAPI.Apply(link.GetPrim())
        UsdPhysics.MassAPI.Apply(link.GetPrim()).CreateMassAttr(1.0)

        joint = UsdPhysics.RevoluteJoint.Define(stage, f"{PROCEDURAL_ROBOT_PATH}/joint_{index}")
        joint.CreateBody0Rel().SetTargets([previous])
        joint.CreateBody1Rel().SetTargets([link.GetPath()])
        joint.CreateAxisAttr(PROCEDURAL_CHAIN_AXES[index - 1])
        # Both frames have to place the joint at the same point, or PhysX anchors
        # every link on the base and the arm has no extent at all.
        joint.CreateLocalPos0Attr(Gf.Vec3f(PROCEDURAL_SEGMENT * 0.5, 0.0, 0.0))
        joint.CreateLocalPos1Attr(Gf.Vec3f(-PROCEDURAL_SEGMENT * 0.5, 0.0, 0.0))
        _apply_position_drive(joint)
        first_link = first_link or link.GetPath()
        previous = link.GetPath()

    if branch:
        tool = UsdGeom.Cube.Define(stage, f"{PROCEDURAL_ROBOT_PATH}/tool_link")
        tool.CreateSizeAttr(0.1)
        tool.AddTranslateOp().Set(Gf.Vec3d(PROCEDURAL_SEGMENT, 0.2, 0.0))
        UsdPhysics.RigidBodyAPI.Apply(tool.GetPrim())
        UsdPhysics.MassAPI.Apply(tool.GetPrim()).CreateMassAttr(0.2)
        tool_joint = UsdPhysics.RevoluteJoint.Define(stage, f"{PROCEDURAL_ROBOT_PATH}/{PROCEDURAL_BRANCH_JOINT}")
        tool_joint.CreateBody0Rel().SetTargets([first_link])
        tool_joint.CreateBody1Rel().SetTargets([tool.GetPath()])
        tool_joint.CreateAxisAttr("Y")
        tool_joint.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.1, 0.0))
        tool_joint.CreateLocalPos1Attr(Gf.Vec3f(0.0, -0.1, 0.0))
        _apply_position_drive(tool_joint)

    anchor = UsdPhysics.FixedJoint.Define(stage, PROCEDURAL_ANCHOR_PATH)
    anchor.CreateBody1Rel().SetTargets([base.GetPath()])
    if articulation_root_on_anchor:
        UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
        return PROCEDURAL_ANCHOR_PATH
    UsdPhysics.ArticulationRootAPI.Apply(base.GetPrim())
    return PROCEDURAL_BASE_PATH


def _write_grasp_config(path: Path, joint_name: str, *, target_range: tuple[float, float] = (0.0, 30.0)) -> str:
    """Write a one-joint grasp joint map and return its path.

    Args:
        path: File to write.
        joint_name: Joint the map drives.
        target_range: Open and closed drive targets, in the units USD drives use.

    Returns:
        The path as a string.
    """
    import yaml

    with path.open("w", encoding="utf-8") as file_obj:
        yaml.safe_dump(
            {
                "joints": [
                    {
                        "name": joint_name,
                        "input_range": [0.0, 1.0],
                        "target_range": list(target_range),
                    }
                ]
            },
            file_obj,
            sort_keys=False,
        )
    return str(path)


def _structural_keys(value: object) -> list[str]:
    """Collect every schema key in a definition, treating joint maps as leaves.

    Args:
        value: Definition or nested fragment.

    Returns:
        Schema key names.
    """
    keys: list[str] = []
    if isinstance(value, Mapping):
        for key, item in value.items():
            keys.append(str(key))
            if str(key) != "home_joint_positions":
                keys += _structural_keys(item)
    elif isinstance(value, (list, tuple)):
        for item in value:
            keys += _structural_keys(item)
    return keys


class _IsolatedArmDefinitions(omni.kit.test.AsyncTestCase):
    """Keep registry tests independent of the developer's saved search paths."""

    async def setUp(self) -> None:
        directory = tempfile.TemporaryDirectory(prefix="teleop_registry_")
        self.addCleanup(directory.cleanup)
        search_path = DefinitionDirectorySearchPath("arms", store_path=Path(directory.name) / "dirs.yaml")
        registry_patch = patch("isaacsim.replicator.teleop.scripted_arm._extra_definition_dirs", search_path)
        registry_patch.start()
        self.addCleanup(registry_patch.stop)
        settings_patch = patch("isaacsim.replicator.teleop._definitions._read_pinned_definition_dirs", return_value=[])
        settings_patch.start()
        self.addCleanup(settings_patch.stop)


class TestArmDefinitionSchema(_IsolatedArmDefinitions):
    """Characterize the arm definition schema and its validator."""

    async def tearDown(self) -> None:
        """Drop anything a test registered."""
        unregister_arm_spec()
        unregister_arm_definitions()

    async def test_shipped_definitions_validate(self) -> None:
        """Every shipped arm definition passes the validator."""
        self.assertEqual(get_supported_arms(), SHIPPED_ARMS)
        for name in SHIPPED_ARMS:
            self.assertEqual(
                validate_arm_spec(get_arm_spec(name)),
                [],
                f"Shipped definition '{name}' is invalid",
            )

    async def test_schema_names_joints_and_never_dof_indices_or_counts(self) -> None:
        """No definition field names a DOF index or a DOF count."""
        for name in SHIPPED_ARMS:
            spec = get_arm_spec(name)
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

    async def test_arms_singular_at_their_default_declare_a_home_posture(self) -> None:
        """An arm whose authored pose is singular declares a starting posture covering its whole chain.

        A differential solver started from an exactly singular posture has no
        conditioned direction to move in, so on these arms the declared posture
        is load-bearing. Declaring it for only part of the chain would leave the
        rest at the authored default, which is the posture being avoided.
        """
        for name in SINGULAR_AT_AUTHORED_DEFAULT:
            spec = get_arm_spec(name)
            home = spec.get("home_joint_positions") or {}
            self.assertTrue(
                home,
                f"'{name}' is exactly singular at its authored default, so it has to declare a starting posture",
            )
            self.assertEqual(
                sorted(home),
                sorted(spec["end_effector"]["chain_joints"]),
                f"'{name}' declares a starting posture for only part of its chain, leaving the rest at the "
                "authored default this posture exists to avoid",
            )

    async def test_split_mount_arm_separates_its_mount_link_from_its_tool_frame(self) -> None:
        """The arm shipping a frame past its flange names different links for mounting and for IK.

        Where a gripper bolts on is a fact about the hardware and which link IK
        tracks is a choice about control. They coincide on a bare flange, and an
        arm shipping a fixed frame past its own flange is the case that shows
        they are two declarations rather than one.
        """
        spec = get_arm_spec(SPLIT_MOUNT_ARM)
        self.assertNotEqual(
            spec["mount"]["link_name"],
            spec["end_effector"]["link_name"],
            f"'{SPLIT_MOUNT_ARM}' is the shipped arm whose mount link and tool frame differ",
        )
        for name in SHIPPED_ARMS:
            other = get_arm_spec(name)
            self.assertTrue(str(other["mount"]["link_name"]).strip())
            self.assertTrue(str(other["end_effector"]["link_name"]).strip())

    async def test_validator_reports_every_problem_at_once(self) -> None:
        """A draft with several faults reports all of them in one pass."""
        issues = validate_arm_spec(
            {
                "name": "",
                "asset_path": "/nowhere.usd",
                "root_xform_name": "x",
                "arm_prim_name": "x",
                "end_effector": {
                    "link_name": "",
                    "rotation_offset_degrees": [1.0, 2.0],
                },
                "ik": {"solver": "not-a-solver", "damping": "soft"},
            }
        )
        self.assertGreaterEqual(len(issues), 5)
        joined = "; ".join(issues)
        for expected in (
            "'name' is empty",
            "'end_effector.link_name' is missing or empty",
            "'end_effector.rotation_offset_degrees' must be three numbers",
            "'ik.solver' must be one of",
            "'ik.damping' must be a finite number",
        ):
            self.assertIn(expected, joined)

    async def test_missing_required_fields_are_named(self) -> None:
        """Dropping any required field is reported by that field's name."""
        complete = _make_test_arm_spec()
        for field in complete:
            partial = {key: value for key, value in complete.items() if key != field}
            self.assertIn(f"missing required field '{field}'", validate_arm_spec(partial))

    async def test_absent_optional_fields_stay_absent(self) -> None:
        """An undeclared optional field stays undeclared instead of defaulting."""
        minimal = _make_test_arm_spec()
        minimal["end_effector"] = {
            "link_name": PROCEDURAL_EE_LINK,
            "rotation_offset_degrees": [0.0, 0.0, 0.0],
        }
        minimal["ik"] = {"solver": "position-based"}
        register_arm_spec(minimal)

        stored = get_arm_spec(TEST_ARM_NAME)
        self.assertNotIn("articulation_root_name", stored)
        self.assertNotIn("mount", stored)
        self.assertNotIn("home_joint_positions", stored)
        self.assertNotIn("provenance", stored)
        self.assertNotIn("tcp", stored)
        self.assertNotIn("grasp_controller", stored)
        self.assertNotIn("chain_joints", stored["end_effector"])
        self.assertEqual(set(stored["ik"]), {"solver"})

    async def test_a_bare_flange_declares_no_hand_and_an_integrated_one_declares_both(
        self,
    ) -> None:
        """A hand is declared as a joint map and a tool point together, or not at all.

        An arm ending in a bare flange carries neither key, which is what makes
        an undeclared hand indistinguishable from the behaviour before an arm
        could declare one.
        """
        bare = get_arm_spec("ur3e")
        self.assertNotIn("grasp_controller", bare)
        self.assertNotIn("tcp", bare)

        integrated = get_arm_spec("franka")
        self.assertEqual(integrated["tcp"]["parent_link"], integrated["end_effector"]["link_name"])
        self.assertEqual(integrated["tcp"]["prim_name"], "tool_center")
        # The asset authors the frame, so the offset is read off it rather than
        # restated here.
        self.assertNotIn("translation", integrated["tcp"])
        self.assertEqual(integrated["grasp_controller"]["config_path"], "builtin://franka_hand_grasp")
        self.assertTrue(integrated["grasp_controller"]["is_parallel_jaw"])

    async def test_a_hand_declared_without_a_tool_point_is_refused_and_the_converse(
        self,
    ) -> None:
        """Half a hand is refused, because neither half is usable alone."""
        joint_map = {"config_path": "builtin://franka_hand_grasp"}
        tool_point = {
            "parent_link": "link_3",
            "prim_name": "Tcp",
            "translation": [0.0, 0.0, 0.05],
        }

        hand_only = validate_arm_spec(_make_test_arm_spec(grasp_controller=joint_map))
        self.assertIn("'grasp_controller' is declared without 'tcp'", "; ".join(hand_only))

        point_only = validate_arm_spec(_make_test_arm_spec(tcp=tool_point))
        self.assertIn("'tcp' is declared without 'grasp_controller'", "; ".join(point_only))

        self.assertEqual(
            validate_arm_spec(_make_test_arm_spec(grasp_controller=joint_map, tcp=tool_point)),
            [],
        )

    async def test_the_hand_block_is_checked_field_by_field(self) -> None:
        """Every field of a declared hand is named when it is wrong."""
        issues = validate_arm_spec(
            _make_test_arm_spec(
                grasp_controller={
                    "config_path": "",
                    "approach_strategy": "sideways",
                    "graspable_width": "wide",
                },
                tcp={"parent_link": "", "prim_name": "", "translation": [0.0, 1.0]},
            )
        )
        joined = "; ".join(issues)
        for expected in (
            "'grasp_controller.config_path' is missing or empty",
            "'grasp_controller.approach_strategy' must be one of",
            "'grasp_controller.graspable_width' must be a finite number",
            "'tcp.parent_link' is missing or empty",
            "'tcp.prim_name' is missing or empty",
            "'tcp.translation' must be three numbers",
        ):
            self.assertIn(expected, joined)

    async def test_the_franka_joint_map_names_only_the_driven_finger_and_closes_on_a_high_trigger(
        self,
    ) -> None:
        """Grasp polarity is a measured quantity, and the shipped map pins which way it goes.

        ``panda_finger_joint2`` carries a mimic coupling and no drive, so it
        follows the driven finger and a second entry would command a joint PhysX
        takes no targets on.
        """
        config, errors = load_grasp_config(get_arm_spec("franka")["grasp_controller"]["config_path"])
        self.assertEqual(errors, [])
        self.assertIsNotNone(config)
        self.assertEqual([mapping.name for mapping in config.joints], ["panda_finger_joint1"])

        mapping = config.joints[0]
        self.assertEqual(tuple(mapping.input_range), (0.0, 1.0))
        # The joint's authored limits are [0.0, 0.04] and the upper bound is the
        # open pose, so a trigger at 1.0 closes only if the range is reversed.
        self.assertAlmostEqual(mapping.target_range[0], 0.04, places=6)
        self.assertAlmostEqual(mapping.target_range[1], 0.0, places=6)
        self.assertLess(mapping.target_range[1], mapping.target_range[0])

    async def test_invalid_in_memory_spec_is_refused_on_registration(self) -> None:
        """A draft registered from memory is validated on the way in."""
        draft = _make_test_arm_spec()
        del draft["ik"]
        with self.assertRaises(ValueError):
            register_arm_spec(draft)
        self.assertEqual(get_supported_arms(), SHIPPED_ARMS)

    async def test_unknown_arm_lists_the_supported_ones(self) -> None:
        """Asking for an arm that is not defined names the ones that are."""
        with self.assertRaises(ValueError) as caught:
            get_arm_spec("no_such_arm")
        for name in SHIPPED_ARMS:
            self.assertIn(name, str(caught.exception))

    async def test_arm_paths_omit_an_undeclared_articulation_root(self) -> None:
        """An arm that does not name its articulation root leaves the key absent."""
        with_root = get_arm_paths("/World/Teleop", "right", "ur3e")
        self.assertEqual(
            with_root["arm"],
            "/World/Teleop/arm_origin_xform/right_ur3e_root_xform/ur3e",
        )
        self.assertEqual(with_root["articulation_root"], f"{with_root['arm']}/root_joint")

        without_root = get_arm_paths("/World/Teleop", "left", "franka")
        self.assertNotIn("articulation_root", without_root)
        self.assertEqual(
            without_root["arm"],
            "/World/Teleop/arm_origin_xform/left_franka_root_xform/franka",
        )

        with self.assertRaises(ValueError):
            get_arm_paths("/World/Teleop", "middle", "ur3e")


class TestArmDefinitionRegistry(_IsolatedArmDefinitions):
    """Characterize the arm definition search path."""

    async def setUp(self) -> None:
        """Create a scratch definitions directory."""
        await super().setUp()
        self._directory = Path(tempfile.mkdtemp(prefix="teleop_arms_"))

    async def tearDown(self) -> None:
        """Drop registrations and the scratch directory."""
        unregister_arm_spec()
        unregister_arm_definitions()
        shutil.rmtree(self._directory, ignore_errors=True)

    def _write(self, filename: str, spec: Mapping[str, object]) -> None:
        """Write one definition into the scratch directory."""
        import yaml

        with (self._directory / filename).open("w", encoding="utf-8") as file_obj:
            yaml.safe_dump(dict(spec), file_obj, sort_keys=False)

    async def test_clearing_test_registry_preserves_user_record(self) -> None:
        """The test fixture must keep unregister-all away from the user's file."""
        user_record = self._directory / "user_dirs.yaml"
        user_search = DefinitionDirectorySearchPath("arms", store_path=user_record)
        user_search.add(self._directory)
        original = user_record.read_bytes()
        with patch(
            "isaacsim.replicator.teleop._definitions.get_teleop_definition_dirs_path", return_value=str(user_record)
        ):
            register_arm_definitions(self._directory, persist=False)
            unregister_arm_definitions()
        self.assertEqual(user_record.read_bytes(), original)
        self.assertEqual(
            DefinitionDirectorySearchPath("arms", store_path=user_record).paths(),
            (self._directory.resolve(),),
        )

    async def test_registered_directory_is_searched_after_the_builtin_one(self) -> None:
        """A registered directory extends the search path without replacing it."""
        builtin = get_arm_search_path()
        self.assertEqual(len(builtin), 1)

        registered = register_arm_definitions(self._directory, persist=False)
        self.assertEqual(get_arm_search_path(), (builtin[0], registered))

        unregister_arm_definitions(self._directory)
        self.assertEqual(get_arm_search_path(), builtin)

    async def test_registered_definition_shadows_a_shipped_one(self) -> None:
        """A later directory overrides a shipped definition of the same name."""
        shadow = get_arm_spec("ur3e")
        shadow["end_effector"]["link_name"] = "wrist_2_link"
        shadow["end_effector"].pop("chain_joints", None)
        self._write("ur3e.yaml", shadow)
        register_arm_definitions(self._directory, persist=False)

        self.assertEqual(get_arm_spec("ur3e")["end_effector"]["link_name"], "wrist_2_link")
        unregister_arm_definitions(self._directory)
        self.assertEqual(get_arm_spec("ur3e")["end_effector"]["link_name"], "wrist_3_link")

    async def test_underscore_prefixed_files_are_skipped(self) -> None:
        """A file marked as not a definition never registers as an arm."""
        draft = _make_test_arm_spec(name="draft_arm")
        del draft["ik"]
        self._write("_draft_arm.yaml", draft)
        register_arm_definitions(self._directory, persist=False)

        self.assertEqual(get_supported_arms(), SHIPPED_ARMS)

    async def test_duplicate_definition_in_one_directory_is_refused(self) -> None:
        """Two files in one directory claiming one name is an authoring mistake."""
        self._write("a.yaml", _make_test_arm_spec())
        self._write("b.yaml", _make_test_arm_spec())
        register_arm_definitions(self._directory, persist=False)

        with self.assertRaises(RuntimeError) as caught:
            get_supported_arms()
        self.assertIn(TEST_ARM_NAME, str(caught.exception))

    async def test_in_memory_spec_wins_over_a_directory(self) -> None:
        """A specification registered from memory shadows any file."""
        self._write("branched.yaml", _make_test_arm_spec())
        register_arm_definitions(self._directory, persist=False)
        self.assertEqual(get_arm_spec(TEST_ARM_NAME)["end_effector"]["link_name"], PROCEDURAL_EE_LINK)

        register_arm_spec(
            _make_test_arm_spec(
                end_effector={
                    "link_name": "link_2",
                    "rotation_offset_degrees": [0, 0, 0],
                }
            )
        )
        self.assertEqual(get_arm_spec(TEST_ARM_NAME)["end_effector"]["link_name"], "link_2")

    async def test_a_relative_grasp_config_path_resolves_against_the_definition_directory(
        self,
    ) -> None:
        """A joint map authored beside its definition is found through the definition, not the cwd.

        The pair is one unit, so it stays loadable wherever the directory is
        checked out. A relative path in a specification registered from memory
        has no directory to resolve against and is refused instead.
        """
        # The leading underscore marks the joint map as not an arm definition, so
        # registering the directory does not try to load it as one.
        _write_grasp_config(self._directory / "_branch_grasp.yaml", PROCEDURAL_BRANCH_JOINT)
        self._write(
            "branched.yaml",
            _make_test_arm_spec(
                tcp={
                    "parent_link": "tool_link",
                    "prim_name": "Tcp",
                    "translation": [0.0, 0.1, 0.0],
                },
                grasp_controller={"config_path": "_branch_grasp.yaml"},
            ),
        )
        register_arm_definitions(self._directory, persist=False)

        resolved = get_arm_spec(TEST_ARM_NAME)["grasp_controller"]["config_path"]
        self.assertEqual(Path(resolved), (self._directory / "_branch_grasp.yaml").resolve())
        config, errors = load_grasp_config(resolved)
        self.assertEqual(errors, [])
        self.assertEqual([mapping.name for mapping in config.joints], [PROCEDURAL_BRANCH_JOINT])

        unregister_arm_definitions(self._directory)
        with self.assertRaises(ValueError) as caught:
            register_arm_spec(
                _make_test_arm_spec(
                    tcp={
                        "parent_link": "tool_link",
                        "prim_name": "Tcp",
                        "translation": [0.0, 0.1, 0.0],
                    },
                    grasp_controller={"config_path": "_branch_grasp.yaml"},
                )
            )
        self.assertIn("requires a definition file to resolve against", str(caught.exception))

    async def test_a_grasp_config_path_that_does_not_exist_is_named(self) -> None:
        """A joint map named beside a definition that is not there fails at load, with the path."""
        self._write(
            "branched.yaml",
            _make_test_arm_spec(
                tcp={
                    "parent_link": "tool_link",
                    "prim_name": "Tcp",
                    "translation": [0.0, 0.1, 0.0],
                },
                grasp_controller={"config_path": "absent_grasp.yaml"},
            ),
        )
        register_arm_definitions(self._directory, persist=False)

        with self.assertRaises(RuntimeError) as caught:
            get_supported_arms()
        self.assertIn("absent_grasp.yaml", str(caught.exception))


class TestArmLayerOnBranchedArticulation(_IsolatedArmDefinitions):
    """Characterize the DOF partition the arm layer drives on a shared articulation."""

    async def setUp(self) -> None:
        """Create an empty stage and a scratch directory for authored joint maps."""
        await super().setUp()
        await app_utils.update_app_async()
        omni.replicator.core.orchestrator.set_capture_on_play(False)
        await stage_utils.create_new_stage_async()
        stage_utils.define_prim("/World", "Xform")
        self._temporary = tempfile.TemporaryDirectory()
        self._directory = Path(self._temporary.name)
        await app_utils.update_app_async()

    async def tearDown(self) -> None:
        """Stop the timeline, drain Replicator, and release the stage and scratch directory."""
        unregister_arm_spec()
        unregister_arm_definitions()
        omni.timeline.get_timeline_interface().stop()
        await app_utils.update_app_async()
        await omni.replicator.core.orchestrator.wait_until_complete_async()
        if stage_utils.is_stage_set() or omni.usd.get_context().get_stage() is not None:
            stage_utils.close_stage()
            await app_utils.update_app_async()
        self._temporary.cleanup()

    async def _configure(self, root_path: str, **spec_overrides: object) -> dict[str, object]:
        """Register the procedural definition and configure the controllers against the authored arm.

        A declared hand is resolved inside the arm prim, so the paths name the
        robot prim and the authored articulation root separately.
        """
        register_arm_spec(_make_test_arm_spec(**spec_overrides))
        await app_utils.update_app_async(steps=3)
        paths = {"arm": root_path}
        if "grasp_controller" in spec_overrides:
            paths = {"arm": PROCEDURAL_ROBOT_PATH, "articulation_root": root_path}
        return await setup_arm_controllers_async({"right": TEST_ARM_NAME}, {"right": paths})

    async def test_local_arm_loads_without_discovering_the_default_asset_server(self) -> None:
        """A custom local USD can load even when the default server is unavailable."""
        asset_path = Path(self._temporary.name) / "local_arm.usda"
        asset = Usd.Stage.CreateNew(str(asset_path))
        arm = UsdGeom.Xform.Define(asset, "/Robot").GetPrim()
        asset.SetDefaultPrim(arm)
        UsdGeom.Xform.Define(asset, f"/Robot/{PROCEDURAL_EE_LINK}")
        asset.GetRootLayer().Save()
        register_arm_spec(_make_test_arm_spec(asset_path=str(asset_path)))
        with patch(
            "isaacsim.storage.native.get_assets_root_path_async",
            side_effect=RuntimeError("Default asset server is unavailable"),
        ) as discover_root:
            paths = await load_arms_async({"right": TEST_ARM_NAME}, {"right": ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))})
        discover_root.assert_not_called()
        stage = stage_utils.get_current_stage()
        self.assertTrue(stage.GetPrimAtPath(f"{paths['right']['arm']}/{PROCEDURAL_EE_LINK}").IsValid())

    async def test_branch_joint_is_off_chain_and_never_commanded(self) -> None:
        """Only the root-to-EE chain receives IK targets, over a scripted move."""
        root_path = _build_procedural_arm()
        context = await self._configure(root_path)
        result = context["validation"]["right"]

        self.assertTrue(result.valid, result.message)
        self.assertTrue(result.is_fixed_base)
        self.assertEqual(result.dof_names, PROCEDURAL_DOF_NAMES)
        self.assertEqual(result.arm_dof_names, list(PROCEDURAL_CHAIN_JOINTS))
        self.assertEqual(result.arm_dof_indices, PROCEDURAL_CHAIN_INDICES)
        # The branch sits inside the arm's index span, so a partition taken as a
        # positional prefix of the same width would drive it and miss `joint_3`.
        self.assertEqual(result.dof_names.index(PROCEDURAL_BRANCH_JOINT), PROCEDURAL_BRANCH_INDEX)
        self.assertIn(PROCEDURAL_BRANCH_INDEX, set(range(len(PROCEDURAL_CHAIN_INDICES))))
        self.assertNotEqual(result.arm_dof_indices, list(range(len(PROCEDURAL_CHAIN_INDICES))))

        commanded: list[list[int]] = []
        set_targets = Articulation.set_dof_position_targets

        def record_targets(
            articulation: Articulation,
            positions: Any,
            *,
            indices: Any = None,
            dof_indices: Any = None,
        ) -> None:
            commanded.append([int(index) for index in np.asarray(dof_indices).reshape(-1)])
            set_targets(articulation, positions, indices=indices, dof_indices=dof_indices)

        start = context["ee_links"]["right"].get_world_poses()[0].numpy().reshape(-1, 3)[0]
        target = (
            tuple(float(value) for value in start + np.array([0.0, 0.05, 0.0])),
            (1.0, 0.0, 0.0, 0.0),
        )
        try:
            Articulation.set_dof_position_targets = record_targets
            await move_arms_to_targets_async(
                context,
                {"right": target},
                sample_count=5,
                max_steps_per_target=5,
                settle_steps=5,
            )
        finally:
            Articulation.set_dof_position_targets = set_targets
            stop_arm_controllers(context)

        self.assertTrue(
            commanded,
            "IK applied no DOF position targets while the timeline was playing",
        )
        commanded_indices = {index for call in commanded for index in call}
        self.assertEqual(sorted(commanded_indices), PROCEDURAL_CHAIN_INDICES)
        self.assertNotIn(
            PROCEDURAL_BRANCH_INDEX,
            commanded_indices,
            f"A joint off the root-to-EE chain received an IK target. Per-call indices: {commanded}",
        )

    async def test_move_report_carries_a_verdict_and_its_evidence(self) -> None:
        """The move report names a verdict, the errors behind it, and what was driven."""
        root_path = _build_procedural_arm()
        context = await self._configure(root_path)

        start = context["ee_links"]["right"].get_world_poses()[0].numpy().reshape(-1, 3)[0]
        target = (
            tuple(float(value) for value in start + np.array([0.0, 0.03, 0.0])),
            (1.0, 0.0, 0.0, 0.0),
        )
        report = await move_arms_to_targets_async(
            context,
            {"right": target},
            sample_count=5,
            max_steps_per_target=5,
            settle_steps=5,
        )
        stop_arm_controllers(context)

        self.assertIn(report["status"], ARM_MOVE_STATUSES)
        self.assertEqual(report["reached"], report["status"] == "tracked")
        for key in (
            "position_error",
            "orientation_error",
            "commanded_distance",
            "settle_steps",
            "steps",
        ):
            self.assertIn(key, report)
        self.assertAlmostEqual(report["commanded_distance"], 0.03, places=6)

        arm = report["arms"]["right"]
        self.assertEqual(arm["solver"], "position-based")
        self.assertEqual(arm["arm_dof_names"], list(PROCEDURAL_CHAIN_JOINTS))
        self.assertEqual(arm["arm_dof_indices"], PROCEDURAL_CHAIN_INDICES)
        # The backend flag is a tracking-error threshold or a manipulability
        # floor rather than a statement that a solution exists, so it is reported
        # as evidence and never as the verdict.
        self.assertIn("solver_reachable", arm["diagnostics"])
        self.assertIsInstance(arm["diagnostics"]["solver_reachable"], bool)
        # Every verdict carries the numbers it was reached from, so a caller can
        # see why rather than only what.
        for key in (
            "min_singular_value",
            "singular_value_floor",
            "joints_at_limit",
            "envelope",
            "residual_trace",
            "residual_trend",
        ):
            self.assertIn(key, arm["diagnostics"])

    async def test_declared_chain_that_contradicts_the_articulation_is_refused(
        self,
    ) -> None:
        """A definition naming the wrong chain joints fails setup and names both."""
        root_path = _build_procedural_arm()
        end_effector = {
            "link_name": PROCEDURAL_EE_LINK,
            "rotation_offset_degrees": [0.0, 0.0, 0.0],
            "chain_joints": ["joint_1", "joint_2", PROCEDURAL_BRANCH_JOINT],
        }
        with self.assertRaises(RuntimeError) as caught:
            await self._configure(root_path, end_effector=end_effector)
        message = str(caught.exception)
        self.assertIn(PROCEDURAL_BRANCH_JOINT, message)
        self.assertIn("joint_3", message)

    async def test_floating_base_arm_is_refused_at_setup(self) -> None:
        """An arm whose articulation root is not on its world joint is refused."""
        root_path = _build_procedural_arm(articulation_root_on_anchor=False)
        with self.assertRaises(RuntimeError) as caught:
            await self._configure(root_path)
        self.assertIn("fixed-base articulation", str(caught.exception))

    async def test_home_joint_positions_naming_an_absent_joint_is_refused(self) -> None:
        """A starting posture naming a joint the articulation lacks fails loudly."""
        root_path = _build_procedural_arm()
        with self.assertRaises(RuntimeError) as caught:
            await self._configure(root_path, home_joint_positions={"no_such_joint": 0.0})
        message = str(caught.exception)
        self.assertIn("no_such_joint", message)
        self.assertIn("joint_1", message)

    async def test_an_arm_declaring_no_hand_configures_no_grasp_controller(
        self,
    ) -> None:
        """An arm with a bare flange is set up exactly as it was before an arm could carry a hand."""
        root_path = _build_procedural_arm()
        context = await self._configure(root_path)
        try:
            self.assertEqual(context["grasp_sides"], ())
            self.assertEqual(context["grasp_dof_names"], {})
            self.assertEqual(context["grasp_dof_indices"], {})
            self.assertEqual(context["tool_to_tcp"], {})
            # Commanding a hand that was never declared is a no-op rather than
            # an error, so a caller can drive a mixed set of arms uniformly.
            await set_arm_grasp_async(context, True, settle_steps=1)
            with self.assertRaises(KeyError):
                move_arm_tcp_targets(context, {"right": ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))})
        finally:
            stop_arm_controllers(context)

    async def test_ik_never_writes_a_grasp_joint_on_a_shared_articulation(self) -> None:
        """IK and a declared hand partition one articulation by name, over a scripted move.

        The hand's joint sits inside the arm's index span, so a partition taken
        as a positional prefix would drive it. Both controllers resolve their own
        joints by name, which is why the partition holds.
        """
        root_path = _build_procedural_arm()
        context = await self._configure(
            root_path,
            tcp={
                "parent_link": "tool_link",
                "prim_name": "Tcp",
                "translation": [0.0, 0.1, 0.0],
            },
            grasp_controller={
                "config_path": _write_grasp_config(self._directory / "_grasp.yaml", PROCEDURAL_BRANCH_JOINT)
            },
        )
        try:
            self.assertEqual(context["grasp_sides"], ("right",))
            self.assertEqual(context["grasp_dof_names"]["right"], [PROCEDURAL_BRANCH_JOINT])
            self.assertEqual(context["grasp_dof_indices"]["right"], [PROCEDURAL_BRANCH_INDEX])

            commanded: list[list[int]] = []
            set_targets = Articulation.set_dof_position_targets

            def record_targets(
                articulation: Articulation,
                positions: Any,
                *,
                indices: Any = None,
                dof_indices: Any = None,
            ) -> None:
                commanded.append([int(index) for index in np.asarray(dof_indices).reshape(-1)])
                set_targets(articulation, positions, indices=indices, dof_indices=dof_indices)

            start = context["ee_links"]["right"].get_world_poses()[0].numpy().reshape(-1, 3)[0]
            target = (
                tuple(float(value) for value in start + np.array([0.0, 0.05, 0.0])),
                (1.0, 0.0, 0.0, 0.0),
            )
            try:
                Articulation.set_dof_position_targets = record_targets
                await move_arms_to_targets_async(
                    context,
                    {"right": target},
                    sample_count=5,
                    max_steps_per_target=5,
                    settle_steps=5,
                )
            finally:
                Articulation.set_dof_position_targets = set_targets

            ik_calls = [call for call in commanded if sorted(call) == PROCEDURAL_CHAIN_INDICES]
            self.assertTrue(ik_calls, f"IK applied no chain targets. Per-call indices: {commanded}")
            for call in ik_calls:
                self.assertNotIn(PROCEDURAL_BRANCH_INDEX, call)
        finally:
            stop_arm_controllers(context)

    async def test_a_commanded_grasp_drives_only_the_declared_hand_joint(self) -> None:
        """Closing a hand moves its own joint and leaves the arm chain where IK holds it."""
        root_path = _build_procedural_arm()
        context = await self._configure(
            root_path,
            tcp={
                "parent_link": "tool_link",
                "prim_name": "Tcp",
                "translation": [0.0, 0.1, 0.0],
            },
            grasp_controller={
                "config_path": _write_grasp_config(self._directory / "_grasp.yaml", PROCEDURAL_BRANCH_JOINT)
            },
        )
        try:
            robot = context["robots"]["right"]
            await set_arm_grasp_async(context, False, settle_steps=30)
            opened = np.asarray(robot.get_dof_positions().numpy(), dtype=np.float64).reshape(-1)
            await set_arm_grasp_async(context, True, settle_steps=60)
            closed = np.asarray(robot.get_dof_positions().numpy(), dtype=np.float64).reshape(-1)

            travel = np.abs(closed - opened)
            self.assertGreater(travel[PROCEDURAL_BRANCH_INDEX], 0.1)
            for index in PROCEDURAL_CHAIN_INDICES:
                self.assertLess(
                    travel[index],
                    1.0e-2,
                    f"joint at DOF {index} moved when the hand closed",
                )
        finally:
            stop_arm_controllers(context)


class TestArmLoadsFromDefinition(_IsolatedArmDefinitions):
    """Characterize loading a shipped arm onto a bare stage and tracking a target."""

    async def setUp(self) -> None:
        """Create an empty stage with a physics scene."""
        await super().setUp()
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

    async def test_ur3e_loads_configures_and_tracks_a_target(self) -> None:
        """A shipped arm reaches a commanded pose with no hand-authored stage."""
        base_pose = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        paths = await load_arms_async({"right": "ur3e"}, {"right": base_pose})
        context = await setup_arm_controllers_async({"right": "ur3e"}, paths)
        try:
            result = context["validation"]["right"]
            self.assertTrue(result.valid, result.message)
            self.assertTrue(result.is_fixed_base)
            self.assertEqual(
                result.arm_dof_names,
                list(get_arm_spec("ur3e")["end_effector"]["chain_joints"]),
            )
            self.assertEqual(result.arm_dof_indices, [0, 1, 2, 3, 4, 5])

            # `RigidPrim` reports the simulated body; `XformPrim` would report the
            # spawn pose forever, because physics never writes back to authored USD.
            start_position, start_orientation = context["ee_links"]["right"].get_world_poses()
            start = np.asarray(start_position.numpy(), dtype=np.float64).reshape(-1, 3)[0]

            from isaacsim.replicator.teleop.scripted_arm import _read_end_effector_poses

            tool_pose = _read_end_effector_poses(context)["right"]
            target = (
                tuple(float(value) for value in np.asarray(tool_pose[0]) + np.array([0.0, 0.0, UR3E_MOVE_DISTANCE])),
                tool_pose[1],
            )
            report = await move_arms_to_targets_async(context, {"right": target})

            self.assertEqual(report["status"], "tracked", f"UR3e did not track its target: {report}")
            self.assertLess(report["position_error"], 0.005)
            self.assertAlmostEqual(report["commanded_distance"], UR3E_MOVE_DISTANCE, places=6)

            end = np.asarray(
                context["ee_links"]["right"].get_world_poses()[0].numpy(),
                dtype=np.float64,
            ).reshape(
                -1, 3
            )[0]
            self.assertAlmostEqual(float(end[2] - start[2]), UR3E_MOVE_DISTANCE, delta=0.005)
            self.assertLess(float(np.linalg.norm((end - start)[:2])), 0.005)
        finally:
            stop_arm_controllers(context)

    async def test_home_posture_leaves_the_authored_singularity(self) -> None:
        """The declared starting posture is away from the asset's singular default."""
        paths = await load_arms_async({"right": "ur3e"}, {"right": ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))})
        context = await setup_arm_controllers_async({"right": "ur3e"}, paths)
        try:
            robot = Articulation(context["validation"]["right"].articulation_path)
            ee_link_index = int(robot.get_link_indices("wrist_3_link").numpy().item())
            jacobian = robot.get_jacobian_matrices().numpy()[:, ee_link_index - 1]
            min_singular_value = float(np.linalg.svd(jacobian[0], compute_uv=False)[-1])
            # The asset ships fully extended, where the smallest singular value is
            # zero and a differential solver has no conditioned direction to move in.
            self.assertGreater(min_singular_value, 0.01)
            self.assertEqual(
                set(context["home_joint_positions"]["right"]),
                set(get_arm_spec("ur3e")["home_joint_positions"]),
            )
            # Read from the articulation rather than from the solver, so it means
            # the same thing on every backend.
            self.assertAlmostEqual(
                measure_arm_manipulability(context)["right"],
                min_singular_value,
                places=6,
            )
        finally:
            stop_arm_controllers(context)

    async def test_authored_zero_pose_has_singular_jacobian(self) -> None:
        """Measure the authored singularity without assuming a move cannot escape it."""
        paths = await load_arms_async({"right": "ur3e"}, {"right": ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))})
        # `home=False` keeps the asset's authored pose, which is the fixture: the
        # smallest singular value of its end-effector Jacobian there is zero, so
        # the arm has a direction it cannot be moved in at any joint rate.
        context = await setup_arm_controllers_async({"right": "ur3e"}, paths, home=False)
        try:
            self.assertLess(measure_arm_manipulability(context)["right"], 1e-4)
            # Solver steps and physics can move this arm out of the singularity.
            # The procedural arm in `test_arm_reachability` covers a move that
            # remains singular, independent of vendor-asset dynamics.
        finally:
            stop_arm_controllers(context)

    async def test_target_past_the_measured_reach_reports_unreachable(self) -> None:
        """An out-of-reach target names the task rather than the arm."""
        paths = await load_arms_async({"right": "ur3e"}, {"right": ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))})
        context = await setup_arm_controllers_async({"right": "ur3e"}, paths)
        try:
            envelope = context["workspace"]["right"]
            self.assertEqual(context["workspace_issues"], {})
            self.assertLess(
                envelope["fk_residual"],
                1e-3,
                f"Chain disagrees with the simulation: {envelope}",
            )

            from isaacsim.replicator.teleop.scripted_arm import _read_end_effector_poses

            _, tool_orientation = _read_end_effector_poses(context)["right"]
            beyond = float(envelope["reach_max"]) * 1.5
            self.assertFalse(is_position_in_workspace(envelope, (beyond, 0.0, 0.2)))
            report = await move_arms_to_targets_async(
                context,
                {"right": ((beyond, 0.0, 0.2), tool_orientation)},
                settle_steps=30,
            )

            self.assertEqual(
                report["status"],
                "unreachable",
                f"A target past the measured reach: {report}",
            )
            evidence = report["arms"]["right"]["diagnostics"]["envelope"]
            self.assertFalse(evidence["inside"])
            self.assertGreater(evidence["base_distance"], evidence["reach_max"])
            # The backend's own flag is why this needed a verdict of its own: it
            # is a tracking-error threshold, and it stays evidence rather than
            # becoming the verdict.
            self.assertIn("solver_reachable", report["arms"]["right"]["diagnostics"])
        finally:
            stop_arm_controllers(context)

    async def test_a_fractional_anchor_places_a_target_this_arm_reaches(self) -> None:
        """An anchor scaled by measured reach resolves to a tracked move on this arm."""
        paths = await load_arms_async({"right": "ur3e"}, {"right": ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))})
        context = await setup_arm_controllers_async({"right": "ur3e"}, paths)
        try:
            envelope = context["workspace"]["right"]

            from isaacsim.replicator.teleop.scripted_arm import _read_end_effector_poses

            tool_position, tool_orientation = _read_end_effector_poses(context)["right"]
            # The envelope records the posture it was measured from, so an anchor
            # of all zeroes is that posture and carries no arm coordinates.
            self.assertEqual(
                tuple(round(value, 6) for value in workspace_anchor_position(envelope, (0.0, 0.0, 0.0))),
                tuple(round(float(value), 6) for value in tool_position),
            )

            for fractions in ((0.1, 0.0, 0.0), (0.0, 0.1, 0.0), (0.0, 0.0, -0.1)):
                anchor = workspace_anchor_position(envelope, fractions)
                self.assertTrue(is_position_in_workspace(envelope, anchor))
                report = await move_arms_to_targets_async(
                    context,
                    {"right": (anchor, tool_orientation)},
                    envelopes={"right": envelope},
                )
                self.assertEqual(report["status"], "tracked", f"Anchor {fractions}: {report}")
                self.assertLess(report["position_error"], 0.005)
        finally:
            stop_arm_controllers(context)
