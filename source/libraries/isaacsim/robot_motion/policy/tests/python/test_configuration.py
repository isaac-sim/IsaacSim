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


"""Sim-free unit tests for the typed policy environment config views."""

import unittest
from pathlib import Path
from typing import Any

import pytest
import yaml
from isaacsim.robot_motion.policy import PolicyEnvConfig

_JOINT_NAMES = ["joint_a", "joint_b"]


def _make_config() -> dict[str, Any]:
    """Build a minimal valid exported env config covering every typed view.

    Returns:
        A parsed-config-shaped dictionary.
    """
    return {
        "decimation": 4,
        "episode_length_s": 8.0,
        "sim": {
            "dt": 0.005,
            "render_interval": 4,
            "physx": {"solver_type": 1},
            "physics": {"default_shape_cfg": {"gap": 0.01, "ke": 2500.0}},
        },
        "scene": {
            "robot": {
                "init_state": {
                    "pos": [0.0, 0.0, 0.6],
                    "rot": [0.0, 0.0, 0.6, 0.8],
                    "joint_pos": {"joint_a": 0.25, "joint_b": -0.5},
                    "joint_vel": 0.0,
                },
                "actuators": {
                    "legs": {
                        "joint_names_expr": ["joint_a", "joint_b"],
                        "effort_limit_sim": 80.0,
                        "velocity_limit_sim": None,
                        "stiffness": {"joint_a": 60.0, "joint_b": 40.0},
                        "damping": 5.0,
                        "armature": 0.01,
                    }
                },
                "spawn": {
                    "usd_path": "/assets/robot.usd",
                    "articulation_props": {"enabled_self_collisions": False},
                    "rigid_props": {"disable_gravity": False},
                    "joint_drive_props": {"ensure_drives_exist": True},
                },
            },
            "contact_forces": {"prim_path": "/World/robot/.*"},
            "cabinet": {
                "spawn": {"usd_path": "/assets/cabinet.usd"},
                "init_state": {
                    "pos": [0.8, 0.0, 0.4],
                    "rot": [0.0, 0.0, 1.0, 0.0],
                    "joint_pos": {"drawer_joint": 0.1},
                    "joint_vel": 0.0,
                },
            },
        },
        "events": {
            "robot_material": {
                "mode": "startup",
                "func": "isaaclab.envs.mdp.events:randomize_rigid_body_material",
                "params": {
                    "asset_cfg": {"name": "robot", "body_names": ".*"},
                    "static_friction_range": [0.8, 1.2],
                    "dynamic_friction_range": [1.1, 1.5],
                    "restitution_range": [0.0, 0.2],
                    "make_consistent": True,
                    "num_buckets": 16,
                },
            }
        },
        "observations": {
            "policy": {
                "concatenate_terms": True,
                "concatenate_dim": -1,
                "enable_corruption": True,
                "history_length": None,
                "flatten_history_dim": True,
                "base_lin_vel": {
                    "func": "isaaclab.envs.mdp.observations:base_lin_vel",
                    "params": {},
                    "modifiers": None,
                    "noise": {"n_min": -0.1, "n_max": 0.1},
                    "clip": None,
                    "scale": None,
                    "history_length": 0,
                    "flatten_history_dim": True,
                },
                "velocity_commands": {
                    "func": "isaaclab.envs.mdp.observations:generated_commands",
                    "params": {"command_name": "base_velocity"},
                    "modifiers": None,
                    "noise": None,
                    "clip": [-10.0, 10.0],
                    "scale": 2.0,
                    "history_length": 0,
                    "flatten_history_dim": True,
                },
                "height_scan": None,
            }
        },
        "actions": {
            "joint_pos": {
                "class_type": "isaaclab.envs.mdp.actions.joint_actions:JointPositionAction",
                "asset_name": "robot",
                "debug_vis": False,
                "clip": None,
                "joint_names": [".*"],
                "scale": 0.5,
                "offset": 0.0,
                "preserve_order": False,
                "use_default_offset": True,
            }
        },
    }


class TestPolicyEnvConfigConstruction(unittest.TestCase):
    """Validate construction, timing, spawn, and root-pose views."""

    def test_timing_and_spawn_views(self) -> None:
        """The timing and spawn views expose their exported configuration."""
        config = PolicyEnvConfig(_make_config())
        self.assertEqual(config.timing.decimation, 4)
        self.assertEqual(config.timing.physics_dt, 0.005)
        self.assertEqual(config.timing.render_interval, 4)
        self.assertEqual(config.spawn.usd_path, "/assets/robot.usd")
        self.assertEqual(dict(config.spawn.articulation_props), {"enabled_self_collisions": False})
        self.assertEqual(dict(config.spawn.rigid_body_props), {"disable_gravity": False})
        self.assertEqual(dict(config.spawn.joint_drive_props), {"ensure_drives_exist": True})

    def test_unidentified_rotation_dialect_requires_explicit_order(self) -> None:
        """Unknown exports cannot silently select a different physical orientation."""
        data = _make_config()
        data["sim"].pop("physx")
        data["sim"].pop("physics")
        with self.assertRaisesRegex(ValueError, "quaternion_order"):
            _ = PolicyEnvConfig(data).initial_root_pose
        self.assertEqual(PolicyEnvConfig(data, quaternion_order="xyzw").initial_root_pose[1], [0.0, 0.0, 0.6, 0.8])
        self.assertEqual(PolicyEnvConfig(data, quaternion_order="wxyz").initial_root_pose[1], [0.0, 0.6, 0.8, 0.0])
        with self.assertRaisesRegex(ValueError, "quaternion_order"):
            PolicyEnvConfig(data, quaternion_order="unknown")

    def test_task_scene_views_are_deterministic(self) -> None:
        """Task reset state and material ranges resolve deterministically."""
        config = PolicyEnvConfig(_make_config())
        self.assertEqual(config.scene_entity_root_pose("cabinet"), ([0.8, 0.0, 0.4], [0.0, 0.0, 1.0, 0.0]))
        self.assertEqual(
            config.scene_entity_joint_default_state("cabinet", ["drawer_joint", "door_joint"]), ((0.1, 0.0), (0.0, 0.0))
        )
        self.assertEqual(len(config.startup_material_events), 1)
        event = config.startup_material_events[0]
        self.assertEqual(event.name, "robot_material")
        self.assertEqual(event.entity_name, "robot")
        self.assertEqual(event.body_patterns, (".*",))
        self.assertEqual(event.static_friction, 1.0)
        self.assertEqual(event.dynamic_friction, 1.0)
        self.assertEqual(event.restitution, 0.1)


class TestJointProperties(unittest.TestCase):
    """Validate strict per-joint property resolution."""

    def test_property_patterns_are_scoped_to_owning_group(self) -> None:
        """Disjoint groups may reuse broad property patterns without overriding each other."""
        groups = {
            name: {
                "joint_names_expr": [joint],
                **{
                    key: {".*": value}
                    for key in ("stiffness", "damping", "armature", "effort_limit_sim", "velocity_limit_sim")
                },
            }
            for name, joint, value in (("left", "joint_a", 10.0), ("right", "joint_b", 20.0))
        }
        for ordered in (groups, dict(reversed(list(groups.items())))):
            with self.subTest(order=list(ordered)):
                data = _make_config()
                data["scene"]["robot"]["actuators"] = ordered
                properties = PolicyEnvConfig(data).joint_properties(_JOINT_NAMES)
                for field in ("stiffness", "damping", "armature", "effort_limits", "velocity_limits"):
                    self.assertEqual(getattr(properties, field), (10.0, 20.0))

    def test_joint_properties_resolve_in_order(self) -> None:
        """Properties resolve per joint in the requested order."""
        config = PolicyEnvConfig(_make_config())
        properties = config.joint_properties(_JOINT_NAMES)
        self.assertEqual(properties.joint_names, ("joint_a", "joint_b"))
        self.assertEqual(properties.effort_limits, (80.0, 80.0))
        self.assertEqual(properties.velocity_limits, (None, None))
        self.assertEqual(properties.stiffness, (60.0, 40.0))
        self.assertEqual(properties.damping, (5.0, 5.0))
        self.assertEqual(properties.armature, (0.01, 0.01))
        self.assertEqual(properties.default_positions, (0.25, -0.5))
        self.assertEqual(properties.default_velocities, (0.0, 0.0))

    def test_initial_joint_patterns_allow_missing_but_reject_overlapping_entries(self) -> None:
        """Partial reset mappings default to zero; conflicting entries must not depend on YAML order."""
        for field, attribute in (("joint_pos", "default_positions"), ("joint_vel", "default_velocities")):
            with self.subTest(field=field):
                data = _make_config()
                data["scene"]["robot"]["init_state"][field] = {"joint_a": 0.25}
                properties = PolicyEnvConfig(data).joint_properties(_JOINT_NAMES)
                self.assertEqual(getattr(properties, attribute), (0.25, 0.0))
                data["scene"]["robot"]["init_state"][field]["joint_.*"] = 0.5
                with self.assertRaisesRegex(ValueError, "multiple patterns"):
                    PolicyEnvConfig(data).joint_properties(_JOINT_NAMES)

    def test_mapping_properties_resolve_independently_of_group_pattern(self) -> None:
        """Narrow property patterns resolve within a broadly matched actuator group."""
        data = _make_config()
        actuator = data["scene"]["robot"]["actuators"]["legs"]
        actuator["joint_names_expr"] = ["joint_.*"]
        actuator["stiffness"] = {"joint_a": 60.0, "joint_b": 40.0}
        actuator["damping"] = {"joint_a": 6.0, "joint_b": 4.0}
        properties = PolicyEnvConfig(data).joint_properties(_JOINT_NAMES)
        self.assertEqual(properties.stiffness, (60.0, 40.0))
        self.assertEqual(properties.damping, (6.0, 4.0))

    def test_unmatched_joint_rejected(self) -> None:
        """A joint matching no actuator group pattern fails naming the joint."""
        config = PolicyEnvConfig(_make_config())
        with self.assertRaisesRegex(ValueError, "'joint_c'"):
            config.joint_properties(["joint_a", "joint_c"])

    def test_overlapping_actuator_groups_rejected(self) -> None:
        """A joint matched by two actuator groups fails naming both groups."""
        data = _make_config()
        data["scene"]["robot"]["actuators"]["arms"] = {
            "joint_names_expr": ["joint_b"],
            "stiffness": 10.0,
            "damping": 1.0,
            "armature": 0.0,
        }
        config = PolicyEnvConfig(data)
        with self.assertRaisesRegex(ValueError, "legs.*arms|arms.*legs"):
            config.joint_properties(_JOINT_NAMES)

    def test_incomplete_pattern_keyed_property_rejected(self) -> None:
        """A pattern-keyed gain mapping that does not cover a joint fails."""
        data = _make_config()
        data["scene"]["robot"]["actuators"]["legs"]["stiffness"] = {"joint_a": 60.0}
        config = PolicyEnvConfig(data)
        with self.assertRaisesRegex(ValueError, "'joint_b'.*stiffness"):
            config.joint_properties(_JOINT_NAMES)

    def test_literal_joint_pattern_matches_uniquified_usd_name(self) -> None:
        """A literal config name remains compatible with an imported USD suffix.

        Migrated from ``test_config_loader.py``: USD imports may uniquify a joint name (the
        Menagerie ``torso`` joint imports as ``torso_1``), and the exported config still keys
        every property by the trained literal name.
        """
        data = {
            "decimation": 4,
            "sim": {"dt": 0.005, "render_interval": 4},
            "scene": {
                "robot": {
                    "actuators": {
                        "torso": {
                            "joint_names_expr": ["torso"],
                            "effort_limit": 300,
                            "velocity_limit": 7.5,
                            "velocity_limit_sim": 100,
                            "stiffness": {"torso": 200},
                            "damping": {"torso": 5},
                            "armature": 0.1,
                        }
                    },
                    "init_state": {"joint_pos": {"torso": 0.25}, "joint_vel": {"torso": 0.0}},
                }
            },
        }
        properties = PolicyEnvConfig(data).joint_properties(["torso_1"])
        self.assertEqual(properties.effort_limits, (300.0,))
        self.assertEqual(properties.velocity_limits, (100.0,))
        self.assertEqual(properties.stiffness, (200,))
        self.assertEqual(properties.damping, (5,))
        self.assertEqual(properties.armature, (0.1,))
        self.assertEqual(properties.default_positions, (0.25,))
        self.assertEqual(properties.default_velocities, (0.0,))
        with self.assertRaisesRegex(ValueError, "'torso_extra'.*does not match"):
            PolicyEnvConfig(data).joint_properties(["torso_extra"])

    def test_literal_joint_pattern_does_not_match_arbitrary_prefix(self) -> None:
        """A literal group does not steal a longer joint name that merely shares its prefix."""
        data = _make_config()
        legs = data["scene"]["robot"]["actuators"]["legs"]
        legs["joint_names_expr"] = ["joint_a"]
        data["scene"]["robot"]["actuators"]["arms"] = {
            "joint_names_expr": ["joint_ab"],
            "effort_limit_sim": 40.0,
            "velocity_limit_sim": None,
            "stiffness": 20.0,
            "damping": 2.0,
            "armature": 0.0,
        }
        data["scene"]["robot"]["init_state"]["joint_pos"]["joint_ab"] = 0.75
        properties = PolicyEnvConfig(data).joint_properties(["joint_a", "joint_ab"])
        self.assertEqual(properties.stiffness, (60.0, 20.0))
        self.assertEqual(properties.default_positions, (0.25, 0.75))

    def test_actuator_velocity_limit_does_not_replace_simulation_limit(self) -> None:
        """An actuator-model velocity limit does not overwrite an imported simulation limit.

        Migrated from ``test_config_loader.py``: only ``velocity_limit_sim`` configures
        physics; a configured actuator-model ``velocity_limit`` must not leak into it.
        """
        data = _make_config()
        data["scene"]["robot"]["actuators"]["legs"]["velocity_limit"] = 7.5
        properties = PolicyEnvConfig(data).joint_properties(_JOINT_NAMES)
        self.assertEqual(properties.velocity_limits, (None, None))

    def test_unset_armature_preserves_imported_value(self) -> None:
        """A null exported armature remains unset rather than becoming zero."""
        data = _make_config()
        data["scene"]["robot"]["actuators"]["legs"]["armature"] = None
        properties = PolicyEnvConfig(data).joint_properties(_JOINT_NAMES)
        self.assertEqual(properties.armature, (None, None))

    def test_explicit_actuator_is_rejected(self) -> None:
        """Explicit actuator exports cannot silently use implicit physics drives."""
        data = _make_config()
        data["scene"]["robot"]["actuators"]["legs"] = {
            "class_type": "isaaclab.actuators.actuator_net:ActuatorNetLSTM",
            "joint_names_expr": ["joint_a", "joint_b"],
            "effort_limit": 80,
            "effort_limit_sim": None,
            "network_file": "omniverse://dummy/net.pt",
            "stiffness": 0,
            "damping": 0,
            "armature": 0,
        }
        with self.assertRaisesRegex(NotImplementedError, "implicit actuators only"):
            PolicyEnvConfig(data).joint_properties(_JOINT_NAMES)


@pytest.mark.parametrize("dialect", ["physx", "physics", "newton_cfg"])
def test_export_loading_and_quaternion_conventions(tmp_path: Path, dialect: str) -> None:
    """One local export covers file loading, quaternion conventions, and canonical configuration views.

    These are export dialects, not live physics engines. Nonidentity quaternions
    expose component-order mistakes; tagged YAML must parse without importing
    the training application or constructing its Python objects.

    Args:
        tmp_path: Temporary export directory.
        dialect: Simulation key identifying the exported quaternion convention.
    """
    data = _make_config()
    data["sim"] = {"dt": 0.005, "render_interval": 4, dialect: {}}
    robot = data["scene"]["robot"]
    robot["init_state"]["rot"] = (0.0, 0.0, 0.6, 0.8) if dialect == "physics" else (0.8, 0.0, 0.0, 0.6)
    robot["actuators"]["legs"]["velocity_limit"] = 7.5
    data["scene"]["terrain"] = {
        "physics_material": {"static_friction": 1.0, "dynamic_friction": 1.0, "restitution": 0.0}
    }
    path = tmp_path / "env.yaml"
    path.write_text(
        yaml.dump(data) + "selector: !!python/object/apply:builtins.slice\n- [null, null, null]\n",
        encoding="utf-8",
    )
    config = PolicyEnvConfig.from_file(str(path))
    assert (config.timing.physics_dt, config.timing.decimation, config.timing.render_interval) == (0.005, 4, 4)
    # Both dialects describe the same rotation; the library reports it in the native XYZW order.
    assert config.scene_entity_initial_state("robot").orientation == (0.0, 0.0, 0.6, 0.8)
    assert config.scene_entity_initial_state("robot").position == (0.0, 0.0, 0.6)
    assert config.scene_entity_initial_state("robot").joint_position_patterns == {"joint_a": 0.25, "joint_b": -0.5}
    assert config.spawn.usd_path == "/assets/robot.usd"
    names = ("joint_b", "joint_a")
    properties = config.joint_properties(names)
    assert properties.stiffness == (40.0, 60.0)
    assert properties.velocity_limits == (None, None)
    assert config.contact_materials.ground.static_friction == 1.0
    assert config.contact_materials.robot.dynamic_friction == 1.0


@pytest.mark.parametrize("tag", ["!training_tag", "!!python/object/apply:builtins.eval"])
def test_unsupported_yaml_tags_are_rejected(tmp_path: Path, tag: str) -> None:
    """Unknown training objects cannot silently acquire different deployment semantics.

    Args:
        tmp_path: Temporary export directory.
        tag: Unsupported YAML tag to reject.
    """
    path = tmp_path / "env.yaml"
    path.write_text(f"value: {tag} ['1 + 1']\n", encoding="utf-8")
    with pytest.raises(yaml.constructor.ConstructorError):
        PolicyEnvConfig.from_file(str(path))


@pytest.mark.parametrize(
    "dt,decimation",
    [(float("nan"), 4), (float("inf"), 4), (-0.1, 4), (0.005, 1.5), (0.005, True), (0.005, float("inf"))],
)
def test_invalid_timing(tmp_path: Path, dt: float, decimation: object) -> None:
    """Reject nonfinite timing and nonintegral control cadence.

    Args:
        tmp_path: Isolated temporary directory supplied by pytest.
        dt: Physics timestep under validation.
        decimation: Exported control decimation under validation.
    """
    path = tmp_path / "env.yaml"
    path.write_text(yaml.safe_dump({"sim": {"dt": dt}, "decimation": decimation}))
    with pytest.raises(ValueError, match="timing"):
        PolicyEnvConfig.from_file(str(path)).timing


@pytest.mark.parametrize(
    "field,value",
    [
        ("effort_limit", float("nan")),
        ("velocity_limit", -1.0),
        ("stiffness", float("inf")),
        ("damping", -1.0),
        ("armature", float("nan")),
    ],
)
def test_invalid_actuator_values(tmp_path: Path, field: str, value: float) -> None:
    """Reject invalid gains and limits instead of silently replacing NaNs.

    Args:
        tmp_path: Isolated temporary directory supplied by pytest.
        field: Actuator property to replace with an invalid value.
        value: Scalar or pattern-keyed property value.
    """
    path = tmp_path / "env.yaml"
    group = {"class_type": "package:ImplicitActuator", "joint_names_expr": [".*"], field: value}
    path.write_text(yaml.safe_dump({"scene": {"robot": {"actuators": {"all": group}}}}))
    with pytest.raises(ValueError, match="Actuator"):
        PolicyEnvConfig.from_file(str(path)).joint_properties(("joint",))


@pytest.mark.parametrize("mode", [None, "average", "multiply", "max"])
def test_contact_combine_defaults_do_not_override_exported_ground(mode: str | None) -> None:
    """Absent robot modes use USD/Isaac Lab defaults; explicit ground modes are retained.

    Args:
        mode: Authored ground mode, or None to omit it.
    """
    data = _make_config()
    material = {"static_friction": 1.0, "dynamic_friction": 0.8, "restitution": 0.0}
    if mode is not None:
        material.update(friction_combine_mode=mode, restitution_combine_mode=mode)
    data["sim"]["physics_material"] = material
    materials = PolicyEnvConfig(data).contact_materials
    assert materials.ground.friction_combine_mode == (mode or "average")
    assert materials.robot.friction_combine_mode == "average"
    assert materials.robot.restitution_combine_mode == "average"


@pytest.mark.parametrize("body_names", [None, ".*", [".*"]])
def test_whole_robot_material_event_is_deployed(body_names: object) -> None:
    """A startup material event that covers every robot link becomes the robot material.

    Args:
        body_names: Exported link selector that selects the whole robot.
    """
    data = _make_config()
    data["sim"]["physics_material"] = {"static_friction": 1.0, "dynamic_friction": 0.8, "restitution": 0.0}
    data["events"]["robot_material"]["params"]["asset_cfg"]["body_names"] = body_names
    # Events for other scene entities do not configure the robot.
    data["events"]["cabinet_material"] = {
        "mode": "startup",
        "func": "isaaclab.envs.mdp.events:randomize_rigid_body_material",
        "params": {"asset_cfg": {"name": "cabinet", "body_names": "handle"}, "static_friction_range": [0.1, 0.1]},
    }
    assert PolicyEnvConfig(data).contact_materials.robot.static_friction == pytest.approx(1.0)


@pytest.mark.parametrize("change", ["link_subset", "second_event"])
def test_robot_material_events_that_cannot_be_reproduced_are_rejected(change: str) -> None:
    """Deployment binds one material to the whole robot, so it rejects anything finer.

    Args:
        change: Training randomization the single robot material cannot reproduce.
    """
    data = _make_config()
    data["sim"]["physics_material"] = {"static_friction": 1.0, "dynamic_friction": 0.8, "restitution": 0.0}
    event = data["events"]["robot_material"]
    if change == "link_subset":
        event["params"]["asset_cfg"]["body_names"] = [".*_ankle_link"]
    else:
        data["events"]["feet_material"] = {**event, "params": {**event["params"]}}
    with pytest.raises(NotImplementedError, match="material"):
        _ = PolicyEnvConfig(data).contact_materials


def test_joint_alias_does_not_shadow_an_existing_joint_and_null_reset_is_zero() -> None:
    """Literal names remain distinct; nullable reset fields have the same public defaults."""
    data = _make_config()
    robot = data["scene"]["robot"]
    robot["init_state"].update(joint_pos=None, joint_vel=None)
    robot["actuators"] = {
        "original": {"joint_names_expr": ["torso"], "stiffness": 10.0},
        "other": {"joint_names_expr": ["torso_1"], "stiffness": 20.0},
    }
    config = PolicyEnvConfig(data)
    assert config.joint_properties(["torso", "torso_1"]).stiffness == (10.0, 20.0)
    assert config.scene_entity_initial_state("robot").joint_position_patterns == {".*": 0.0}
    assert config.scene_entity_joint_default_state("robot", ["torso", "torso_1"]) == ((0.0, 0.0), (0.0, 0.0))


def test_unconfigured_root_pose_defaults_to_xyzw_identity() -> None:
    """The default orientation uses the native XYZW order."""
    initial = PolicyEnvConfig({"scene": {"robot": {}}}).scene_entity_initial_state("robot")
    assert initial.position == (0.0, 0.0, 0.0)
    assert initial.orientation == (0.0, 0.0, 0.0, 1.0)


@pytest.mark.parametrize("velocities", [{}, {"lin_vel": [1, 2, 3], "ang_vel": [0.1, 0.2, 0.3]}])
def test_root_velocity_view_does_not_interpret_the_root_pose(velocities: dict) -> None:
    config = PolicyEnvConfig({"scene": {"object": {"init_state": {"rot": [1, 0, 0, 0], **velocities}}}})
    linear, angular = config.scene_entity_root_velocities("object")
    assert linear == tuple(velocities.get("lin_vel", (0.0, 0.0, 0.0)))
    assert angular == tuple(velocities.get("ang_vel", (0.0, 0.0, 0.0)))
    with pytest.raises(ValueError, match="Unknown quaternion export convention"):
        config.scene_entity_initial_state("object")


@pytest.mark.parametrize(
    "method,args",
    [
        ("scene_entity_root_velocities", ()),
        ("scene_entity_joint_properties", (["joint"],)),
    ],
)
@pytest.mark.parametrize(
    "scene,entity_name",
    [
        (None, "robot"),
        ({}, "robot"),
        ({"robot": None}, "robot"),
        ({"robot": []}, "robot"),
        ({"robot": False}, "robot"),
        ({"robot": {}}, "robto"),
    ],
)
def test_named_entity_views_reject_missing_or_invalid_entities(
    method: str, args: tuple, scene: object, entity_name: str
) -> None:
    config = PolicyEnvConfig({"scene": scene}, source_path="task_env.yaml")
    with pytest.raises(ValueError, match=rf"task_env\.yaml.*scene\.{entity_name}"):
        getattr(config, method)(entity_name, *args)


@pytest.mark.parametrize(
    "view", ["initial_root_pose", "spawn", "scene_entity_initial_state", "scene_entity_joint_default_state"]
)
@pytest.mark.parametrize("scene", [[], False, {"robot": []}, {"robot": False}])
def test_optional_scene_views_reject_malformed_entities(view: str, scene: object) -> None:
    configuration = PolicyEnvConfig({"scene": scene}, source_path="task_env.yaml")
    with pytest.raises(ValueError, match=r"task_env\.yaml.*scene\.robot"):
        result = getattr(configuration, view)
        if view == "scene_entity_initial_state":
            result("robot")
        elif view == "scene_entity_joint_default_state":
            result("robot", ["joint"])


@pytest.mark.parametrize("init_state", [[], [1], "", False, 0])
@pytest.mark.parametrize(
    "method,args",
    [
        ("scene_entity_initial_state", ()),
        ("scene_entity_root_pose", ()),
        ("scene_entity_root_velocities", ()),
        ("scene_entity_joint_default_state", (["joint"],)),
        ("scene_entity_joint_properties", (["joint"],)),
    ],
)
def test_initial_state_views_reject_non_mapping_blocks(init_state: object, method: str, args: tuple) -> None:
    robot = {"init_state": init_state, "actuators": {"drive": {"joint_names_expr": ["joint"]}}}
    config = PolicyEnvConfig({"scene": {"robot": robot}}, source_path="task_env.yaml")
    message = r"task_env\.yaml.*scene\.robot\.init_state.*mapping"
    with pytest.raises(ValueError, match=message):
        getattr(config, method)("robot", *args)
    if method == "scene_entity_joint_properties":
        with pytest.raises(ValueError, match=message):
            config.joint_properties(["joint"])
    if method == "scene_entity_root_pose":
        with pytest.raises(ValueError, match=r"scene\.robot\.init_state"):
            _ = config.initial_root_pose


@pytest.mark.parametrize("data", [{}, {"scene": None}, {"scene": {"another_entity": {}}}, {"scene": {"robot": None}}])
def test_legacy_optional_scene_views_default_missing_entities(data: dict) -> None:
    configuration = PolicyEnvConfig(data)
    assert configuration.spawn.usd_path is None
    assert not configuration.spawn.articulation_props
    assert not configuration.spawn.rigid_body_props
    assert not configuration.spawn.joint_drive_props
    assert configuration.initial_root_pose == (None, None)
    assert configuration.scene_entity_root_pose("robot") == (None, None)
    state = configuration.scene_entity_initial_state("robot")
    assert state.position == (0.0, 0.0, 0.0)
    assert state.orientation == (0.0, 0.0, 0.0, 1.0)
    assert state.linear_velocity == state.angular_velocity == (0.0, 0.0, 0.0)
    assert configuration.scene_entity_joint_default_state("robot", ["hinge"]) == ((0.0,), (0.0,))


def test_existing_empty_entity_keeps_unconfigured_state_defaults() -> None:
    config = PolicyEnvConfig({"scene": {"robot": {}}})
    assert config.scene_entity_root_pose("robot") == config.initial_root_pose == (None, None)
    assert config.spawn.usd_path is None
    assert dict(config.spawn.articulation_props) == {}
    assert dict(config.spawn.rigid_body_props) == {}
    assert dict(config.spawn.joint_drive_props) == {}
    assert config.scene_entity_joint_default_state("robot", ["joint"]) == ((0.0,), (0.0,))
    state = config.scene_entity_initial_state("robot")
    assert state.position == (0.0, 0.0, 0.0)
    assert state.linear_velocity == state.angular_velocity == (0.0, 0.0, 0.0)


def test_scene_entity_joint_properties_resolve_the_named_entity() -> None:
    """A task articulation resolves its own actuators, defaults, and diagnostics."""
    data = _make_config()
    data["scene"]["cabinet"]["actuators"] = {
        "drawer": {
            "class_type": "ImplicitActuator",
            "joint_names_expr": ["drawer_joint"],
            "stiffness": 5.0,
            "damping": 0.5,
        }
    }
    config = PolicyEnvConfig(data, source_path="task_env.yaml")
    properties = config.scene_entity_joint_properties("cabinet", ["drawer_joint"])
    assert (properties.stiffness, properties.damping, properties.default_positions) == ((5.0,), (0.5,), (0.1,))
    # The robot's view is unchanged by resolving another entity.
    assert config.joint_properties(_JOINT_NAMES).joint_names == tuple(_JOINT_NAMES)
    with pytest.raises(ValueError, match=r"task_env\.yaml.*'lid'.*scene\.cabinet\.actuators"):
        config.scene_entity_joint_properties("cabinet", ["lid"])
    with pytest.raises(ValueError, match=r"task_env\.yaml.*scene\.door"):
        config.scene_entity_joint_properties("door", ["hinge"])
    with pytest.raises(ValueError, match=r"scene\.robot"):
        PolicyEnvConfig({}).scene_entity_joint_properties("robot", ["joint"])


@pytest.mark.parametrize("dialect", ["physics", "newton_cfg"])
def test_newton_metadata_is_an_owned_snapshot(dialect: str) -> None:
    """Keep setup metadata independent of both caller mutations and returned mappings.

    Args:
        dialect: Current or legacy Newton export layout.
    """
    data = {"sim": {dialect: {"solver_cfg": {"njmax": 50}}}}
    config = PolicyEnvConfig(data)
    data["sim"][dialect]["solver_cfg"]["njmax"] = 99
    result = config.newton_physics
    assert result["solver_cfg"]["njmax"] == 50
    result["solver_cfg"]["njmax"] = 100
    assert config.newton_physics["solver_cfg"]["njmax"] == 50


@pytest.mark.parametrize("friction", [None, 0.0, 1e-5, {"joint_a": 0.1, "joint_b": 0.2}])
def test_implicit_joint_friction_is_resolved_in_dof_order(friction: object) -> None:
    """Retain exported Newton dry-friction loss without confusing it with contact friction.

    Args:
        friction: Absent, scalar, or joint-pattern friction metadata.
    """
    data = _make_config()
    data["scene"]["robot"]["actuators"]["legs"]["friction"] = friction
    properties = PolicyEnvConfig(data).joint_properties(("joint_b", "joint_a"), include_friction=True)
    expected = (0.2, 0.1) if isinstance(friction, dict) else (friction, friction)
    assert properties.friction == expected


@pytest.mark.parametrize("friction", [-0.1, float("inf"), float("nan"), {"joint_a": 0.1}])
def test_implicit_joint_friction_rejects_invalid_or_incomplete_values(friction: object) -> None:
    """An explicitly supplied friction map must cover its actuator group unambiguously.

    Args:
        friction: Invalid scalar or incomplete owning-group mapping.
    """
    data = _make_config()
    data["scene"]["robot"]["actuators"]["legs"]["friction"] = friction
    with pytest.raises(ValueError, match="friction"):
        PolicyEnvConfig(data).joint_properties(("joint_a", "joint_b"), include_friction=True)


@pytest.mark.parametrize("dialect", ["physx", "physics", "newton_cfg"])
@pytest.mark.parametrize("friction", [-0.1, float("nan"), {"joint_a": 0.1}, {".*": 0.1, "joint_a": 0.2}])
def test_unrequested_joint_friction_preserves_existing_export_acceptance(dialect: str, friction: object) -> None:
    """Unused backend-specific friction must not tighten generic drive parsing.

    Args:
        dialect: Exported simulation layout.
        friction: Metadata that is invalid or partial for Newton dry-friction loss.
    """
    data = _make_config()
    data["sim"] = {"dt": 0.005, dialect: {}}
    data["scene"]["robot"]["actuators"]["legs"]["friction"] = friction
    properties = PolicyEnvConfig(data).joint_properties(_JOINT_NAMES)
    assert properties.friction == (None, None)
    assert properties.stiffness == (60.0, 40.0)


@pytest.mark.parametrize("layout", ["physics", "newton_cfg"])
def test_newton_export_layout_is_explicit_and_independent_of_solver_keys(layout: str) -> None:
    """Only the selected top-level layout identifies the legacy serialization.

    Args:
        layout: Current or legacy Newton simulation block.
    """
    config = PolicyEnvConfig({"sim": {layout: {"solver_cfg": {"njmax": 50}}}})
    assert config.is_legacy_newton_export is (layout == "newton_cfg")
    for current in ({}, None):
        both = PolicyEnvConfig({"sim": {"physics": current, "newton_cfg": {"solver_cfg": {"njmax": 50}}}})
        assert not both.is_legacy_newton_export
        assert both.newton_physics == {}
