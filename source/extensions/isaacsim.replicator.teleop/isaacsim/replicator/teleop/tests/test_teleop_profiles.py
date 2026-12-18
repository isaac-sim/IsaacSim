# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Tests for unified teleop profile I/O."""

from __future__ import annotations

import copy
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import omni.kit.test
import yaml
from isaacsim.replicator.teleop import (
    BUILTIN_GRASP_CONFIG_SCHEME,
    BimanualControllerProfile,
    ControllerSideProfile,
    GraspControllerProfile,
    GraspSideProfile,
    LocomotionProfile,
    MarkersManager,
    ProfileLoadReport,
    TeleopProfile,
    TeleopSettingsProfile,
    VisualCueSideProfile,
    VisualCuesProfile,
    get_builtin_grasp_configs,
    get_builtin_teleop_profiles_dir,
    get_last_teleop_profile_path,
    load_grasp_config,
    load_teleop_profile,
    load_teleop_profile_report,
    normalize_grasp_config_path,
    prepare_teleop_profile,
    save_teleop_profile,
    scan_teleop_profiles,
    validate_teleop_profile,
)


class TestTeleopProfiles(omni.kit.test.AsyncTestCase):
    """Verify teleop profiles round-trip through YAML."""

    async def test_builtin_profiles_show_cues_only_on_used_motion_sides(self) -> None:
        """Tutorial presets show measured tool frames without unused input-hand cues."""
        for name, path in scan_teleop_profiles(get_builtin_teleop_profiles_dir()):
            with self.subTest(profile=name):
                profile, errors = load_teleop_profile(path)
                self.assertFalse(errors)
                assert profile is not None
                for side in ("left", "right"):
                    cue = getattr(profile.visual_cues, side)
                    active = getattr(profile.floating, side).enabled or getattr(profile.ik, side).enabled
                    self.assertEqual(cue.enabled, active)
                    if active:
                        self.assertTrue(cue.prim_path.startswith("/World/"))
                        if "dex3_1_r" in cue.prim_path:
                            self.assertTrue(cue.prim_path.endswith("/right_hand_palm_link"))
                        else:
                            self.assertIn(cue.prim_path.rsplit("/", 1)[-1], ("Tcp", "link_tcp"))
                    else:
                        self.assertEqual(cue.prim_path, "")

    async def test_curated_scene_profiles_load_with_finite_offsets(self) -> None:
        """Curated scenes load cleanly and carry finite target rotation offsets."""
        profiles = dict(scan_teleop_profiles(get_builtin_teleop_profiles_dir()))
        for name in ("xarm", "robotiq_2f85", "hand_e"):
            profile, errors = load_teleop_profile(profiles[f"floating_{name}"])
            self.assertEqual(errors, [])
            self.assertTrue(profile.floating.right.enabled)
            self.assertTrue(profile.grasp.right.enabled)
            self.assertTrue(profile.locomotion.enabled)
            self.assertEqual(profile.locomotion.settings["prim_path"], MarkersManager.ORIGIN_PATH)
            self.assertTrue(profile.floating.right.settings["prim_path"].startswith(f"/World/teleop_{name}/"))
            self.assertTrue(profile.grasp.right.prim_path.startswith(f"/World/teleop_{name}/"))
            for axis in "xyz":
                self.assertTrue(math.isfinite(profile.floating.right.settings[f"target_rot_{axis}_deg"]))
            grasp, errors = load_grasp_config(profile.grasp.right.config_path)
            self.assertEqual(errors, [])
            self.assertIsNotNone(grasp)
            if name == "hand_e":
                self.assertEqual(profile.floating.right.settings["target_rot_x_deg"], -90)

    async def test_autosave_path_is_outside_builtin_profiles(self) -> None:
        """Autosave state must never overwrite an installed built-in profile."""
        autosave = os.path.realpath(get_last_teleop_profile_path())
        builtin = os.path.realpath(get_builtin_teleop_profiles_dir())
        self.assertTrue(autosave.endswith(os.path.join("IsaacSim", "teleop", "last_profile.yaml")))
        self.assertNotEqual(os.path.commonpath([autosave, builtin]), builtin)

    async def test_teleop_profile_round_trip(self) -> None:
        """Verify a fully populated TeleopProfile round-trips through YAML."""
        profile = TeleopProfile(
            session=TeleopSettingsProfile(
                coordinate_system="raw",
                tracking_space_enabled=True,
                tracking_space_path="/World/TeleopSpace",
                marker_scale=0.08,
                marker_axes_visible=False,
                controller_meshes_visible=True,
                anchor_x=1.0,
                anchor_y=2.0,
                anchor_z=3.0,
                anchor_rotation_mode="follow_prim_smoothed",
                anchor_smoothing=0.75,
                anchor_fixed_height=False,
            ),
            floating=BimanualControllerProfile(
                left=ControllerSideProfile(
                    enabled=True,
                    settings={
                        "prim_path": "/World/FloatingLeft",
                        "pos_kp": 12.0,
                        "target_rot_z_deg": 90,
                    },
                ),
                right=ControllerSideProfile(
                    enabled=False,
                    settings={"prim_path": "/World/FloatingRight"},
                ),
            ),
            ik=BimanualControllerProfile(
                left=ControllerSideProfile(
                    enabled=True,
                    settings={
                        "robot_path": "/World/RobotLeft",
                        "ee_link": "tool0",
                        "solver": "position-based",
                        "method": "singular-value-decomposition",
                    },
                ),
                right=ControllerSideProfile(),
            ),
            grasp=GraspControllerProfile(
                left=GraspSideProfile(
                    enabled=True,
                    prim_path="/World/HandLeft",
                    config_path="builtin://xarm_grasp",
                ),
                right=GraspSideProfile(
                    enabled=True,
                    prim_path="/World/HandRight",
                    config_path="builtin://dex3_grasp",
                    drive_mode="retargeted",
                    retargeter_kind="trihand",
                    joint_aliases={"index_proximal": "right_hand_index_0_joint"},
                ),
            ),
            locomotion=LocomotionProfile(
                enabled=True,
                settings={
                    "prim_path": "/World/Base",
                    "linear_speed": 0.6,
                    "angular_speed": 1.2,
                },
            ),
            visual_cues=VisualCuesProfile(
                reference_z=0.05,
                opacity=0.5,
                size=0.03,
                left=VisualCueSideProfile(enabled=True, prim_path=""),
                right=VisualCueSideProfile(enabled=False, prim_path="/World/ToolTip"),
            ),
        )

        with TemporaryDirectory() as tmp_dir:
            profile_path = f"{tmp_dir}/teleop_profile.yaml"
            ok, message = save_teleop_profile(profile_path, profile)
            self.assertTrue(ok, message)

            loaded, errors = load_teleop_profile(profile_path)
            self.assertIsNotNone(loaded)
            self.assertEqual(errors, [])
            assert loaded is not None

            self.assertEqual(loaded.session.coordinate_system, "raw")
            self.assertEqual(loaded.session.tracking_space_path, "/World/TeleopSpace")
            self.assertAlmostEqual(loaded.session.marker_scale, 0.08)
            self.assertFalse(loaded.session.marker_axes_visible)
            self.assertTrue(loaded.session.controller_meshes_visible)
            self.assertTrue(loaded.floating.left.enabled)
            self.assertEqual(loaded.floating.left.settings["prim_path"], "/World/FloatingLeft")
            self.assertEqual(loaded.ik.left.settings["ee_link"], "tool0")
            self.assertTrue(loaded.grasp.left.enabled)
            self.assertEqual(loaded.grasp.left.prim_path, "/World/HandLeft")
            self.assertEqual(loaded.grasp.left.config_path, "builtin://xarm_grasp")
            self.assertEqual(loaded.grasp.right.drive_mode, "retargeted")
            self.assertEqual(loaded.grasp.right.retargeter_kind, "trihand")
            self.assertEqual(
                loaded.grasp.right.joint_aliases,
                {"index_proximal": "right_hand_index_0_joint"},
            )
            self.assertEqual(loaded.locomotion.settings["prim_path"], "/World/Base")
            self.assertAlmostEqual(loaded.visual_cues.reference_z, 0.05)
            self.assertAlmostEqual(loaded.visual_cues.opacity, 0.5)
            self.assertTrue(loaded.visual_cues.left.enabled)
            self.assertEqual(loaded.visual_cues.right.prim_path, "/World/ToolTip")

    async def test_extra_keys_are_ignored(self) -> None:
        """Files with unknown keys (e.g. from a newer schema) load without error."""
        data = {
            "future_field": True,
            "session": {"coordinate_system": "raw", "unknown_knob": 42},
            "floating": {"left": {"enabled": True, "settings": {"prim_path": "/A"}}},
        }
        with TemporaryDirectory() as tmp_dir:
            path = os.path.join(tmp_dir, "extra.yaml")
            with open(path, "w") as f:
                yaml.dump({"schema_version": 2, **data} if isinstance(data, dict) else data, f)

            loaded, errors = load_teleop_profile(path)
            self.assertEqual(errors, [])
            self.assertIsNotNone(loaded)
            assert loaded is not None
            self.assertEqual(loaded.session.coordinate_system, "raw")
            self.assertTrue(loaded.floating.left.enabled)
            self.assertFalse(loaded.locomotion.enabled)

    async def test_missing_keys_use_defaults(self) -> None:
        """A minimal YAML file still produces a fully populated profile."""
        data = {"locomotion": {"enabled": True}}
        with TemporaryDirectory() as tmp_dir:
            path = os.path.join(tmp_dir, "minimal.yaml")
            with open(path, "w") as f:
                yaml.dump({"schema_version": 2, **data} if isinstance(data, dict) else data, f)

            loaded, errors = load_teleop_profile(path)
            self.assertEqual(errors, [])
            self.assertIsNotNone(loaded)
            assert loaded is not None
            self.assertTrue(loaded.locomotion.enabled)
            self.assertFalse(loaded.floating.left.enabled)
            self.assertEqual(loaded.session.anchor_x, 0.0)
            self.assertTrue(loaded.session.marker_axes_visible)
            self.assertTrue(loaded.session.controller_meshes_visible)

    async def test_load_non_mapping_reports_error(self) -> None:
        """A syntactically valid YAML file still has to contain a mapping."""
        with TemporaryDirectory() as tmp_dir:
            path = os.path.join(tmp_dir, "not_a_profile.yaml")
            with open(path, "w") as f:
                yaml.dump(["not", "a", "mapping"], f)

            loaded, errors = load_teleop_profile(path)
            self.assertIsNone(loaded)
            self.assertEqual(len(errors), 1)
            self.assertIn("Expected a YAML mapping", errors[0])

    async def test_invalid_nested_settings_report_each_field(self) -> None:
        """A malformed controller block cannot silently become an enabled default."""
        data = {
            "floating": {"left": {"enabled": True, "settings": None}},
            "ik": {"right": {"enabled": True, "settings": ["not", "a", "mapping"]}},
            "locomotion": {"enabled": True, "settings": "bad"},
        }
        with TemporaryDirectory() as tmp_dir:
            path = os.path.join(tmp_dir, "malformed_nested.yaml")
            with open(path, "w") as f:
                yaml.dump({"schema_version": 2, **data} if isinstance(data, dict) else data, f)

            loaded, errors = load_teleop_profile(path)
            self.assertIsNone(loaded)
            self.assertEqual(len(errors), 3)
            for field in ("floating.left.settings", "ik.right.settings", "locomotion.settings"):
                self.assertTrue(any(field in error for error in errors), errors)

    async def test_scan_profiles_lists_yaml_and_yml_files(self) -> None:
        """Profile discovery ignores unrelated files while accepting both YAML suffixes."""
        with TemporaryDirectory() as tmp_dir:
            yaml_path = os.path.join(tmp_dir, "alpha.yaml")
            yml_path = os.path.join(tmp_dir, "beta.yml")
            txt_path = os.path.join(tmp_dir, "ignored.txt")
            for path in (yaml_path, yml_path, txt_path):
                with open(path, "w") as f:
                    f.write("session: {}\n")

            found = scan_teleop_profiles(tmp_dir)

            self.assertEqual({name for name, _path in found}, {"alpha", "beta"})
            self.assertEqual({os.path.basename(path) for _name, path in found}, {"alpha.yaml", "beta.yml"})

    async def test_builtin_retargeted_floating_profile(self) -> None:
        """The selectable floating Dex3 profile enables TriHand aliases."""
        profiles = dict(scan_teleop_profiles(get_builtin_teleop_profiles_dir()))
        self.assertIn("floating_xarm_dex3_retargeted", profiles)

        loaded, errors = load_teleop_profile(profiles["floating_xarm_dex3_retargeted"])
        self.assertEqual(errors, [])
        self.assertIsNotNone(loaded)
        assert loaded is not None

        self.assertEqual(loaded.grasp.left.drive_mode, "trigger")
        self.assertEqual(loaded.grasp.right.drive_mode, "retargeted")
        self.assertEqual(loaded.grasp.right.retargeter_kind, "trihand")
        self.assertEqual(
            loaded.grasp.right.joint_aliases,
            {
                "thumb_rotation": "right_hand_thumb_0_joint",
                "thumb_proximal": "right_hand_thumb_1_joint",
                "thumb_distal": "right_hand_thumb_2_joint",
                "index_proximal": "right_hand_index_0_joint",
                "index_distal": "right_hand_index_1_joint",
                "middle_proximal": "right_hand_middle_0_joint",
                "middle_distal": "right_hand_middle_1_joint",
            },
        )

    async def test_builtin_grasp_config_paths_are_portable(self) -> None:
        """Built-in grasp configs should round-trip through a stable symbolic URI."""
        builtin_configs = dict(get_builtin_grasp_configs())
        self.assertIn("xarm_grasp", builtin_configs)
        builtin_uri = builtin_configs["xarm_grasp"]
        self.assertEqual(builtin_uri, "builtin://xarm_grasp")
        self.assertTrue(builtin_uri.startswith(BUILTIN_GRASP_CONFIG_SCHEME))

        normalized = normalize_grasp_config_path("/tmp/ext/data/grasp_configs/xarm_grasp.yaml")
        self.assertEqual(normalized, builtin_uri)

        config, errors = load_grasp_config(builtin_uri)
        self.assertEqual(errors, [])
        self.assertIsNotNone(config)
        assert config is not None
        self.assertEqual(config.name, "xarm_grasp")


class TestProfileValidation(omni.kit.test.AsyncTestCase):
    """Validate strict schema 2, diagnostics, and preservation of saved data."""

    def _load_mapping(self, data: dict) -> ProfileLoadReport:
        """Read a temporary YAML mapping through the public report API."""
        with TemporaryDirectory() as directory:
            path = Path(directory) / "profile.yaml"
            path.write_text(yaml.safe_dump(data))
            return load_teleop_profile_report(str(path))

    def test_preparation_is_independent_and_keeps_physical_units(self) -> None:
        """Validation and canonical enum strings cannot alter physical settings."""
        source = TeleopProfile()
        source.grasp.left.drive_mode = " Trigger "
        source.grasp.left.retargeter_kind = " NONE "
        source.ik.left.settings = {"target_smoothing_time": 0.12, "max_joint_speed": 0.7, "pink_response_rate": 40.0}
        source.locomotion.settings = {"drive_mode": "auto", "linear_speed": 0.2, "angular_speed": 0.5}
        before = copy.deepcopy(source.to_dict())
        prepared = prepare_teleop_profile(source)
        self.assertEqual(source.to_dict(), before)
        self.assertEqual(prepared.grasp.left.drive_mode, "trigger")
        self.assertEqual(prepared.grasp.left.retargeter_kind, "")
        self.assertEqual(prepared.ik.left.settings, source.ik.left.settings)
        self.assertEqual(prepared.locomotion.settings, source.locomotion.settings)
        self.assertEqual(prepare_teleop_profile(prepared).to_dict(), prepared.to_dict())

    def test_removed_fields_block_loading_and_name_replacements(self) -> None:
        """Even a schema 2 stamp or a simultaneous new value cannot hide an obsolete key."""
        from isaacsim.replicator.teleop._definitions import REMOVED_TIMING_SETTINGS

        for key, guidance in REMOVED_TIMING_SETTINGS.items():
            with self.subTest(key=key):
                section = "locomotion" if key in ("linear_step", "angular_step") else "ik"
                settings = {key: 0.0, "max_joint_speed": 0.7}
                data = {
                    section: {"settings": settings} if section == "locomotion" else {"left": {"settings": settings}}
                }
                report = self._load_mapping({"schema_version": 2, **data})
                self.assertIsNone(report.profile)
                deprecated = [issue for issue in report.issues if issue.code == "deprecated_setting"]
                self.assertEqual(len(deprecated), 1)
                self.assertTrue(deprecated[0].path.endswith("." + key))
                self.assertEqual(deprecated[0].message, guidance)

    def test_unversioned_old_and_future_versions_require_manual_update(self) -> None:
        """Only an explicit schema 2 file loads; no historical timestep is inferred."""
        for version in (None, 1, 3):
            data = {} if version is None else {"schema_version": version}
            report = self._load_mapping(data)
            self.assertIsNone(report.profile)
            self.assertTrue(any(issue.path == "schema_version" for issue in report.issues))
        report = self._load_mapping({"schema_version": 2})
        self.assertEqual(report.issues, [])
        self.assertEqual(report.profile.schema_version, 2)

    def test_invalid_fields_have_structured_paths_and_codes(self) -> None:
        """Invalid booleans, enums, shapes, rates, and versions fail before use."""
        cases = (
            ({"schema_version": 99}, "schema_version", "unsupported_version"),
            ({"schema_version": True}, "schema_version", "invalid_type"),
            ({"session": {"marker_axes_visible": "false"}}, "session.marker_axes_visible", "invalid_type"),
            ({"session": {"anchor_x": float("nan")}}, "session.anchor_x", "nonfinite_value"),
            ({"session": {"coordinate_system": "typo"}}, "session.coordinate_system", "invalid_choice"),
            ({"ik": {"left": {"settings": {"gain": -1}}}}, "ik.left.settings.gain", "out_of_range"),
            (
                {"ik": {"left": {"settings": {"max_joint_speed": True}}}},
                "ik.left.settings.max_joint_speed",
                "invalid_type",
            ),
            ({"ik": {"left": {"settings": {"solver": "typo"}}}}, "ik.left.settings.solver", "invalid_choice"),
            (
                {"locomotion": {"settings": {"prim_path": "relative/path"}}},
                "locomotion.settings.prim_path",
                "invalid_path",
            ),
            ({"grasp": {"left": {"joint_aliases": {"finger": 3}}}}, "grasp.left.joint_aliases.finger", "invalid_type"),
            (
                {"stage": {"left": {"arm": "ur3e", "spawn_position": [0, float("inf"), 0]}}},
                "stage.left.spawn_position[1]",
                "nonfinite_value",
            ),
            ({"grasp": {"left": {"retargeter_kind": "typo"}}}, "grasp.left.retargeter_kind", "invalid_choice"),
            ({"session": None}, "session", "invalid_type"),
        )
        for data, path, code in cases:
            with self.subTest(data=data):
                report = self._load_mapping({"schema_version": 2, **data})
                self.assertIsNone(report.profile)
                self.assertIn((path, code), {(issue.path, issue.code) for issue in report.issues})

    def test_unknown_fields_warn_and_custom_controller_settings_survive(self) -> None:
        """Compatibility warnings remain visible without discarding extension settings."""
        report = self._load_mapping(
            {
                "schema_version": 2,
                "future_field": True,
                "session": {"unknown_knob": 42},
                "ik": {"left": {"settings": {"custom_solver_setting": 3}}},
            }
        )
        self.assertIsNotNone(report.profile)
        self.assertEqual({issue.path for issue in report.issues}, {"future_field", "session.unknown_knob"})
        self.assertTrue(all(issue.code == "unknown_field" and issue.severity == "warning" for issue in report.issues))
        self.assertEqual(report.profile.ik.left.settings["custom_solver_setting"], 3)

    def test_scripted_invalid_profile_is_rejected_before_application(self) -> None:
        """Script-created dataclasses receive the same structural checks as files."""
        profile = TeleopProfile()
        profile.session = None
        issues = validate_teleop_profile(profile)
        self.assertEqual([(issue.path, issue.code) for issue in issues], [("session", "invalid_type")])

    def test_invalid_save_and_failed_replace_preserve_existing_file(self) -> None:
        """Validation and write failures cannot truncate a previously usable profile."""
        with TemporaryDirectory() as directory:
            path = Path(directory) / "profile.yaml"
            original = "schema_version: 2\nsession: {coordinate_system: raw}\n"
            path.write_text(original)
            invalid = TeleopProfile()
            invalid.session.anchor_x = float("nan")
            ok, message = save_teleop_profile(str(path), invalid)
            self.assertFalse(ok)
            self.assertIn("session.anchor_x", message)
            self.assertEqual(path.read_text(), original)
            with patch("os.replace", side_effect=OSError("Write failed")):
                ok, message = save_teleop_profile(str(path), TeleopProfile())
            self.assertFalse(ok)
            self.assertIn("Write failed", message)
            self.assertEqual(path.read_text(), original)
            self.assertEqual(list(Path(directory).iterdir()), [path])
            ok, message = save_teleop_profile(str(path), TeleopProfile())
            self.assertTrue(ok, message)
            self.assertEqual(yaml.safe_load(path.read_text())["schema_version"], 2)
