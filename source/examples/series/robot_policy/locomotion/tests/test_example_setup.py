# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check H1 example assets, rollout options, model weights, and scene setup."""

from __future__ import annotations

import copy
import hashlib
import io
import json
import os
import re
import tempfile
import unittest
import urllib.error
import urllib.request
from contextlib import chdir, closing
from pathlib import Path
from unittest.mock import Mock, patch

import main as example
from isaacsim.client.prims.physics import Articulation
from main import cpu_physics_tensors

_ASSETS = example._ASSETS


class TestLocalDeployment(unittest.TestCase):
    """Keep policy inputs local and let the native loader resolve the robot."""

    def test_policy_and_metadata_are_bundled(self) -> None:
        assets = Path(__file__).resolve().parents[1] / "assets"
        for name in (
            "physx_env.yaml",
            "h1_physx_IO_descriptors.yaml",
            "policy.onnx",
        ):
            with self.subTest(name=name):
                self.assertTrue((assets / name).is_file(), name)
        self.assertFalse(any(path.suffix in {".usd", ".usda", ".usdc", ".usdz"} for path in assets.iterdir()))

    def test_main_uses_bundled_inputs_independently_of_working_directory_and_asset_root(self) -> None:
        assets = Path(__file__).resolve().parents[1] / "assets"

        class InputsRead(Exception):
            pass

        def read_configuration(path: str) -> None:
            self.assertEqual(Path(path), assets / "physx_env.yaml")
            self.assertTrue(Path(path).is_file())
            raise InputsRead

        with (
            tempfile.TemporaryDirectory() as directory,
            patch.dict(os.environ, {"ISAACSIM_ASSET_ROOT": str(Path(directory) / "missing")}),
            chdir(directory),
            patch.object(urllib.request, "urlopen", side_effect=AssertionError("Deployment must not download files")),
            patch.object(example.PolicyEnvConfig, "from_file", side_effect=read_configuration),
            patch.object(example.PolicyArtifact, "from_files", wraps=example.PolicyArtifact.from_files) as artifact,
            self.assertRaises(InputsRead),
        ):
            example.main(["--headless", "--duration", "1"])
        self.assertEqual(
            tuple(Path(path) for path in artifact.call_args.args),
            tuple(assets / name for name in ("policy.onnx", "physx_env.yaml", "h1_physx_IO_descriptors.yaml")),
        )

    def test_main_references_the_robot_from_the_configured_root(self) -> None:
        class SceneReached(Exception):
            pass

        for root, prefix in (
            ("ovstorage://fixture/assets", "ovstorage://fixture/assets/"),
            ("/local asset mirror", "/local asset mirror/"),
            ("C://pack", "C://pack/"),
            ("/", "/"),
            ("C:/", "C:/"),
            (r"C:\asset mirror", "C:/asset mirror/"),
            (r"\\server\share\assets", "//server/share/assets/"),
            ("relative mirror", Path("relative mirror").absolute().as_posix() + "/"),
        ):

            def author_scene(context: object, robot_usd: str, configuration: object) -> None:
                self.assertEqual(robot_usd, prefix + "Isaac/IsaacLab/Robots/Unitree/H1/h1_minimal.usd")
                raise SceneReached

            with (
                self.subTest(root=root),
                patch.dict(os.environ, {"ISAACSIM_ASSET_ROOT": root}),
                patch.object(urllib.request, "urlopen", side_effect=AssertionError("Only the native loader reads USD")),
                patch.object(example, "_author_stage", side_effect=author_scene),
                self.assertRaises(SceneReached),
            ):
                example.main(["--headless", "--duration", "1"])

    def test_main_checks_model_bytes_against_the_provenance_digest(self) -> None:
        from_files = example.PolicyArtifact.from_files

        def read_model(*args: object, **kwargs: object):
            artifact = from_files(*args, **kwargs)
            artifact.read_model()
            return artifact

        with tempfile.TemporaryDirectory() as directory:
            assets = Path(directory)
            (assets / "provenance.json").write_bytes((_ASSETS / "provenance.json").read_bytes())
            (assets / "policy.onnx").write_bytes(b"replaced policy bytes")
            with (
                patch.object(example, "_ASSETS", assets),
                patch.object(example.PolicyArtifact, "from_files", side_effect=read_model),
                patch.object(example.PolicyEnvConfig, "from_file", side_effect=AssertionError("Unverified model")),
                self.assertRaisesRegex(ValueError, "SHA-256"),
            ):
                example.main(["--headless", "--duration", "1"])

    def test_main_requires_a_valid_provenance_digest(self) -> None:
        for digest in (None, "", "not-a-digest", "missing"):
            with self.subTest(digest=digest), tempfile.TemporaryDirectory() as directory:
                assets = Path(directory)
                provenance = json.loads((_ASSETS / "provenance.json").read_bytes())
                model = provenance["models"]["h1_physx"]
                if digest == "missing":
                    del model["model-sha256"]
                else:
                    model["model-sha256"] = digest
                (assets / "provenance.json").write_text(json.dumps(provenance), encoding="utf-8")
                with (
                    patch.object(example, "_ASSETS", assets),
                    patch.object(example.PolicyEnvConfig, "from_file", side_effect=AssertionError("Missing digest")),
                    self.assertRaises((ValueError, KeyError)),
                ):
                    example.main(["--headless", "--duration", "1"])


class TestBundledAssets(unittest.TestCase):
    """Check bundled model provenance and deployment metadata."""

    def test_setup_is_in_the_main_entry_point(self) -> None:
        self.assertEqual(Path(example.__file__).resolve(), Path(__file__).resolve().parents[1] / "main.py")

    def test_provenance_matches_the_shipped_model(self) -> None:
        provenance = json.loads((_ASSETS / "provenance.json").read_bytes())
        model = provenance["models"]["h1_physx"]
        self.assertEqual(model["model"], "policy.onnx")
        self.assertEqual(hashlib.sha256((_ASSETS / model["model"]).read_bytes()).hexdigest(), model["model-sha256"])

    def test_environment_edits_are_recorded_in_provenance(self) -> None:
        """The robot path is relative to the asset root, as the recorded edit of the export states."""
        from isaacsim.robot_motion.policy import PolicyEnvConfig

        model = json.loads((_ASSETS / "provenance.json").read_bytes())["models"]["h1_physx"]
        environment = model["environment"]
        self.assertEqual(environment["file"], "physx_env.yaml")
        self.assertEqual(model["descriptor"]["file"], "h1_physx_IO_descriptors.yaml")
        self.assertEqual(
            set(environment["changes"]),
            {
                "scene.robot.spawn.usd_path",
                "scene.terrain.visual_material.mdl_path",
                "scene.sky_light.spawn.texture_file",
            },
        )
        configuration = PolicyEnvConfig.from_file(str(_ASSETS / environment["file"]))
        self.assertEqual(configuration.spawn.usd_path, environment["changes"]["scene.robot.spawn.usd_path"])
        self.assertEqual(configuration.spawn.usd_path, "Isaac/IsaacLab/Robots/Unitree/H1/h1_minimal.usd")
        # The published export names the robot, a ground material, and a sky texture by absolute URL.
        for name in ("physx_env.yaml", "h1_physx_IO_descriptors.yaml"):
            for line in (_ASSETS / name).read_text(encoding="utf-8").splitlines():
                if not line.lstrip().startswith("#"):
                    self.assertNotIn("://", line, name)


class TestTorchExportSource(unittest.TestCase):
    """Read the rollout test's original TorchScript export from the configured asset root."""

    _SOURCE = "6.1/Isaac/Samples/Policies/h1/physx_policy.pt"
    _RELATIVE = "Isaac/Samples/Policies/h1/physx_policy.pt"

    @classmethod
    def setUpClass(cls) -> None:
        import test as rollout

        cls.rollout = rollout

    def _fetch(self, root: str, urlopen: Mock) -> bytes:
        with (
            tempfile.TemporaryDirectory() as directory,
            patch.dict(os.environ, {"ISAACSIM_ASSET_ROOT": root}),
            patch.object(self.rollout.urllib.request, "urlopen", urlopen),
            patch.object(self.rollout.time, "sleep"),
        ):
            target = Path(directory) / "policy.pt"
            self.rollout.fetch_torch_export(self._SOURCE, target)
            return target.read_bytes()

    def test_local_asset_root_is_read_without_network_access(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            export = Path(directory) / "asset pack" / self._RELATIVE
            export.parent.mkdir(parents=True)
            export.write_bytes(b"local export")
            urlopen = Mock(side_effect=AssertionError("A local asset root must not use the network"))
            self.assertEqual(self._fetch(str(export.parents[4]), urlopen), b"local export")

    def test_http_asset_root_is_retried_after_transient_failures(self) -> None:
        failures = [
            urllib.error.URLError("connection reset"),
            urllib.error.HTTPError("http://mirror", 503, "Service Unavailable", None, None),
        ]
        urlopen = Mock(side_effect=[*failures, io.BytesIO(b"mirrored export")])
        self.assertEqual(self._fetch("http://mirror/assets/", urlopen), b"mirrored export")
        self.assertEqual(
            [call.args[0] for call in urlopen.call_args_list], [f"http://mirror/assets/{self._RELATIVE}"] * 3
        )

    def test_root_readable_only_by_the_stage_loader_uses_the_pinned_public_copy(self) -> None:
        urlopen = Mock(return_value=io.BytesIO(b"public export"))
        self.assertEqual(self._fetch("ovstorage://fixture/assets", urlopen), b"public export")
        urlopen.assert_called_once()
        self.assertEqual(urlopen.call_args.args[0], f"{self.rollout._PUBLIC_ASSETS}/{self._SOURCE}")

    def test_missing_export_is_reported_with_its_location_and_not_retried(self) -> None:
        urlopen = Mock(side_effect=urllib.error.HTTPError("http://mirror", 404, "Not Found", None, None))
        with self.assertRaisesRegex(RuntimeError, re.escape(f"http://mirror/assets/{self._RELATIVE}")):
            self._fetch("http://mirror/assets", urlopen)
        urlopen.assert_called_once()
        with tempfile.TemporaryDirectory() as directory:
            # The message quotes the local path with the platform's separators.
            missing = repr(str(Path(directory, self._RELATIVE)))
            with self.assertRaisesRegex(RuntimeError, re.escape(missing)):
                self._fetch(directory, Mock(side_effect=AssertionError("A local asset root must not use the network")))


class TestCpuPhysicsTensors(unittest.TestCase):
    """Scope the CPU tensor declaration to the example's simulation."""

    def test_previous_tensor_device_ordinal_is_restored(self) -> None:
        """A process that declared a GPU ordinal gets it back after the example."""
        from isaacsim.physics_engines import physx

        original = physx.get_tensor_device_ordinal()
        self.addCleanup(physx.set_tensor_device_ordinal, original)
        physx.set_tensor_device_ordinal(0)
        with cpu_physics_tensors():
            self.assertEqual(physx.get_tensor_device_ordinal(), -1)
        self.assertEqual(physx.get_tensor_device_ordinal(), 0)

    def test_previous_readback_suppression_is_restored(self) -> None:
        """A process that selected DirectGPU gets that selection back after the example."""
        from isaacsim.physics_engines import physx

        original = physx.get_suppress_readback()
        self.addCleanup(physx.set_suppress_readback, original)
        physx.set_suppress_readback(True)
        with cpu_physics_tensors():
            self.assertFalse(physx.get_suppress_readback())
        self.assertTrue(physx.get_suppress_readback())


class TestDeploymentArguments(unittest.TestCase):
    """Expose only rollout and display options for the fixed CPU H1 deployment."""

    def setUp(self) -> None:
        import main

        self.example = main

    def test_rollout_arguments(self) -> None:
        args = self.example.parse_arguments(["--velocity", "0", "--duration", "2", "--headless"])
        self.assertEqual(vars(args), {"velocity": 0.0, "duration": 2.0, "headless": True})

    def test_backend_selection_is_not_part_of_the_example(self) -> None:
        for option, value in (
            ("--robot", "h1"),
            ("--engine", "newton"),
            ("--runtime", "torch"),
            ("--policy-device", "cuda:0"),
            ("--physics-device", "cuda:0"),
        ):
            with self.subTest(option=option), self.assertRaises(SystemExit):
                self.example.parse_arguments([option, value])

    def test_invalid_rollout_values_are_rejected(self) -> None:
        for arguments in (["--duration", "0"], ["--duration", "nan"], ["--velocity", "inf"]):
            with self.subTest(arguments=arguments), self.assertRaises(SystemExit):
                self.example.parse_arguments(arguments)


def _robot_scene(robot: str, extra: str = "") -> object:
    """Open an OVStage stage that references a robot at ``/World/Robot``, as the finalized example scene does.

    Args:
        robot: Robot USD location.
        extra: USDA prims to define under ``/World`` beside the robot.

    Returns:
        The USD context that owns the stage.
    """
    from isaacsim.context.usd import Backend, make_usd_context

    context = make_usd_context(Backend.OVSTAGE)
    try:
        context.create_from_string(
            '#usda 1.0\n(upAxis = "Z"; metersPerUnit = 1; kilogramsPerUnit = 1)\n\ndef Xform "World"\n{\n'
            f'    def "Robot" (\n        prepend references = @{robot}@\n    )\n    {{\n    }}\n'
            f"{extra}}}\n"
        )
    except BaseException:
        context.close()
        raise
    return context


def _value(context: object, path: str, name: str) -> object:
    """Read one attribute value of one prim.

    Args:
        context: USD context holding the prim.
        path: Prim path.
        name: Attribute name.

    Returns:
        The scalar value.
    """
    from isaacsim.client.prims import Prim

    return Prim(context, [path]).get_attribute_values(name).numpy().item()


class TestExampleScene(unittest.TestCase):
    """Check the flat-ground scene and its example-owned physics settings."""

    def setUp(self) -> None:
        from isaacsim.context.usd import Backend, make_usd_context
        from isaacsim.physics_engines import physx
        from isaacsim.robot_motion.policy import PolicyEnvConfig

        self.assertTrue(physx.activate())
        # Register schemas before constructing the fixture's USD stage.
        with closing(make_usd_context(Backend.OPENUSD)) as context:
            context.create()
        from pxr import Usd, UsdPhysics

        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name).resolve()
        self.asset = self.directory / "robot.usda"
        source = Usd.Stage.CreateInMemory()
        root = source.DefinePrim("/Robot", "Xform")
        source.SetDefaultPrim(root)
        UsdPhysics.ArticulationRootAPI.Apply(root)
        for name in ("Base", "Link"):
            UsdPhysics.RigidBodyAPI.Apply(source.DefinePrim(f"/Robot/{name}", "Xform"))
        joint = UsdPhysics.RevoluteJoint.Define(source, "/Robot/Joint")
        joint.CreateBody0Rel().SetTargets(["/Robot/Base"])
        joint.CreateBody1Rel().SetTargets(["/Robot/Link"])
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateStiffnessAttr(100)
        drive.CreateDampingAttr(20)
        source.GetRootLayer().Export(str(self.asset))
        self.configuration_data = {
            "sim": {
                "physx": {},
                "physics_material": {
                    "static_friction": 0.5,
                    "dynamic_friction": 0.5,
                    "restitution": 0,
                },
            },
            "scene": {
                "robot": {
                    "init_state": {"pos": [0, 0, 1], "rot": [1, 0, 0, 0]},
                    "actuators": {
                        "motor": {
                            "class_type": "ImplicitActuator",
                            "joint_names_expr": ["Joint"],
                            "stiffness": 10,
                            "damping": 1,
                        }
                    },
                }
            },
        }
        self.configuration = PolicyEnvConfig(self.configuration_data)

    def test_flat_ground_scene_has_cpu_physics_and_viewer(self) -> None:
        from isaacsim.context.usd import Backend, make_usd_context
        from main import CAMERA_PATH, PRODUCT_PATH
        from pxr import Usd, UsdUtils

        with closing(make_usd_context(Backend.OPENUSD)) as context:
            context.create()
            example._author_stage(context, str(self.asset), self.configuration)
            authored = UsdUtils.StageCache.Get().Find(Usd.StageCache.Id.FromLongInt(context.stage_id))
            for path in ("/World/Ground", "/World/Robot"):
                binding = authored.GetPrimAtPath(path).GetRelationship("material:binding:physics")
                self.assertEqual(binding.GetMetadata("bindMaterialAs"), "strongerThanDescendants")
            scene = authored.GetPrimAtPath("/World/PhysicsScene")
            self.assertIs(scene.GetAttribute("physxScene:enableGPUDynamics").Get(), False)
            self.assertEqual(scene.GetAttribute("physxScene:broadphaseType").Get(), "MBP")
            self.assertTrue(authored.GetPrimAtPath("/World/Ground"))
            self.assertTrue(authored.GetPrimAtPath(CAMERA_PATH))
            self.assertTrue(authored.GetPrimAtPath(PRODUCT_PATH))
            robot = authored.GetPrimAtPath("/World/Robot")
            references = robot.GetMetadata("references")
            self.assertEqual(
                [reference.assetPath for reference in references.GetAddedOrExplicitItems()],
                [str(self.asset)],
            )
            self.assertFalse(robot.GetAttribute("xformOp:translate").HasAuthoredValue())

    def test_incomplete_robot_asset_stops_before_renderer_or_simulation(self) -> None:
        """An absent robot or unresolved mesh reference is a startup error."""
        from pxr import Usd

        asset_root = self.directory / "mirror with spaces"
        robot_path = asset_root / "Isaac/IsaacLab/Robots/Unitree/H1/h1_minimal.usd"
        with (
            patch.dict(os.environ, {"ISAACSIM_ASSET_ROOT": str(asset_root)}),
            patch.object(example, "make_renderer", side_effect=AssertionError("Rendering must not start")),
            patch.object(example, "make_simulation", side_effect=AssertionError("Simulation must not start")),
        ):
            with self.assertRaisesRegex(RuntimeError, re.escape(robot_path.as_posix())):
                example.main(["--headless", "--duration", "0.02"])

            source = Usd.Stage.Open(str(self.asset))
            visual = source.DefinePrim("/Robot/Link/visuals", "Xform")
            visual.GetReferences().AddReference("./missing-meshes.usd")
            robot_path.parent.mkdir(parents=True)
            self.assertTrue(source.GetRootLayer().Export(str(robot_path)))
            with self.assertRaisesRegex(RuntimeError, re.escape(robot_path.as_posix())):
                example.main(["--headless", "--duration", "0.02"])

    def test_unresolvable_remote_root_names_the_robot_asset(self) -> None:
        """Report the robot URI before starting rendering or simulation."""
        root = "ovstorage://fixture/assets"
        robot_usd = f"{root}/Isaac/IsaacLab/Robots/Unitree/H1/h1_minimal.usd"
        with (
            patch.dict(os.environ, {"ISAACSIM_ASSET_ROOT": root}),
            patch.object(example, "make_renderer", side_effect=AssertionError("Rendering must not start")),
            patch.object(example, "make_simulation", side_effect=AssertionError("Simulation must not start")),
            self.assertRaisesRegex(RuntimeError, re.escape(robot_usd)),
        ):
            example.main(["--headless", "--duration", "0.02"])

    def test_geometry_validation_rejects_a_missing_foot_collision_mesh(self) -> None:
        """Visual meshes and another valid collider must not mask missing foot geometry."""
        from pxr import Usd, UsdGeom

        source = Usd.Stage.Open(str(self.asset))
        for path in (
            "/Robot/Base/visuals/mesh",
            "/Robot/Link/visuals/mesh",
            "/Robot/left_ankle_link/collisions/mesh",
            "/Robot/torso_link/collisions/mesh",
        ):
            mesh = UsdGeom.Mesh.Define(source, path)
            mesh.CreatePointsAttr([(0, 0, 0), (0, 1, 0), (1, 0, 0)])
            mesh.CreateFaceVertexCountsAttr([3])
            mesh.CreateFaceVertexIndicesAttr([0, 1, 2])
        source.GetRootLayer().Save()
        with closing(_robot_scene(self.asset.as_posix())) as scene:
            robot = Articulation(scene, "/World/Robot")
            with self.assertRaisesRegex(
                RuntimeError, r"required geometry: /World/Robot/right_ankle_link/collisions\.$"
            ):
                example._require_h1_geometry(scene, robot, self.asset.as_posix())

    def test_legacy_armature_fallback_distinguishes_authored_values_from_schema_defaults(self) -> None:
        """Adding modern tuning for another property cannot hide the old armature."""
        from pxr import Sdf, Usd

        for schema, attribute, unrelated in (
            ("NewtonJointAPI", "newton:armature", "newton:velocityLimit"),
            (
                "PhysxJointAxisAPI:angular",
                "physxJointAxis:angular:armature",
                "physxJointAxis:angular:staticFrictionEffort",
            ),
        ):
            for modern_armature in (None, 0.0, 0.5):
                with self.subTest(schema=schema, modern_armature=modern_armature):
                    source = Usd.Stage.Open(str(self.asset))
                    joint = source.GetPrimAtPath("/Robot/Joint")
                    joint.AddAppliedSchema("PhysxJointAPI")
                    joint.AddAppliedSchema(schema)
                    joint.CreateAttribute("physxJoint:armature", Sdf.ValueTypeNames.Float).Set(0.25)
                    joint.CreateAttribute(unrelated, Sdf.ValueTypeNames.Float).Set(2.0)
                    if modern_armature is not None:
                        joint.CreateAttribute(attribute, Sdf.ValueTypeNames.Float).Set(modern_armature)
                    source.GetRootLayer().Save()
                    with example._capture_authored_armatures(), closing(_robot_scene(self.asset.as_posix())) as scene:
                        robot = Articulation(scene, "/World/Robot")
                        expected = {"Joint": 0.25} if modern_armature is None else {}
                        self.assertEqual(example._legacy_armatures(scene, robot), expected)
                    joint.RemoveProperty(attribute)
                    joint.RemoveProperty(unrelated)
                    joint.RemoveAppliedSchema(schema)
                    source.GetRootLayer().Save()

    def test_full_scene_preparation_preserves_null_and_partial_spawn_overrides(self) -> None:
        from isaacsim.robot_motion.policy import PolicyEnvConfig
        from pxr import Sdf, Usd

        for authored_collision in (False, True):
            source = Usd.Stage.Open(str(self.asset))
            root = source.GetDefaultPrim()
            root.AddAppliedSchema("PhysxArticulationAPI")
            for name, kind, value in (
                ("enabledSelfCollisions", Sdf.ValueTypeNames.Bool, authored_collision),
                ("solverPositionIterationCount", Sdf.ValueTypeNames.Int, 32),
                ("solverVelocityIterationCount", Sdf.ValueTypeNames.Int, 7),
            ):
                root.CreateAttribute(f"physxArticulation:{name}", kind).Set(value)
            source.GetRootLayer().Save()
            for overrides, expected in (
                ({}, (authored_collision, 32, 7)),
                (
                    {
                        "enabled_self_collisions": None,
                        "solver_position_iteration_count": None,
                        "solver_velocity_iteration_count": None,
                    },
                    (authored_collision, 32, 7),
                ),
                (
                    {
                        "enabled_self_collisions": False,
                        "solver_position_iteration_count": 8,
                        "solver_velocity_iteration_count": None,
                    },
                    (False, 8, 7),
                ),
                (
                    {
                        "enabled_self_collisions": True,
                        "solver_position_iteration_count": None,
                        "solver_velocity_iteration_count": 0,
                    },
                    (True, 32, 0),
                ),
            ):
                with self.subTest(authored=authored_collision, overrides=overrides):
                    data = copy.deepcopy(self.configuration_data)
                    data["scene"]["robot"]["spawn"] = {"articulation_props": overrides}
                    with closing(_robot_scene(self.asset.as_posix())) as scene:
                        robot = Articulation(scene, "/World/Robot")
                        example.configure_example_robot(scene, robot, PolicyEnvConfig(data))
                        root_path = robot.root_paths[0]
                        actual = tuple(
                            _value(scene, root_path, f"physxArticulation:{name}")
                            for name in (
                                "enabledSelfCollisions",
                                "solverPositionIterationCount",
                                "solverVelocityIterationCount",
                            )
                        )
                    self.assertEqual(actual, expected)

    def test_full_scene_preparation_preserves_null_rigid_body_overrides(self) -> None:
        from isaacsim.robot_motion.policy import PolicyEnvConfig
        from pxr import Sdf, Usd

        source = Usd.Stage.Open(str(self.asset))
        for name in ("Base", "Link"):
            body = source.GetPrimAtPath(f"/Robot/{name}")
            body.AddAppliedSchema("PhysxRigidBodyAPI")
            body.CreateAttribute("physxRigidBody:linearDamping", Sdf.ValueTypeNames.Float).Set(0.3)
            body.CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
        source.GetRootLayer().Save()
        for overrides, expected in (
            ({}, (0.3, True)),
            ({"linear_damping": None, "disable_gravity": None}, (0.3, True)),
            ({"linear_damping": 0.0, "disable_gravity": False}, (0.0, False)),
        ):
            with self.subTest(overrides=overrides):
                data = copy.deepcopy(self.configuration_data)
                data["scene"]["robot"]["spawn"] = {"rigid_props": overrides}
                with closing(_robot_scene(self.asset.as_posix())) as scene:
                    robot = Articulation(scene, "/World/Robot")
                    example.configure_example_robot(scene, robot, PolicyEnvConfig(data))
                    root = robot.root_paths[0]
                    for name in ("Base", "Link"):
                        body = f"{root}/{name}"
                        self.assertAlmostEqual(_value(scene, body, "physxRigidBody:linearDamping"), expected[0])
                        self.assertIs(_value(scene, body, "physxRigidBody:disableGravity"), expected[1])


class TestBundledPolicy(unittest.TestCase):
    """Check the shipped H1 PhysX model independently of a successful rollout."""

    def test_warp_nn_matches_training_reference_actions(self) -> None:
        from test import check_reference_actions

        from isaacsim.robot_motion.policy import PolicyArtifact, PolicyBinding, Term, bind_policy, load_policy_model

        model_info = json.loads((_ASSETS / "provenance.json").read_bytes())["models"]["h1_physx"]
        names = tuple(f"joint_{index}" for index in range(model_info["observations"]))
        width = model_info["actions"]
        interface = bind_policy(
            PolicyBinding(
                (Term("joint_pos_rel", len(names), names, offsets=(0.0,) * len(names)),),
                (Term("joint_effort", width, names[:width]),),
            ),
            robot_joint_space=names,
        )
        artifact = PolicyArtifact.from_files(
            str(_ASSETS / model_info["model"]),
            "unused-env.yaml",
            "unused-descriptor.yaml",
            model_sha256=model_info["model-sha256"],
        )
        with closing(load_policy_model(artifact, interface, runtime="warp-nn")) as model:
            check_reference_actions(model)
