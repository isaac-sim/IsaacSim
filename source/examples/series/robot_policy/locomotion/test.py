# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Observe the normal example entrypoint and assert task behavior."""

from __future__ import annotations

import argparse
import faulthandler
import hashlib
import http.client
import json
import shutil
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import replace
from pathlib import Path
from typing import Any
from unittest.mock import patch

import main as example
import numpy as np
import warp as wp
from isaacsim.client.prims import Xform
from isaacsim.client.prims.physics import Articulation
from isaacsim.common.interfaces import Query
from isaacsim.context.usd import UsdContext
from isaacsim.robot_motion.motion_generation import RobotSpec, RobotState
from isaacsim.robot_motion.policy import JointProperties, PolicyArtifact, PolicyBinding, PolicyEnvConfig, PolicyModel

#: Public copies of the Isaac assets, one directory per version.
_PUBLIC_ASSETS = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac"


def torch_export_location(source: str) -> str:
    """Locate the original TorchScript export for the configured Isaac asset root.

    A local directory, or an HTTP(S) or file URL, serves the export below the root, as it serves the robot USD.
    Other roots, such as ``ovstorage://``, can be read by the stage loader only. For those,
    the public copy of the version in ``source`` is used.

    Args:
        source: Export path from the provenance, starting with its asset version.

    Returns:
        A URL, or a local path when the asset root is a directory.
    """
    root = example.get_asset_root_path()
    relative = source.partition("/")[2]
    scheme, separator, _ = root.partition("://")
    if not separator:
        return str(Path(root, relative))
    if scheme.lower() in {"http", "https", "file"}:
        return f"{root}/{relative}"
    return f"{_PUBLIC_ASSETS}/{source}"


def fetch_torch_export(source: str, target: Path) -> None:
    """Copy the original TorchScript export to a local file, retrying transient transport failures.

    The caller verifies the pinned digest before the bytes are interpreted.

    Args:
        source: Export path from the provenance, starting with its asset version.
        target: Local file to write.

    Raises:
        RuntimeError: The export cannot be read from its location.
    """
    location = torch_export_location(source)
    if "://" not in location:
        try:
            shutil.copyfile(location, target)
        except OSError as error:
            raise RuntimeError(f"Could not read the H1 TorchScript export {location!r}: {error}") from error
        return
    for attempt in range(3):
        try:
            with urllib.request.urlopen(location, timeout=60) as response, target.open("wb") as output:
                shutil.copyfileobj(response, output)
            return
        except (urllib.error.URLError, TimeoutError, ConnectionError, http.client.IncompleteRead) as error:
            permanent = urllib.parse.urlsplit(location).scheme == "file" or (
                isinstance(error, urllib.error.HTTPError) and error.code not in (408, 429, 500, 502, 503, 504)
            )
            if permanent or attempt == 2:
                raise RuntimeError(f"Could not read the H1 TorchScript export {location!r}: {error}") from error
            time.sleep(2**attempt)


def _rotate_into_root(orientation: np.ndarray, vector: np.ndarray) -> np.ndarray:
    """Express a world vector in the root frame.

    Args:
        orientation: World root orientation, XYZW.
        vector: World-frame vector.

    Returns:
        The vector in root-frame coordinates.
    """
    x, y, z, w = orientation / np.linalg.norm(orientation)
    rotation = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    return rotation.T @ vector


def _reference_observation(
    descriptor: dict, joint_names: tuple[str, ...], state: RobotState, command: RobotState, previous: np.ndarray
) -> np.ndarray:
    """Rebuild the Isaac Lab policy observation from the exported descriptor with NumPy.

    This is independent of the policy library: it reads the raw descriptor records and
    applies Isaac Lab's definition of each term, then clips and scales as the
    observation manager does.

    Args:
        descriptor: Raw exported IO descriptor.
        joint_names: Simulator DOF order of the state's joint rows.
        state: Live robot state passed to the controller.
        command: Velocity command passed to the controller.
        previous: Raw model action from the previous update, or zeros after a reset.

    Returns:
        The expected flat observation vector.

    Raises:
        AssertionError: The descriptor uses a term or history this reference does not define.
    """
    joints = state.joints.data_array.numpy()
    orientation = state.sites.orientations.numpy()[0]
    features = []
    for record in descriptor["observations"]["policy"]:
        name = record["full_path"].rsplit(".", 1)[-1]
        selected = [joint_names.index(joint) for joint in record.get("joint_names") or ()]
        if name == "base_lin_vel":
            value = _rotate_into_root(orientation, state.sites.linear_velocities.numpy()[0])
        elif name == "base_ang_vel":
            value = _rotate_into_root(orientation, state.sites.angular_velocities.numpy()[0])
        elif name == "projected_gravity":
            value = _rotate_into_root(orientation, np.array([0.0, 0.0, -1.0]))
        elif name == "generated_commands":
            linear, angular = command.sites.linear_velocities.numpy()[0], command.sites.angular_velocities.numpy()[0]
            value = np.array([linear[0], linear[1], angular[2]])
        elif name == "joint_pos_rel":
            value = joints[0, selected] - np.asarray(record["joint_pos_offsets"])
        elif name == "joint_vel_rel":
            value = joints[1, selected] - np.asarray(record["joint_vel_offsets"])
        elif name == "last_action":
            value = previous
        else:
            raise AssertionError(f"The H1 reference does not define observation {name!r}.")
        overloads = record.get("overloads") or {}
        assert (overloads.get("history_length") or 1) == 1, "The H1 reference has no observation history."
        if overloads.get("clip") is not None:
            value = np.clip(value, *overloads["clip"])
        if overloads.get("scale") is not None:
            value = value * np.asarray(overloads["scale"])
        features.append(np.asarray(value, dtype=np.float64).reshape(-1))
    return np.concatenate(features)


class _RecordingModel:
    """Forward to the deployed model and keep a copy of its latest raw action.

    Args:
        model: Deployed policy model.
    """

    def __init__(self, model: Any) -> None:
        self.model = model
        self.latest = None

    def __call__(self, observation: wp.array) -> wp.array:
        """Infer and record the raw action.

        Args:
            observation: Controller observation buffer.

        Returns:
            The model's borrowed action buffer.
        """
        action = self.model(observation)
        self.latest = action.numpy()[0].copy()
        return action

    def reset(self) -> None:
        """Forget the previous action, as the controller does on reset."""
        self.latest = None
        self.model.reset()

    def close(self) -> None:
        """Release the deployed model."""
        self.model.close()


def check_reference_actions(model: PolicyModel) -> None:
    """Compare the deployed H1 model with the recorded training actions.

    Args:
        model: Prepared CPU provider for the H1 PhysX policy.
    """
    provenance = json.loads((example._ASSETS / "provenance.json").read_bytes())["models"]["h1_physx"]
    fixture = Path(__file__).with_name("tests") / "data" / "h1_physx_reference.npz"
    with np.load(fixture, allow_pickle=False) as reference:
        assert set(reference.files) == {"h1_physx_observations", "h1_physx_actions", "h1_physx_sha256"}
        assert reference["h1_physx_sha256"].item() == provenance["model-sha256"]
        for observation, expected in zip(
            reference["h1_physx_observations"], reference["h1_physx_actions"], strict=True
        ):
            actual = model(wp.array(observation, dtype=wp.float32, device="cpu"))
            np.testing.assert_allclose(actual.numpy(), expected, rtol=1e-4, atol=1e-4)


class RecordingSimulation:
    """Forward to a simulation and record each participant's attachment arguments.

    Args:
        simulation: Simulation that receives every call.
        attachments: Keyword arguments of each attachment, keyed by participant identity.
    """

    def __init__(self, simulation: Any, attachments: dict[str, dict[str, Any]]) -> None:
        self._simulation = simulation
        self._attachments = attachments

    def __enter__(self) -> RecordingSimulation:
        """Enter the wrapped simulation.

        Returns:
            This wrapper.
        """
        self._simulation.__enter__()
        return self

    def __exit__(self, *exception: Any) -> Any:
        """Exit the wrapped simulation.

        Args:
            *exception: Exception type, value and traceback, or ``None``.

        Returns:
            Whether the wrapped simulation handled the exception.
        """
        return self._simulation.__exit__(*exception)

    def attach_participant(self, identity: str, *args: Any, **kwargs: Any) -> Any:
        """Record an attachment, then forward it.

        Args:
            identity: Participant identity.
            *args: Positional arguments of the attachment.
            **kwargs: Keyword arguments of the attachment.

        Returns:
            The wrapped simulation's result.
        """
        self._attachments[identity] = kwargs
        return self._simulation.attach_participant(identity, *args, **kwargs)

    def __getattr__(self, name: str) -> Any:
        """Forward any other attribute to the wrapped simulation.

        Args:
            name: Attribute name.

        Returns:
            The wrapped simulation's attribute.
        """
        return getattr(self._simulation, name)


def test(provider: str = "warp-nn", torch_model: Path | None = None) -> None:
    """Require sustained height and command tracking from the public example.

    Args:
        provider: CPU inference runtime used in this rollout.
        torch_model: Prepared original TorchScript export, required for the Torch rollout.
    """
    positions = []
    frames = []
    visual_errors = []
    descriptors = []
    observation_errors = []
    derive_binding = example.derive_binding
    load_policy_model = example.load_policy_model
    provenance = json.loads((example._ASSETS / "provenance.json").read_bytes())["models"]["h1_physx"]
    assert provider != "torch" or torch_model is not None, "Torch requires the original trained export."
    initial_pose = None
    reference_checked = False
    attachments: dict[str, dict[str, Any]] = {}
    timing: dict[str, float] = {}
    viewer_rates: list[Any] = []
    make_simulation = example.make_simulation

    def load_model(artifact: PolicyArtifact, bound: Any, *, runtime: str) -> PolicyModel:
        nonlocal reference_checked
        assert runtime == "warp-nn", "The example must default to Warp-NN."
        if torch_model is not None:
            artifact = PolicyArtifact.from_files(
                str(torch_model),
                artifact.env_config_path,
                artifact.descriptor_path,
                model_sha256=provenance["source-sha256"],
            )
        model = load_policy_model(artifact, bound, runtime=provider)
        if not reference_checked:
            try:
                check_reference_actions(model)
            except BaseException:
                model.close()
                raise
            reference_checked = True
            print(f"H1 {provider} matched the recorded training actions.", flush=True)
        return model

    def capture_descriptor(descriptor: dict) -> PolicyBinding:
        descriptors.append(descriptor)
        return derive_binding(descriptor)

    rest_visuals = {}
    configure_example_robot = example.configure_example_robot

    def observe_configuration(reader: UsdContext, articulation: Articulation, configuration: PolicyEnvConfig) -> None:
        """Configure the robot, then record each visual mesh's rest transform relative to its link.

        Args:
            reader: USD context attached to the finalized simulation stage.
            articulation: Robot on the USD authoring context.
            configuration: Exported environment settings for the deployment.
        """
        nonlocal initial_pose
        initial_pose = configuration.initial_root_pose
        timing["physics_dt"] = configuration.timing.physics_dt
        configure_example_robot(reader, articulation, configuration)
        assert not reader.read("/World/PhysicsScene", "physxScene:enableGPUDynamics").numpy().any()
        rest_visuals.clear()
        for name, body in zip(articulation.link_names, articulation.link_paths[0], strict=True):
            # OVStage lists instanced visual meshes as MeshInstance prims below the link.
            meshes = reader.read(
                Query().prefix("usd-path", f"{body}/visuals/").in_("usd-prim-type", ["Mesh", "MeshInstance"]),
                "usd-path",
            )
            assert meshes, f"No visual mesh for H1 link {name}."
            matrices = reader.read([body, *meshes], "omni:fabric:worldMatrix").numpy().reshape(-1, 4, 4)
            inverse = np.linalg.inv(matrices[0])
            rest_visuals[name] = [(mesh, matrix @ inverse) for mesh, matrix in zip(meshes, matrices[1:], strict=True)]

    class ObservedAdapter(example.ArticulationPolicyAdapter):
        """Collect positions for assertions after the example exits."""

        def __init__(self, articulation: Any) -> None:
            super().__init__(articulation)
            assert self.device.is_cpu
            self._visuals = [
                (path, index, relative)
                for index, name in enumerate(articulation.link_names)
                for path, relative in rest_visuals[name]
            ]
            self._published_visuals = Xform(articulation.get_context(), [path for path, _, _ in self._visuals])

        def read(self) -> RobotState:
            """Sample the root position without changing the normal state read.

            Returns:
                Unmodified robot state from the normal read.
            """
            state = super().read()
            if not positions:
                # The armatures written before time zero are applied by physics at time zero, before this read.
                np.testing.assert_allclose(self.articulation.get_dof_armatures().numpy(), 0.1, rtol=0, atol=1e-7)
                np.testing.assert_allclose(state.sites.positions.numpy()[0], initial_pose[0], atol=1e-6)
                np.testing.assert_allclose(state.sites.orientations.numpy()[0], initial_pose[1], atol=1e-6)
            positions.append(state.sites.positions.numpy()[0].copy())
            assert state.joints.data_array.device.is_cpu
            if (len(positions) - 1) % 200 == 0:
                # Published transforms equal the engine's only on a tick of the output grid.
                ticks_per_output = round(1 / (timing["physics_dt"] * attachments["physics"]["output_rate"].hz))
                assert 200 % ticks_per_output == 0, "The visual check samples a tick off the physics output grid."
                poses = self.articulation.get_attribute_values("link-transforms").numpy()[0]
                published = self._published_visuals.get_attribute_values("omni:fabric:worldMatrix").numpy()
                for matrix, (path, index, relative) in zip(published.reshape(-1, 4, 4), self._visuals, strict=True):
                    pose = poses[index]
                    world = np.eye(4)
                    world[:3, :3] = np.asarray(wp.quat_to_matrix(wp.quat(*pose[3:]))).reshape(3, 3).T
                    world[3, :3] = pose[:3]
                    expected = relative @ world
                    visual_errors.append(float(np.abs(matrix - expected).max()))
                    np.testing.assert_allclose(matrix, expected, atol=2e-5, rtol=0, err_msg=path)
            return state

    class ObservedController(example.IsaacLabPolicyController):
        """Check each observation against an independent NumPy rebuild, and the latched fault.

        Args:
            model: Deployed policy model.
            interface: Bound policy layout.
            robot_spec: Shared robot interface supplied by the example.
        """

        def __init__(self, model: Any, interface: Any, robot_spec: RobotSpec) -> None:
            self._recorder = _RecordingModel(model)
            self._joint_names = interface.joint_names
            self._action_width = interface.action_width
            super().__init__(self._recorder, interface, robot_spec=robot_spec)

        def forward(self, estimated_state: RobotState, setpoint_state: RobotState, t: float) -> RobotState:
            """Run the normal update, then compare its observation with the reference.

            Args:
                estimated_state: Live robot state.
                setpoint_state: Velocity command.
                t: Application time.

            Returns:
                The controller's command.
            """
            latest = self._recorder.latest
            previous = np.zeros(self._action_width) if latest is None else latest
            expected = _reference_observation(
                descriptors[-1], self._joint_names, estimated_state, setpoint_state, previous
            )
            desired = super().forward(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t)
            assert desired is not None
            actual = self.observation.numpy()[0]
            observation_errors.append(float(np.abs(actual - expected).max()))
            np.testing.assert_allclose(actual, expected, rtol=1e-5, atol=1e-5)
            return desired

        def close(self) -> None:
            """Inspect the fault once before releasing the model."""
            try:
                assert not self.fault.numpy().any(), "The policy controller latched a fault."
            finally:
                super().close()

    class RenderObserver(example.Viewer):
        """Observe completed images between simulation steps.

        Args:
            viewport: Viewport receiving scheduled renders.
            config: Viewer display settings.
        """

        def __init__(self, viewport: example.Viewport, config: example.ViewerConfig) -> None:
            super().__init__(viewport, config)
            viewer_rates.append(config.rate)
            self._observed_viewport = viewport
            self._last_capture = 0

        @property
        def alive(self) -> bool:
            """Sample new images on the owner thread before the next step."""
            capture = self._observed_viewport.read_capture_id()
            if capture > self._last_capture:
                # read_frame checks alive itself; mark this capture before that reentrant check.
                self._last_capture = capture
                frame = self.read_frame()
                pixels = frame.read_pixels()
                assert pixels.size, "OpenGL produced an empty image."
                assert self._observed_viewport.read_capture_id() == capture, "Reading an image rendered another frame."
                frames.append((frame.input_ordinal, hashlib.sha256(pixels.tobytes()).digest()))
            return super().alive

    runs = []
    duration = 10.0
    command = 0.5
    with (
        patch.object(example, "configure_example_robot", observe_configuration),
        patch.object(example, "derive_binding", capture_descriptor),
        patch.object(example, "load_policy_model", load_model),
        patch.object(example, "IsaacLabPolicyController", ObservedController),
        patch.object(example, "Viewer", RenderObserver),
        patch.object(example, "ArticulationPolicyAdapter", ObservedAdapter),
        patch.object(
            example, "make_simulation", lambda *a, **k: RecordingSimulation(make_simulation(*a, **k), attachments)
        ),
    ):
        for velocity in (0.0, command):
            positions.clear()
            attachments.clear()
            viewer_rates.clear()
            frames.clear()
            print(f"Starting h1 {provider} rollout with velocity={velocity} m/s.", flush=True)
            example.main(
                [
                    "--headless",
                    "--duration",
                    str(duration),
                    "--velocity",
                    str(velocity),
                ]
            )
            # Physics publishes transforms at the rate the viewer reads them, not at every step.
            assert len(viewer_rates) == 1, "The example must create one viewer."
            assert (
                attachments["physics"]["output_rate"].hz == viewer_rates[0].hz
            ), "Physics must publish at the render rate."
            assert len(frames) >= 2 and frames[-1][0] > frames[0][0], "OpenGL did not publish new frames."
            assert frames[-1][1] != frames[0][1], "OpenGL did not render the robot transform updates."
            runs.append(np.asarray(positions))
            print(f"Completed h1 rollout: {len(positions)} state samples, {len(frames)} rendered frames.", flush=True)
    standing, walking = runs
    assert np.isfinite(standing).all() and np.isfinite(walking).all()
    # Use settled standing height: the exported spawn can start above the ground.
    standing_height = standing[len(standing) // 2 :, 2].mean()
    walking_height = walking[len(walking) // 2 :, 2].mean()
    distance = float(walking[-1, 0] - walking[0, 0])
    # Judge tracking after the start-up transient: total travel alone lets a policy that
    # moves at a fraction of the command, or drifts while standing, pass.
    settled = len(walking) // 2
    walking_speed = float(walking[-1, 0] - walking[settled, 0]) / (
        duration * (len(walking) - 1 - settled) / len(walking)
    )
    standing_drift = float(np.linalg.norm(standing[-1, :2] - standing[0, :2]))
    print(
        f"h1: standing height={standing_height:.3f} m, walking height={walking_height:.3f} m, "
        f"travel={distance:.3f} m, settled speed={walking_speed:.3f} m/s, standing drift={standing_drift:.3f} m"
    )
    assert standing_height > 0.5 * standing[0, 2], "The standing policy must keep the robot above the ground."
    assert standing[len(standing) // 2 :, 2].min() > 0.5 * standing[0, 2], "The standing robot fell."
    assert 0.6 * standing_height < walking_height < 1.4 * standing_height
    assert walking[len(walking) // 2 :, 2].min() > 0.5 * standing_height, "The walking robot fell."
    assert walking[-1, 2] > 0.6 * standing_height, "The walking robot ended below its standing-height tolerance."
    standing_drift_limit = 0.25
    assert standing_drift < standing_drift_limit, (
        f"The standing robot drifted {standing_drift:.3f} m without a velocity command "
        f"(limit {standing_drift_limit:.2f} m over {duration:g} s)."
    )
    assert (
        abs(walking_speed - command) < 0.3 * command
    ), f"Settled forward speed {walking_speed:.3f} m/s does not track the {command} m/s command."
    assert reference_checked, "No model was checked against the recorded actions."
    assert observation_errors, "No policy observation was checked against the reference."
    print(f"Checked {len(observation_errors)} observations; maximum error {max(observation_errors):.3g}")
    for other, module in (("warp-nn", "warp_nn"), ("onnxruntime", "onnxruntime"), ("torch", "torch")):
        if other != provider:
            assert module not in sys.modules, f"{provider} deployment must not import {module}."
    assert visual_errors, "No visual descendants were checked against physics."
    print(f"Maximum visual matrix error: {max(visual_errors):.3g}")
    print("h1 policy example passed.")


def test_explicit_solver_tuning() -> None:
    """Check that explicit joint properties reach the live PhysX articulation."""
    joint_properties = PolicyEnvConfig.joint_properties
    observed = False

    def override_properties(configuration: PolicyEnvConfig, names: tuple[str, ...]) -> JointProperties:
        properties = joint_properties(configuration, names)

        def for_torso(values: tuple[float | None, ...], override: float) -> tuple[float | None, ...]:
            return tuple(override if name == "torso" else value for name, value in zip(names, values, strict=True))

        return replace(
            properties,
            armature=for_torso(properties.armature, 0.4),
            velocity_limits=for_torso(properties.velocity_limits, 2.0),
        )

    class ObservedAdapter(example.ArticulationPolicyAdapter):
        """Check the joint properties at the first policy read, after physics applied them at time zero."""

        def read(self) -> RobotState:
            nonlocal observed
            if not observed:
                robot = self.articulation
                torso = list(robot.dof_names).index("torso")
                ankle = list(robot.dof_names).index("left_ankle")
                np.testing.assert_allclose(robot.get_dof_armatures(dof_indices=[torso, ankle]).numpy(), [[0.4, 0.1]])
                np.testing.assert_allclose(robot.get_dof_max_velocities(dof_indices=[torso]).numpy(), [[2.0]])
                observed = True
            return super().read()

    with (
        patch.object(PolicyEnvConfig, "joint_properties", override_properties),
        patch.object(example, "ArticulationPolicyAdapter", ObservedAdapter),
    ):
        example.main(["--headless", "--duration", "0.02"])
    assert observed


def _run_test() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", choices=("warp-nn", "onnxruntime", "torch"), default="warp-nn")
    parser.add_argument("--torch-model", type=Path, help="Local copy of the original H1 TorchScript export.")
    args = parser.parse_args()
    if args.torch_model is not None and args.runtime != "torch":
        parser.error("--torch-model requires --runtime torch.")
    if args.runtime == "warp-nn":
        test_explicit_solver_tuning()
    if args.runtime != "torch" or args.torch_model is not None:
        test(args.runtime, args.torch_model)
        return

    # Only the Torch integration test needs the original export; the example deploys the bundled ONNX model.
    # The policy loader verifies the pinned source digest before interpreting any TorchScript bytes.
    provenance = json.loads((example._ASSETS / "provenance.json").read_bytes())["models"]["h1_physx"]
    with tempfile.TemporaryDirectory() as directory:
        model = Path(directory) / "physx_policy.pt"
        fetch_torch_export(provenance["source"], model)
        test(args.runtime, model)


if __name__ == "__main__":
    # Emit all Python thread stacks once, 30 seconds before the runner's 600-second deadline (isaacsim.toml) kills a
    # stalled test. The dump reads other threads' frames without the GIL and can crash a still-running interpreter, so
    # it must not fire while a slow rollout is progressing.
    faulthandler.dump_traceback_later(600 - 30)
    try:
        _run_test()
    finally:
        faulthandler.cancel_dump_traceback_later()
