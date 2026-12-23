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

"""Typed accessors and parsing helpers for exported Isaac Lab policy environment configs.

The env config configures the simulation (timing, spawn, implicit joint drives); the
policy interface itself is derived from the exported IO descriptor, not from here.

:class:`PolicyEnvConfig` is the parse-once typed entry point.
"""

from __future__ import annotations

import copy
import io
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from functools import cached_property
from typing import Any

import yaml

from .joint_configuration import (
    JointProperties,
    _get_initial_state,
    _get_scene_entity,
    _resolve_joint_properties,
    _resolve_per_joint,
)
from .spec import read_artifact_bytes

__all__ = [
    "JointProperties",
    "PhysicsTiming",
    "PolicyEnvConfig",
    "StartupMaterialEvent",
    "SpawnProps",
]


class _EnvConfigYamlLoader(yaml.SafeLoader):
    """Read Isaac Lab tuple/slice metadata without constructing training objects.

    Slice tags occur in exported scene selectors that deployment does not execute.
    Preserve their arguments as plain data. All other nonstandard tags retain
    SafeLoader's rejection behavior rather than silently changing their meaning.
    """

    def tuple_constructor(self, node: object) -> tuple:
        return tuple(self.construct_sequence(node))


_EnvConfigYamlLoader.add_constructor("tag:yaml.org,2002:python/tuple", _EnvConfigYamlLoader.tuple_constructor)
_EnvConfigYamlLoader.add_constructor(
    "tag:yaml.org,2002:python/object/apply:builtins.slice", yaml.SafeLoader.construct_sequence
)


def _load_env_config_data(env_config_path: str) -> dict[str, Any]:
    """Read and parse an exported env config from a prepared local path.

    Args:
        env_config_path: Path to the artifact's ``env.yaml``.

    Returns:
        The resulting dict.

    Raises:
        ValueError: The environment file does not contain a YAML mapping.
    """
    content = read_artifact_bytes(env_config_path)
    data = yaml.load(io.BytesIO(content), Loader=_EnvConfigYamlLoader)
    if not isinstance(data, dict):
        raise ValueError(f"Policy environment config {env_config_path!r} did not contain a YAML mapping.")
    return data


@dataclass(frozen=True)
class PhysicsTiming:
    """Simulation timing declared by an exported env config.

    Args:
        decimation: Physics steps per control step; the deployed policy infers once per
            ``decimation`` physics ticks, matching the training cadence.
        physics_dt: Physics step size in seconds.
        render_interval: Physics steps per rendered frame.
    """

    decimation: int
    physics_dt: float
    render_interval: int

    def __post_init__(self) -> None:
        """Reject invalid scheduling before any physics or model allocation.

        Raises:
            ValueError: The timestep is not finite and positive, or a scheduling interval is invalid.
        """
        if not math.isfinite(self.physics_dt) or self.physics_dt <= 0:
            raise ValueError("Physics timestep must be finite and positive.")
        if type(self.decimation) is not int or self.decimation < 1:
            raise ValueError("Policy decimation must be a positive integer.")
        if type(self.render_interval) is not int or self.render_interval < 1:
            raise ValueError("Render interval must be a positive integer.")


@dataclass(frozen=True)
class SpawnProps:
    """Spawn-time authoring properties from the robot spawn block of an env config.

    Applications author these properties on the USD stage before physics initialization.
    Absent blocks are exposed as empty mappings and preserve authored USD values.

    Args:
        usd_path: Robot USD to spawn, or None when the application must supply the asset.
        articulation_props: ``scene.robot.spawn.articulation_props`` block (solver iteration
            counts, self-collision flags, ...).
        rigid_body_props: ``scene.robot.spawn.rigid_props`` block (gravity, damping, ...).
        joint_drive_props: ``scene.robot.spawn.joint_drive_props`` block (drive authoring
            directives such as ``ensure_drives_exist``).
    """

    usd_path: str | None
    articulation_props: Mapping[str, Any]
    rigid_body_props: Mapping[str, Any]
    joint_drive_props: Mapping[str, Any]


@dataclass(frozen=True)
class StartupMaterialEvent:
    """Deterministic standalone form of an exported startup material event.

    Isaac Lab samples material buckets across vectorized environments. A standalone deployment
    has one scene instance, so each exported range is represented by its midpoint.

    Args:
        name: Exported event name.
        entity_name: Scene entity selected by the event.
        body_patterns: Regular expressions selecting links on that entity.
        static_friction: Midpoint static-friction value.
        dynamic_friction: Midpoint dynamic-friction value.
        restitution: Midpoint restitution value.
    """

    name: str
    entity_name: str
    body_patterns: tuple[str, ...]
    static_friction: float
    dynamic_friction: float
    restitution: float


def _vector(value: object, width: int, label: str, source: str, entity_name: str) -> list[float] | None:
    """Read one optional fixed-width list of finite floats from an exported initial state.

    Args:
        value: Raw configured value, or None when the field is absent.
        width: Required number of components.
        label: Field name used in the diagnostic.
        source: Source label for diagnostics.
        entity_name: Scene entity that owns the field.

    Returns:
        The components, or None when the field is absent.

    Raises:
        ValueError: The value is not a list of the required width containing only finite numbers.
    """
    if value is None:
        return None
    if isinstance(value, (str, bytes)) or not isinstance(value, Sequence):
        raise ValueError(f"{source}: {label} of 'scene.{entity_name}' must be a list of {width} numbers.")
    try:
        components = [float(component) for component in value]
    except (OverflowError, TypeError, ValueError):
        raise ValueError(f"{source}: {label} of 'scene.{entity_name}' must contain only numbers.") from None
    if len(components) != width or not all(math.isfinite(component) for component in components):
        raise ValueError(f"{source}: {label} of 'scene.{entity_name}' must contain {width} finite values.")
    return components


def _get_initial_root_state(
    data: Mapping[str, Any],
    init_state: Mapping[str, Any],
    entity_name: str,
    quaternion_order: str | None,
    source: str,
) -> tuple[list[float] | None, list[float] | None]:
    """Return the initial root position and XYZW orientation from an env config.

    Current Isaac Lab configs store ``init_state.rot`` as XYZW, the native motion API order.
    Legacy configs with a ``sim.physx`` or ``sim.newton_cfg`` block predate that convention change and store WXYZ,
    so they are converted.

    Returns:
        Initial root position and XYZW orientation; either value is None when not configured.

    Args:
        data: Parsed env-config mapping.
        init_state: Validated initial-state mapping.
        entity_name: Scene entity whose initial state is resolved.
        quaternion_order: Explicit exported component order, or None to identify the export dialect.
        source: Source label for diagnostics.

    Raises:
        ValueError: The root pose is invalid or the quaternion export convention cannot be identified.
    """
    position = _vector(init_state.get("pos"), 3, "Initial root position", source, entity_name)
    rotation = _vector(init_state.get("rot"), 4, "Initial root quaternion", source, entity_name)
    if rotation is not None and abs(sum(v * v for v in rotation) - 1.0) > 1e-4:
        raise ValueError(f"{source}: initial root quaternion of 'scene.{entity_name}' must be a unit quaternion.")
    orientation = None
    if rotation is not None:
        sim_config = data.get("sim") or {}
        if quaternion_order is None:
            if "physics" in sim_config:
                quaternion_order = "xyzw"
            elif "physx" in sim_config or "newton_cfg" in sim_config:
                quaternion_order = "wxyz"
            else:
                raise ValueError("Unknown quaternion export convention; specify quaternion_order='wxyz' or 'xyzw'.")
        if quaternion_order == "xyzw":
            orientation = rotation
        else:
            orientation = [rotation[1], rotation[2], rotation[3], rotation[0]]

    return position, orientation


@dataclass(frozen=True)
class ContactMaterial:
    """Contact material values used by a policy environment.

    Args:
        static_friction: Static friction coefficient, finite and nonnegative.
        dynamic_friction: Dynamic friction coefficient, finite and nonnegative.
        restitution: Restitution coefficient in [0, 1].
        friction_combine_mode: How PhysX combines the friction of two materials:
            ``average``, ``min``, ``multiply``, or ``max``.
        restitution_combine_mode: How PhysX combines restitution, with the same modes.
    """

    static_friction: float
    dynamic_friction: float
    restitution: float
    friction_combine_mode: str = "average"
    restitution_combine_mode: str = "average"

    def __post_init__(self) -> None:
        """Validate configuration values before deployment.

        Raises:
            ValueError: A contact coefficient or combine mode is invalid.
        """
        if (
            not all(
                math.isfinite(value) and value >= 0
                for value in (self.static_friction, self.dynamic_friction, self.restitution)
            )
            or self.restitution > 1
        ):
            raise ValueError("Contact coefficients must be finite and nonnegative; restitution cannot exceed one.")
        if any(
            mode not in {"average", "min", "multiply", "max"}
            for mode in (self.friction_combine_mode, self.restitution_combine_mode)
        ):
            raise ValueError("Unsupported contact combine mode.")


@dataclass(frozen=True)
class PolicyInitialState:
    """Initial root and joint state from an exported policy configuration.

    Joint values stay keyed by the exported Isaac Lab joint-name patterns. Use
    :meth:`PolicyEnvConfig.scene_entity_joint_default_state` to resolve them in
    simulator DOF order.

    Args:
        position: Exported root position, without application or parent-transform composition.
        orientation: Exported root orientation, converted to XYZW.
        linear_velocity: Exported root linear velocity.
        angular_velocity: Exported root angular velocity.
        joint_position_patterns: Reset positions keyed by joint-name regular expression.
        joint_velocity_patterns: Reset velocities keyed by joint-name regular expression.
    """

    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    linear_velocity: tuple[float, float, float]
    angular_velocity: tuple[float, float, float]
    joint_position_patterns: dict[str, float]
    joint_velocity_patterns: dict[str, float]

    def __post_init__(self) -> None:
        """Validate configuration values before deployment.

        Raises:
            ValueError: The root or joint state has invalid dimensions, nonfinite values, or a nonunit quaternion.
        """
        for values, width in (
            (self.position, 3),
            (self.orientation, 4),
            (self.linear_velocity, 3),
            (self.angular_velocity, 3),
        ):
            if len(values) != width or not all(math.isfinite(value) for value in values):
                raise ValueError("Initial root state must have finite position, XYZW rotation, and velocity values.")
        if abs(sum(value * value for value in self.orientation) - 1.0) > 1e-4:
            raise ValueError("Initial XYZW orientation must be a unit quaternion.")
        for values in (self.joint_position_patterns, self.joint_velocity_patterns):
            if not values or not all(math.isfinite(value) for value in values.values()):
                raise ValueError("Initial joint state must contain finite values.")


@dataclass(frozen=True)
class PolicyContactMaterials:
    """Ground and robot contact materials from one normalized environment configuration.

    Args:
        ground: Material bound to the ground plane.
        robot: Material bound to every robot link.
    """

    ground: ContactMaterial
    robot: ContactMaterial


class PolicyEnvConfig:
    """Parse-once typed accessor over an exported Isaac Lab policy environment config.

    Exposes typed views of the timing, spawn, joint-property, and actuator-model structure of
    one exported ``env.yaml``. Joint-property resolution raises on incomplete, overlapping, or
    ambiguous actuator coverage instead of silently zero-defaulting a gain. Views validate their own required blocks
    on access, allowing a timing-only or drive-only configuration to use the same parser.

    Args:
        data: Parsed environment configuration mapping.
        source_path: Config path used in error messages, or None for in-memory mappings.
        quaternion_order: Exported rotation component order (``wxyz`` or ``xyzw``).
            When omitted, legacy ``sim.physx`` / ``sim.newton_cfg`` exports use WXYZ and ``sim.physics``
            exports use XYZW. Underspecified exports require an explicit order.
            Returned orientations always use XYZW.

    """

    def __init__(
        self, data: Mapping[str, Any], source_path: str | None = None, *, quaternion_order: str | None = None
    ) -> None:
        # Deep-copied so later mutation of the caller's mapping cannot change the views.
        self._data: dict[str, Any] = copy.deepcopy(dict(data))
        self._source = source_path if source_path else "policy env config"
        if quaternion_order not in {None, "wxyz", "xyzw"}:
            raise ValueError("quaternion_order must be 'wxyz' or 'xyzw'.")
        self._quaternion_order = quaternion_order

    @classmethod
    def from_file(cls, path: str, *, quaternion_order: str | None = None) -> PolicyEnvConfig:
        r"""Load and parse a policy environment config from a prepared local path.

        Args:
            path: Artifact path, prepared locally.
            quaternion_order: Explicit rotation order for an otherwise unidentified export dialect.

        Returns:
            The resulting :class:`PolicyEnvConfig`.

        Raises:
            OSError: The local configuration file cannot be read.
            yaml.YAMLError: The YAML is malformed or contains an unsupported tag.
            ValueError: The path is remote, the file is not a mapping, or the explicit quaternion order is invalid.

        Example:

        .. code-block:: python

            import tempfile
            from pathlib import Path
            from isaacsim.robot_motion.policy import PolicyEnvConfig

            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "env.yaml"
                path.write_text("sim: {dt: 0.005}\ndecimation: 4\n")
                configuration = PolicyEnvConfig.from_file(str(path))
                print(configuration.timing.physics_dt)  # 0.005
        """
        return cls(_load_env_config_data(path), source_path=path, quaternion_order=quaternion_order)

    @property
    def newton_physics(self) -> Mapping[str, Any]:
        """Return an owned copy of the current or legacy Newton setup metadata.

        This does not configure an engine. Applications select supported settings
        before scene import; policy execution remains backend-independent.

        Returns:
            The ``sim.physics`` block, or legacy ``sim.newton_cfg`` block.

        Example:
            .. code-block:: python

                physics = configuration.newton_physics
                substeps = physics.get("num_substeps", 1)
        """
        simulation = self._data.get("sim") or {}
        key = "newton_cfg" if self.is_legacy_newton_export else "physics"
        return copy.deepcopy(simulation.get(key) or {})

    @property
    def is_legacy_newton_export(self) -> bool:
        """Identify the selected legacy Newton serialization by its simulation block.

        A present ``sim.physics`` block takes precedence, including an empty or
        null block. Optional solver keys do not identify an export version.

        Returns:
            True only when ``sim.newton_cfg`` is present and ``sim.physics`` is absent.
        """
        simulation = self._data.get("sim") or {}
        return "physics" not in simulation and "newton_cfg" in simulation

    # -- typed views --------------------------------------------------------------------------

    @cached_property
    def timing(self) -> PhysicsTiming:
        """Simulation timing declared by the config.

        Returns:
            Validated physics, control, and display cadence.
        """
        return self._build_timing()

    @cached_property
    def spawn(self) -> SpawnProps:
        """Spawn-time authoring properties declared by the config.

        Returns:
            Robot spawn settings to author before physics initialization. A missing robot returns empty settings.

        Raises:
            ValueError: The scene or robot entity is not a mapping.

        Example:

        .. code-block:: python

            print(configuration.spawn.usd_path)
        """
        return self._build_spawn()

    def scene_entity_initial_state(self, entity_name: str) -> PolicyInitialState:
        """Return the entity's reset state, or the default state when the entity is absent.

        Args:
            entity_name: Key below the exported ``scene`` block.

        Returns:
            Root state using XYZW orientation and the exported joint patterns.

        Raises:
            ValueError: The scene, entity, or initial-state block is malformed, or the root state is invalid.

        Example:

        .. code-block:: python

            from isaacsim.robot_motion.policy import PolicyEnvConfig

            configuration = PolicyEnvConfig({"scene": {"object": {"init_state": {"pos": [1, 2, 3]}}}})
            state = configuration.scene_entity_initial_state("object")
            print(state.position)  # (1, 2, 3)
        """
        initial = self._initial_state(entity_name)
        position, orientation = _get_initial_root_state(
            self._data, initial, entity_name, self._quaternion_order, self._source
        )

        def joint_mapping(key: str) -> dict[str, float]:
            value = initial.get(key)
            if value is None:
                return {".*": 0.0}
            return dict(value) if isinstance(value, Mapping) else {".*": float(value)}

        linear_velocity, angular_velocity = self._root_velocities(entity_name, initial)
        return PolicyInitialState(
            position=tuple(position if position is not None else (0.0, 0.0, 0.0)),
            orientation=tuple(orientation if orientation is not None else (0.0, 0.0, 0.0, 1.0)),
            linear_velocity=linear_velocity,
            angular_velocity=angular_velocity,
            joint_position_patterns=joint_mapping("joint_pos"),
            joint_velocity_patterns=joint_mapping("joint_vel"),
        )

    @property
    def contact_materials(self) -> PolicyContactMaterials:
        """Ground material and deterministic robot startup material, using shared event parsing.

        Deployment binds one material to the whole robot. A robot startup material
        event therefore must select every link, and at most one may exist.

        Raises:
            ValueError: The environment does not define a scene contact material.
            NotImplementedError: Robot material randomization targets a subset of links or
                uses more than one event, which one whole-robot material cannot reproduce.
        """
        scene = self._data.get("scene") or {}
        ground_data = (scene.get("terrain") or {}).get(
            "physics_material", (self._data.get("sim") or {}).get("physics_material")
        )
        if not isinstance(ground_data, Mapping):
            raise ValueError(f"No configured scene contact material in {self._source!r}.")
        ground = ContactMaterial(
            static_friction=float(ground_data["static_friction"]),
            dynamic_friction=float(ground_data["dynamic_friction"]),
            restitution=float(ground_data["restitution"]),
            friction_combine_mode=str(ground_data.get("friction_combine_mode", "average") or "average"),
            restitution_combine_mode=str(ground_data.get("restitution_combine_mode", "average") or "average"),
        )
        events = [event for event in self.startup_material_events if event.entity_name == "robot"]
        if len(events) > 1:
            raise NotImplementedError(
                f"{self._source}: robot material randomization uses {len(events)} startup events; "
                "deployment supports one whole-robot material."
            )
        event = events[0] if events else None
        if event is not None and event.body_patterns not in ((), (".*",)):
            raise NotImplementedError(
                f"{self._source}: robot material event {event.name!r} selects links {list(event.body_patterns)}; "
                "deployment supports one whole-robot material."
            )
        robot = (
            ContactMaterial(event.static_friction, event.dynamic_friction, event.restitution)
            if event
            else ContactMaterial(ground.static_friction, ground.dynamic_friction, ground.restitution)
        )
        return PolicyContactMaterials(ground, robot)

    @property
    def initial_root_pose(self) -> tuple[list[float] | None, list[float] | None]:
        """Return the robot entity's configured root position and XYZW orientation.

        Current exported XYZW quaternions are preserved; legacy WXYZ values are converted to XYZW.

        Returns:
            Initial root position and XYZW orientation; either value is None when unconfigured.

        Raises:
            ValueError: The scene, robot entity, or initial-state block is malformed, the pose is invalid,
                or its quaternion convention is unknown.

        Example:

        .. code-block:: python

            position, orientation = configuration.initial_root_pose
            print(position, orientation)
        """
        initial = self._initial_state("robot")
        return _get_initial_root_state(self._data, initial, "robot", self._quaternion_order, self._source)

    def scene_entity_root_pose(self, entity_name: str) -> tuple[list[float] | None, list[float] | None]:
        """Return a scene entity's initial root position and XYZW orientation.

        Values use the exported frame; application and parent transforms are not composed.

        Args:
            entity_name: Key below the exported ``scene`` block.

        Returns:
            Initial root position and XYZW orientation; either value is None when unconfigured.
            A missing entity returns ``(None, None)``.

        Raises:
            ValueError: The entity or its pose is invalid, or its quaternion convention is unknown.

        Example:

        .. code-block:: python

            from isaacsim.robot_motion.policy import PolicyEnvConfig

            configuration = PolicyEnvConfig({"scene": {"object": {"init_state": {"pos": [1, 2, 3]}}}})
            position, orientation = configuration.scene_entity_root_pose("object")
            print(position, orientation)  # [1, 2, 3] None
        """
        initial = self._initial_state(entity_name)
        return _get_initial_root_state(self._data, initial, entity_name, self._quaternion_order, self._source)

    def scene_entity_root_velocities(self, entity_name: str) -> tuple[tuple[float, ...], tuple[float, ...]]:
        """Return a named entity's root velocities, defaulting missing vectors to zero.

        Root position, orientation, and quaternion convention are not interpreted by this view.

        Args:
            entity_name: Key below the exported ``scene`` block.

        Returns:
            Linear and angular velocity tuples, each containing three finite values.

        Raises:
            ValueError: The entity is absent or invalid, or a velocity is not a finite three-component vector.

        Example:

        .. code-block:: python

            from isaacsim.robot_motion.policy import PolicyEnvConfig

            configuration = PolicyEnvConfig({"scene": {"object": {"init_state": {"lin_vel": [1, 0, 0]}}}})
            linear, angular = configuration.scene_entity_root_velocities("object")
            print(linear, angular)  # (1.0, 0.0, 0.0) (0.0, 0.0, 0.0)
        """
        initial = self._initial_state(entity_name, required=True)
        return self._root_velocities(entity_name, initial)

    def _initial_state(self, entity_name: str, *, required: bool = False) -> Mapping[str, Any]:
        """Read the initial-state mapping of a validated scene entity.

        Args:
            entity_name: Key below the exported scene block.
            required: Whether the scene entity must exist.

        Returns:
            The initial state, or an empty mapping when it is not configured.

        Raises:
            ValueError: A required entity is missing, or the scene, entity, or initial state is not a mapping.
        """
        entity = _get_scene_entity(self._data, entity_name, self._source, required=required)
        return _get_initial_state(entity, entity_name, self._source)

    def _root_velocities(
        self, entity_name: str, initial: Mapping[str, Any]
    ) -> tuple[tuple[float, ...], tuple[float, ...]]:
        """Resolve the exported velocities from a validated reset block."""
        linear = _vector(initial.get("lin_vel"), 3, "Initial root linear velocity", self._source, entity_name)
        angular = _vector(initial.get("ang_vel"), 3, "Initial root angular velocity", self._source, entity_name)
        return (
            tuple(linear if linear is not None else (0.0, 0.0, 0.0)),
            tuple(angular if angular is not None else (0.0, 0.0, 0.0)),
        )

    def scene_entity_joint_default_state(
        self, entity_name: str, joint_names: Sequence[str]
    ) -> tuple[tuple[float, ...], tuple[float, ...]]:
        """Resolve a named scene entity's default joint state in simulator DOF order.

        Args:
            entity_name: Key below the exported ``scene`` block.
            joint_names: Entity DOF names in simulator order.

        Returns:
            Default joint positions and velocities. A missing entity defaults to zeros.

        Raises:
            ValueError: The scene, entity, or initial-state block is malformed, joint patterns overlap for a joint,
                or a resolved value is nonfinite.

        Example:

        .. code-block:: python

            from isaacsim.robot_motion.policy import PolicyEnvConfig

            configuration = PolicyEnvConfig({
                "scene": {"object": {"init_state": {"joint_pos": {".*": 0.5}}}}
            })
            positions, velocities = configuration.scene_entity_joint_default_state("object", ["hinge"])
            print(positions, velocities)  # (0.5,) (0.0,)
        """
        init_state = self._initial_state(entity_name)
        return (
            tuple(_resolve_per_joint(init_state.get("joint_pos"), 0.0, list(joint_names))),
            tuple(_resolve_per_joint(init_state.get("joint_vel"), 0.0, list(joint_names))),
        )

    def scene_entity_joint_properties(
        self, entity_name: str, joint_names: Sequence[str], *, include_friction: bool = False
    ) -> JointProperties:
        """Resolve a task articulation's exported drive properties.

        Args:
            entity_name: Articulation entry below the scene block.
            joint_names: Simulator joint order for that articulation.
            include_friction: Validate and resolve Newton dry-friction loss; otherwise ignore that metadata.

        Returns:
            Joint defaults, gains, and limits for the task entity.

        Raises:
            ValueError: The entity is absent, or its actuator coverage or a property is invalid.
            NotImplementedError: A selected actuator is not implicit.

        Example:

        .. code-block:: python

            from isaacsim.robot_motion.policy import PolicyEnvConfig

            configuration = PolicyEnvConfig({"scene": {"object": {"actuators": {
                "motor": {"joint_names_expr": ["hinge"], "stiffness": 10, "damping": 1}
            }}}})
            properties = configuration.scene_entity_joint_properties("object", ["hinge"])
            print(properties.stiffness)  # (10.0,)
        """
        return _resolve_joint_properties(
            self._data, entity_name, list(joint_names), self._source, include_friction=include_friction
        )

    @property
    def startup_material_events(self) -> tuple[StartupMaterialEvent, ...]:
        """Return supported startup material events as deterministic midpoint values."""
        result = []
        for event_name, event in (self._data.get("events") or {}).items():
            if (
                not isinstance(event, dict)
                or event.get("mode") != "startup"
                or str(event.get("func") or "").rsplit(":", 1)[-1] != "randomize_rigid_body_material"
            ):
                continue

            params = event.get("params") or {}
            asset = params.get("asset_cfg") or {}
            entity_name = asset.get("name", "robot")
            if not isinstance(entity_name, str) or not entity_name:
                continue

            body_names = asset.get("body_names")
            body_patterns = (body_names,) if isinstance(body_names, str) else tuple(body_names or ())

            def midpoint(key: str, default: tuple[float, float]) -> float:
                bounds = params.get(key) or default
                return 0.5 * (float(bounds[0]) + float(bounds[1]))

            static_friction = midpoint("static_friction_range", (1.0, 1.0))
            dynamic_friction = midpoint("dynamic_friction_range", (1.0, 1.0))
            if params.get("make_consistent"):
                dynamic_friction = min(static_friction, dynamic_friction)
            result.append(
                StartupMaterialEvent(
                    name=str(event_name),
                    entity_name=entity_name,
                    body_patterns=body_patterns,
                    static_friction=static_friction,
                    dynamic_friction=dynamic_friction,
                    restitution=midpoint("restitution_range", (0.0, 0.0)),
                )
            )
        return tuple(result)

    def joint_properties(self, joint_names: Sequence[str], *, include_friction: bool = False) -> JointProperties:
        """Resolve per-joint simulation properties for the named joints.

        Every joint must belong to exactly one actuator group (ValueError otherwise), and a
        pattern-keyed property must cover every joint in its group. Absent stiffness, damping,
        armature, and limits preserve the imported USD values. Explicit actuator classes are
        rejected.

        Args:
            joint_names: Joint names to resolve, in the order required.
            include_friction: Validate and resolve Newton dry-friction loss; otherwise ignore that metadata.

        Returns:
            The resulting :class:`JointProperties`.

        Raises:
            ValueError: The robot entity is absent, or actuator ownership or a joint property is invalid.
            NotImplementedError: A selected actuator is not implicit.

        Example:

        .. code-block:: python

            from isaacsim.robot_motion.policy import PolicyEnvConfig

            configuration = PolicyEnvConfig({"scene": {"robot": {"actuators": {
                "motor": {"joint_names_expr": ["hinge"], "stiffness": 10, "damping": 1}
            }}}})
            properties = configuration.joint_properties(["hinge"])
            print(properties.stiffness)  # (10.0,)
        """
        return self.scene_entity_joint_properties("robot", joint_names, include_friction=include_friction)

    # -- config block access ------------------------------------------------------------------

    def _build_timing(self) -> PhysicsTiming:
        """Extract the simulation timing block.

        Returns:
            The resulting :class:`PhysicsTiming`.

        Raises:
            ValueError: The timing block is missing, malformed, or contains invalid scheduling values.
        """
        try:
            sim = self._data["sim"]
            return PhysicsTiming(
                decimation=self._data["decimation"],
                physics_dt=float(sim["dt"]),
                render_interval=sim.get("render_interval", 1),
            )
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            raise ValueError(f"Invalid policy timing in {self._source!r}: {error}") from error

    def _build_spawn(self) -> SpawnProps:
        """Extract the robot spawn block.

        Returns:
            The resulting :class:`SpawnProps`.

        Raises:
            ValueError: The scene or robot entity is not a mapping.
        """
        robot = _get_scene_entity(self._data, "robot", self._source, required=False)
        spawn = robot.get("spawn") or {}

        return SpawnProps(
            usd_path=spawn.get("usd_path"),
            articulation_props=spawn.get("articulation_props") or {},
            rigid_body_props=spawn.get("rigid_props") or {},
            joint_drive_props=spawn.get("joint_drive_props") or {},
        )
