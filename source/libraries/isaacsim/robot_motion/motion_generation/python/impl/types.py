# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Provides container classes for representing robot states including joints, spatial frames, and typed signals."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
from types import NotImplementedType
from typing import Literal, TypeAlias

import numpy as np
import warp as wp

from ._logging import log


class _LazyFieldUnset(Enum):
    """Lazily-built row slice not yet materialised.

    ``None`` is reserved for a valid materialised state ("no data in this row"), so we
    use a dedicated enum member instead of ``object()`` for clearer static analysis.
    """

    UNSET = auto()


_UNSET: _LazyFieldUnset = _LazyFieldUnset.UNSET

# Row views that may be absent (``None``), not yet built (``_UNSET``), or materialised.
# These aliases are quoted (forward references) because ``wp.array`` is a Warp
# C-extension type whose metaclass does not implement ``__or__``; an unquoted
# ``wp.array | None`` is a runtime assignment expression (``from __future__ import
# annotations`` only defers annotations, not assignment values) and would raise
# ``TypeError`` at import. The string keeps the modern ``|`` syntax for type checkers.
_LazyOptionalWpArray: TypeAlias = "wp.array | None | _LazyFieldUnset"
# Index arrays: always ``wp.array`` once built; ``_UNSET`` until first property read.
_LazyWpIndices: TypeAlias = "wp.array | _LazyFieldUnset"


@dataclass(frozen=True)
class SignalKey:
    """Immutable declaration of a named, typed signal.

    Keys compare equal when their names, dtypes, and shapes match.
    Signal values are Warp arrays shaped ``(1, *shape)``, with a leading robot dimension.

    Args:
        name: Non-empty signal name, unique within a RobotSpec.
        dtype: Warp scalar dtype (boolean, integer, or floating point).
            int and float are normalized to wp.int32 and wp.float32.
        shape: Per-robot dimensions. An empty tuple declares a scalar signal.
            Up to three positive dimensions are supported.

    Raises:
        ValueError: If the name, dtype, or shape is invalid.

    Example:

        .. code-block:: python

            >>> image = SignalKey("wrist_image", dtype=wp.uint8, shape=(3, 224, 224))
            >>> image.shape
            (3, 224, 224)
    """

    #: Signal name within the robot interface.
    name: str
    #: Warp scalar dtype of each value.
    dtype: type
    #: Per-robot dimensions, excluding the leading robot dimension.
    shape: tuple[int, ...] = ()

    def __eq__(self, other: object) -> bool | NotImplementedType:
        """Compare the ordered interface declarations for equality."""
        if self is other:
            return True
        if not isinstance(other, SignalKey):
            return NotImplemented
        return (self.name, self.dtype, self.shape) == (other.name, other.dtype, other.shape)

    def __post_init__(self) -> None:
        """Normalize scalar aliases and validate the signal declaration.

        Raises:
            ValueError: If the signal name, scalar dtype, or payload shape is invalid.
        """
        if self.dtype is int:
            object.__setattr__(self, "dtype", wp.int32)
        elif self.dtype is float:
            object.__setattr__(self, "dtype", wp.float32)
        if not isinstance(self.name, str) or not self.name:
            raise ValueError("Signal name must be a non-empty string.")
        if self.dtype not in (
            wp.bool,
            wp.int8,
            wp.int16,
            wp.int32,
            wp.int64,
            wp.uint8,
            wp.uint16,
            wp.uint32,
            wp.uint64,
            wp.float16,
            wp.float32,
            wp.float64,
        ):
            raise ValueError("Signal dtype must be a Warp boolean, integer, or floating-point scalar type.")
        if (
            not isinstance(self.shape, tuple)
            or len(self.shape) > 3
            or any(type(size) is not int or size <= 0 for size in self.shape)
        ):
            raise ValueError("Signal shape must be a tuple of up to three positive integer dimensions.")


class RobotSpec:
    """Joint, site, and signal declarations shared by states and controllers.

    Names are unique within each space. Properties return copies so callers cannot
    change the interface after constructing controllers. States, controllers, and
    trajectories may use independently constructed specs with identical ordered layouts
    and signal declarations. Signal declaration order does not matter.

    Args:
        joint_space: Ordered joint names. None or an empty list declares no joints.
        site_space: Ordered frame names. None or an empty list declares no sites.
        signals: Signal declarations. None or an empty list declares no signals.

    Raises:
        ValueError: If a space is neither None nor a list of non-empty strings, or contains duplicate names.
        ValueError: If signals is not a list of SignalKey objects with unique names.

    Example:

        .. code-block:: python

            >>> spec = RobotSpec(joint_space=["shoulder", "elbow"], site_space=["tool"])
            >>> state = RobotState(robot_spec=spec)
            >>> state.robot_spec is spec
            True
    """

    def __init__(
        self,
        *,
        joint_space: list[str] | None = None,
        site_space: list[str] | None = None,
        signals: list[SignalKey] | None = None,
    ) -> None:
        joint_space = [] if joint_space is None else joint_space
        site_space = [] if site_space is None else site_space
        for space in (joint_space, site_space):
            if not isinstance(space, list) or any(not isinstance(name, str) or not name for name in space):
                raise ValueError("RobotSpec spaces must be lists of non-empty names.")
            if len(set(space)) != len(space):
                raise ValueError("RobotSpec spaces cannot contain duplicate names.")
        signals = [] if signals is None else signals
        if not isinstance(signals, list) or any(not isinstance(key, SignalKey) for key in signals):
            raise ValueError("signals must be a list of SignalKey objects.")
        if len({key.name for key in signals}) != len(signals):
            raise ValueError("RobotSpec signals cannot contain duplicate names.")
        self.__signals: dict[str, SignalKey] = {key.name: key for key in signals}
        # Keep the internal state immutable using tuples:
        self.__joint_space: tuple[str, ...] = tuple(joint_space)
        self.__site_space: tuple[str, ...] = tuple(site_space)

    def __eq__(self, other: object) -> bool | NotImplementedType:
        """Compare the ordered interface declarations for equality."""
        if self is other:
            return True
        if not isinstance(other, RobotSpec):
            return NotImplemented
        return (
            self.__joint_space == other.__joint_space
            and self.__site_space == other.__site_space
            and self.__signals == other.__signals
        )

    @property
    def joint_space(self) -> list[str]:
        """Joint names in state-array order.

        Returns:
            A copy of the ordered joint names.

        Example:

            .. code-block:: python

                >>> RobotSpec(joint_space=["shoulder", "elbow"]).joint_space
                ['shoulder', 'elbow']
        """
        return list(self.__joint_space)

    @property
    def site_space(self) -> list[str]:
        """Site names in state-array order.

        Returns:
            A copy of the ordered site names.

        Example:

            .. code-block:: python

                >>> RobotSpec(joint_space=[], site_space=["tool"]).site_space
                ['tool']
        """
        return list(self.__site_space)

    @property
    def signals(self) -> dict[str, SignalKey]:
        """Return signal declarations indexed by name.

        Returns:
            A copy of the name-to-key mapping, retaining the original key objects.

        Example:

            .. code-block:: python

                >>> enabled = SignalKey("enabled", dtype=wp.bool)
                >>> RobotSpec(signals=[enabled]).signals["enabled"] is enabled
                True
        """
        return dict(self.__signals)

    def joint_state(
        self,
        *,
        names: list[str] | None = None,
        positions: wp.array | tuple[list[str], wp.array] | None = None,
        velocities: wp.array | tuple[list[str], wp.array] | None = None,
        efforts: wp.array | tuple[list[str], wp.array] | None = None,
        as_robot_state: bool = False,
    ) -> JointState | RobotState:
        """Create joint data using this spec's joint space.

        Shared names apply to every supplied array. Without names, bare arrays
        supply every joint in spec order. Per-field (names, array) tuples allow
        different subsets, but cannot be combined with shared names.
        For strided 2D inputs, pass a contiguous copy such as ``q[:, ::2].contiguous()``.

        Args:
            names: Shared names for all supplied quantities, or None to use spec order.
            positions: Joint positions, optionally paired with joint names.
            velocities: Joint velocities, optionally paired with joint names.
            efforts: Joint efforts, optionally paired with joint names.
            as_robot_state: Wrap the joint data in a RobotState using this spec.

        Returns:
            The JointState, or a RobotState containing it when as_robot_state is True.

        Raises:
            ValueError: If no quantity is supplied, names are unknown or duplicated,
                arrays have invalid shapes or dtypes, or shared names are mixed with per-field names.

        Example:

            .. code-block:: python

                >>> q = wp.array([0.0, 0.5], dtype=wp.float32)
                >>> spec.joint_state(positions=q).position_names
                ['shoulder', 'elbow']
                >>> state = spec.joint_state(
                ...     names=["elbow"], velocities=wp.array([0.1], dtype=wp.float32),
                ...     as_robot_state=True,
                ... )
                >>> state.robot_spec is spec
                True
        """
        if names is not None and any(isinstance(value, tuple) for value in (positions, velocities, efforts)):
            raise ValueError("Shared names cannot be combined with per-field names.")
        names = self.joint_space if names is None else names
        joints = JointState.from_name(
            robot_joint_space=self.joint_space,
            positions=(names, positions) if isinstance(positions, wp.array) else positions,
            velocities=(names, velocities) if isinstance(velocities, wp.array) else velocities,
            efforts=(names, efforts) if isinstance(efforts, wp.array) else efforts,
        )
        return self.state(joints=joints) if as_robot_state else joints

    def spatial_state(
        self,
        *,
        names: list[str] | None = None,
        positions: wp.array | tuple[list[str], wp.array] | None = None,
        orientations: wp.array | tuple[list[str], wp.array] | None = None,
        linear_velocities: wp.array | tuple[list[str], wp.array] | None = None,
        angular_velocities: wp.array | tuple[list[str], wp.array] | None = None,
        forces: wp.array | tuple[list[str], wp.array] | None = None,
        moments: wp.array | tuple[list[str], wp.array] | None = None,
        force_positions: wp.array | tuple[list[str], wp.array] | None = None,
        as_robot_state: bool = False,
    ) -> SpatialState | RobotState:
        """Create spatial data using this spec's site space.

        Shared names apply to every supplied array. Without names, bare arrays
        supply every site in spec order. Per-field (names, array) tuples allow
        different subsets, but cannot be combined with shared names.

        Args:
            names: Shared names for all supplied quantities, or None to use spec order.
            positions: Site positions, optionally paired with site names.
            orientations: Site orientations, optionally paired with site names.
            linear_velocities: Site linear velocities, optionally paired with site names.
            angular_velocities: Site angular velocities, optionally paired with site names.
            forces: Site forces, optionally paired with site names.
            moments: Site moments, optionally paired with site names.
            force_positions: Force application positions, optionally paired with site names.
            as_robot_state: Wrap the spatial data in a RobotState using this spec.

        Returns:
            The SpatialState, or a RobotState containing it when as_robot_state is True.

        Raises:
            ValueError: If no quantity is supplied, names are unknown or duplicated,
                arrays have invalid shapes or dtypes, or shared names are mixed with per-field names.

        Example:

            .. code-block:: python

                >>> state = spec.spatial_state(
                ...     positions=wp.array([[0.1, 0.0, 0.3]], dtype=wp.float32),
                ...     as_robot_state=True,
                ... )
                >>> state.sites.spatial_space
                ['tool']
        """
        quantities = {
            "positions": positions,
            "orientations": orientations,
            "linear_velocities": linear_velocities,
            "angular_velocities": angular_velocities,
            "forces": forces,
            "moments": moments,
            "force_positions": force_positions,
        }
        if names is not None and any(isinstance(value, tuple) for value in quantities.values()):
            raise ValueError("Shared names cannot be combined with per-field names.")
        names = self.site_space if names is None else names
        # Pair bare arrays with the shared names (or all sites in spec order).
        # Existing (names, array) tuples already select their own sites; None means omitted.
        # Pass those through for `SpatialState.from_name` to validate.
        selected_quantities = {
            field: (names, value) if isinstance(value, wp.array) else value for field, value in quantities.items()
        }
        sites = SpatialState.from_name(spatial_space=self.site_space, **selected_quantities)
        return self.state(sites=sites) if as_robot_state else sites

    def state(
        self,
        *,
        joints: JointState | None = None,
        sites: SpatialState | None = None,
        signals: dict[str | SignalKey, wp.array] | None = None,
        **signal_values: wp.array,
    ) -> RobotState:
        """Create a RobotState using this spec and optional substates or signals.

        Signal names resolve to keys declared in this spec. Use the signals mapping
        for names that collide with arguments or contain punctuation. Arrays retain
        their device and are not copied or converted.

        Args:
            joints: Joint data whose full joint space matches this spec.
            sites: Spatial data whose full site space matches this spec.
            signals: Signal values indexed by declared names or SignalKey objects.
            **signal_values: Additional signal values supplied by declared name.

        Returns:
            A RobotState sharing this spec.

        Raises:
            ValueError: If substates do not match this spec, signals are undeclared
                or duplicated, or signal arrays have invalid shapes or dtypes.

        Example:

            .. code-block:: python

                >>> import warp as wp
                >>> q = wp.array([0.0, 0.5], dtype=wp.float32)
                >>> state = spec.state(joints=spec.joint_state(positions=q))
                >>> state.robot_spec is spec
                True
        """
        if signals is not None and not isinstance(signals, dict):
            raise ValueError("signals must be a dictionary of names or SignalKey objects to Warp arrays.")
        resolved_signals = {}
        for values in (signals or {}, signal_values):
            for key, value in values.items():
                if isinstance(key, str):
                    if key not in self.__signals:
                        raise ValueError(f"Signal {key!r} is not declared in the RobotSpec.")
                    key = self.__signals[key]
                if key in resolved_signals:
                    raise ValueError(f"Signal {key.name!r} is supplied more than once.")
                resolved_signals[key] = value
        return RobotState(robot_spec=self, joints=joints, sites=sites, signals=resolved_signals)


class JointState:
    """Container for the state of robot joints.

    Use ``from_name`` or ``from_index`` to build CPU storage. Use this constructor
    when the data already resides on a particular device. Gathered joint values
    stay on the data device; selected index arrays remain on the CPU. A CUDA gather
    runs in order on the current Warp stream and can finish after the property returns.

    Args:
        robot_joint_space: The ordered list of joint names defining the joint space.
        data_array: Pre-allocated data array with shape (3, N) where N is the length of robot_joint_space.
            Row 0 contains positions, row 1 contains velocities, row 2 contains efforts.
        valid_array: Boolean array with shape (3, N) indicating which fields are valid for each joint.

    Raises:
        ValueError: If data_array is not a 2D wp.array with dtype wp.float32.
        ValueError: If valid_array is not a 2D wp.array with dtype wp.bool.
        ValueError: If data_array or valid_array shapes don't match (3, len(robot_joint_space)).
    """

    def __init__(
        self,
        robot_joint_space: list[str],
        data_array: wp.array,
        valid_array: wp.array,
    ) -> None:
        if not isinstance(data_array, wp.array) or not (data_array.dtype is wp.float32) or (data_array.ndim != 2):
            raise ValueError("data_array must be a 2D wp.array with data-type wp.float32")

        if not isinstance(valid_array, wp.array) or not (valid_array.dtype is wp.bool) or (valid_array.ndim != 2):
            raise ValueError("valid_array must be a 2D wp.array with data-type wp.bool")

        if not (data_array.shape == valid_array.shape == (3, len(robot_joint_space))):
            raise ValueError("One of data array or valid array is not correctly sized for this joint-space.")

        if not len(set(robot_joint_space)) == len(robot_joint_space):
            raise ValueError("robot_joint_space is not valid: cannot have duplicated joint names.")

        # Store full matrices, which makes for very efficient combining
        # of JointState objects which are intended for the same robot joint space.
        self.__robot_joint_space = robot_joint_space
        self.__data_array = data_array
        self.__valid_array = valid_array

        # Pre-compute which joints are valid per row once, as numpy index arrays.
        # This avoids repeated valid_array.numpy() + np.where() calls.
        valid_np = valid_array.numpy()
        self.__position_valid_idx = np.where(valid_np[0, :].flatten())[0]
        self.__velocity_valid_idx = np.where(valid_np[1, :].flatten())[0]
        self.__effort_valid_idx = np.where(valid_np[2, :].flatten())[0]

        # Names are cheap (list comprehensions) so we materialise them eagerly.
        self.__position_names = [self.__robot_joint_space[i] for i in self.__position_valid_idx]
        self.__velocity_names = [self.__robot_joint_space[i] for i in self.__velocity_valid_idx]
        self.__effort_names = [self.__robot_joint_space[i] for i in self.__effort_valid_idx]

        # Per-row wp.arrays (data + indices) are built lazily on first property access.
        # The previous eager construction issued an H2D ``wp.from_numpy`` per row
        # (six wp.copy calls per JointState), even when the caller never read the
        # corresponding property — which is the common case for ``efforts`` and for
        # ``velocities`` returned by RmpFlowController.forward().
        self.__valid_positions: _LazyOptionalWpArray = _UNSET
        self.__valid_velocities: _LazyOptionalWpArray = _UNSET
        self.__valid_efforts: _LazyOptionalWpArray = _UNSET
        self.__position_indices: _LazyWpIndices = _UNSET
        self.__velocity_indices: _LazyWpIndices = _UNSET
        self.__effort_indices: _LazyWpIndices = _UNSET

    @classmethod
    def from_name(
        cls,
        robot_joint_space: list[str],
        positions: tuple[list[str], wp.array] | None = None,
        velocities: tuple[list[str], wp.array] | None = None,
        efforts: tuple[list[str], wp.array] | None = None,
    ) -> "JointState":
        """Create a JointState from joint names and data arrays.

        At least one of positions, velocities, or efforts must be provided. Each tuple
        contains a list of joint names and a corresponding warp array of values.

        **Array Shape Support:**
        The data arrays can be either:
        - 1D arrays (shape: ``(N,)``) where N is the number of joints
        - 2D arrays (shape: ``(1, N)``) where the first dimension must be size 1

        Args:
            robot_joint_space: The ordered list of joint names defining the joint space
                of the controlled robot (for example, `Articulation.dof_names`).
            positions: Tuple of (joint_names, position_array) where joint_names is a list
                of joint names and position_array is a 1D or 2D warp array (with first
                dimension size 1) of position values.
            velocities: Tuple of (joint_names, velocity_array) where joint_names is a list
                of joint names and velocity_array is a 1D or 2D warp array (with first
                dimension size 1) of velocity values.
            efforts: Tuple of (joint_names, effort_array) where joint_names is a list
                of joint names and effort_array is a 1D or 2D warp array (with first
                dimension size 1) of effort values.

        Returns:
            A JointState instance with the provided joint data.

        Raises:
            ValueError: If all of positions, velocities, and efforts are None.
            ValueError: If any provided array is not a 1D or 2D warp array of float types.
            ValueError: If a 2D array is provided and the first dimension is not size 1.
            ValueError: If any provided array has length less than 1.
            ValueError: If the first element of any tuple is not a list of joint names.
            ValueError: If any array length doesn't match its corresponding name list length.
            ValueError: If any joint names are duplicated.
            ValueError: If any joint names are not in the robot_joint_space.

        Example:
            .. code-block:: python

                # Direct usage with Articulation (no flatten/reshape needed):
                robot_joint_space = articulation.dof_names
                joint_state = JointState.from_name(
                    robot_joint_space=robot_joint_space,
                    positions=(robot_joint_space, articulation.get_dof_positions()),
                    velocities=(robot_joint_space, articulation.get_dof_velocities()),
                )

                # Or with 1D arrays:
                positions_1d = wp.array([0.0, 1.0, 2.0], dtype=wp.float32)
                joint_state = JointState.from_name(
                    robot_joint_space=["joint_0", "joint_1", "joint_2"],
                    positions=(["joint_0", "joint_1", "joint_2"], positions_1d),
                )
        """
        if (positions is None) and (velocities is None) and (efforts is None):
            raise ValueError("One of positions, velocities, or efforts must be defined.")

        for vector_tuple in [positions, velocities, efforts]:
            if vector_tuple is None:
                continue

            names, vector = vector_tuple

            if not isinstance(vector, wp.array):
                raise ValueError("All defined [positions, velocities, efforts] must be 1D-warp arrays of float-types.")

            if vector.ndim == 2:
                if vector.shape[0] != 1:
                    raise ValueError(
                        "All defined [positions, velocities, efforts] must only be defined for a single robot."
                    )
                # flatten the array:
                vector = vector.reshape([-1])

            # Enforce that these are warp array inputs:
            if (vector.ndim != 1) or (  # can still occur if non-2D array passed in.
                vector.dtype not in (wp.float32, wp.float64, float)
            ):
                raise ValueError("All defined [positions, velocities, efforts] must be 1D-warp arrays of float-types.")

            if len(vector) < 1:
                raise ValueError("Any defined [positions, velocities, efforts] must have at least len of 1.")

            if not isinstance(names, list):
                raise ValueError(
                    f"Expected a list of joint names as the first element of the tuple, but got {type(names).__name__}."
                )

            if len(vector) != len(names):
                raise ValueError(
                    "Any defined [positions, velocities, efforts] must have the same length as their corresponding "
                    "name list"
                )

            if len(set(names)) != len(names):
                raise ValueError("Joint names must all be unique.")

            if not (set(names).issubset(robot_joint_space)):
                raise ValueError("All joint names must be in the robot joint space.")

        # all inputs are valid, construct the joint-data and valid-arrays:
        # create full-sized warp array for the joint-data based on the joint-space
        # described by the robot_joint_space:
        n_joint_dims = len(robot_joint_space)
        joint_name_to_index = {name: idx for idx, name in enumerate(robot_joint_space)}

        # Storing on the CPU since we often have to do indexing operations.
        data = wp.zeros(shape=[3, n_joint_dims], dtype=wp.float32, device="cpu")
        valid = wp.zeros(shape=[3, n_joint_dims], dtype=wp.bool, device="cpu")

        for i, vector_tuple in enumerate([positions, velocities, efforts]):
            if vector_tuple is not None:
                joint_names, joint_data = vector_tuple
                joint_data = joint_data.numpy()
                joint_indices = [joint_name_to_index[name] for name in joint_names]
                data.numpy()[i, joint_indices] = joint_data
                valid.numpy()[i, joint_indices] = True

        return cls(robot_joint_space, data, valid)

    @classmethod
    def from_index(
        cls,
        robot_joint_space: list[str],
        positions: tuple[wp.array, wp.array] | None = None,
        velocities: tuple[wp.array, wp.array] | None = None,
        efforts: tuple[wp.array, wp.array] | None = None,
    ) -> "JointState":
        """Create a JointState from joint indices and data arrays.

        At least one of positions, velocities, or efforts must be provided. Each tuple
        contains a 1D warp array of joint indices and a corresponding warp array of values.

        **Array Shape Support:**
        The data arrays can be either:
        - 1D arrays (shape: ``(N,)``) where N is the number of joints
        - 2D arrays (shape: ``(1, N)``) where the first dimension must be size 1

        Args:
            robot_joint_space: The ordered list of joint names defining the joint space.
            positions: Tuple of (indices, position_array) where indices is a 1D warp array
                of joint indices and position_array is a 1D or 2D warp array (with first
                dimension size 1) of position values.
            velocities: Tuple of (indices, velocity_array) where indices is a 1D warp array
                of joint indices and velocity_array is a 1D or 2D warp array (with first
                dimension size 1) of velocity values.
            efforts: Tuple of (indices, effort_array) where indices is a 1D warp array
                of joint indices and effort_array is a 1D or 2D warp array (with first
                dimension size 1) of effort values.

        Returns:
            A JointState instance with the provided joint data.

        Raises:
            ValueError: If all of positions, velocities, and efforts are None.
            ValueError: If any provided data array is not a 1D or 2D warp array of float types.
            ValueError: If a 2D array is provided and the first dimension is not size 1.
            ValueError: If any provided indices array is not a 1D warp array of int types.
            ValueError: If any provided array has length less than 1.
            ValueError: If any index is out of range for the robot_joint_space.
            ValueError: If any index values are duplicated.
            ValueError: If any array length doesn't match its corresponding index array length.

        Example:
            .. code-block:: python

                # Direct usage with Articulation (no flatten/reshape needed):
                robot_joint_space = articulation.dof_names
                dof_indices = wp.array([0, 1, 2], dtype=wp.int32)
                joint_state = JointState.from_index(
                    robot_joint_space=robot_joint_space,
                    positions=(dof_indices, articulation.get_dof_positions()),
                    velocities=(dof_indices, articulation.get_dof_velocities()),
                )

                # Or with 1D arrays:
                indices = wp.array([0, 1, 2], dtype=wp.int32)
                positions_1d = wp.array([0.0, 1.0, 2.0], dtype=wp.float32)
                joint_state = JointState.from_index(
                    robot_joint_space=["joint_0", "joint_1", "joint_2"],
                    positions=(indices, positions_1d),
                )
        """
        if (positions is None) and (velocities is None) and (efforts is None):
            raise ValueError("One of positions, velocities, or efforts must be defined.")

        for vector_tuple in [positions, velocities, efforts]:
            if vector_tuple is None:
                continue

            indices, vector = vector_tuple

            if not isinstance(vector, wp.array):
                raise ValueError("All defined [positions, velocities, efforts] must be 1D-warp arrays of float-types.")

            if vector.ndim == 2:
                if vector.shape[0] != 1:
                    raise ValueError(
                        "All defined [positions, velocities, efforts] must only be defined for a single robot."
                    )
                # flatten the array:
                vector = vector.reshape([-1])

            # Enforce that these are warp array inputs:
            if (vector.ndim != 1) or (  # can still occur if non-2D array passed in.
                vector.dtype not in (wp.float32, wp.float64, float)
            ):
                raise ValueError("All defined [positions, velocities, efforts] must be 1D-warp arrays of float-types.")

            if len(vector) < 1:
                raise ValueError("Any defined [positions, velocities, efforts] must have at least len of 1.")

            if not isinstance(indices, wp.array) or (indices.ndim != 1) or (indices.dtype not in (wp.int32, int)):
                raise ValueError(
                    "All defined [positions, velocities, efforts] indices must be 1D-warp arrays of int types."
                )

            if (indices.numpy() < 0).any() or (indices.numpy() >= len(robot_joint_space)).any():
                raise ValueError(
                    "All indices must be greater than or equal to 0 and less than the length of the robot joint space."
                )

            if len(set(indices.numpy())) != len(indices):
                raise ValueError("Index values must all be unique.")

            if len(vector) != len(indices):
                raise ValueError(
                    "Any defined [positions, velocities, efforts] must have the same length as their corresponding "
                    "index list."
                )

        # all inputs are valid, construct the joint-data and valid-arrays:
        # create full-sized warp array for the joint-data based on the joint-space
        # described by the robot_joint_space:
        n_joint_dims = len(robot_joint_space)

        # Storing on the CPU since we often have to do indexing operations.
        data = wp.zeros(shape=[3, n_joint_dims], dtype=wp.float32, device="cpu")
        valid = wp.zeros(shape=[3, n_joint_dims], dtype=wp.bool, device="cpu")

        for i, vector_tuple in enumerate([positions, velocities, efforts]):
            if vector_tuple is not None:
                joint_indices, joint_data = vector_tuple
                joint_data = joint_data.numpy()
                data.numpy()[i, joint_indices.numpy()] = joint_data
                valid.numpy()[i, joint_indices.numpy()] = True

        return cls(robot_joint_space, data, valid)

    @property
    def robot_joint_space(self) -> list[str]:
        """List of joints defining the joint-space of this JointState.

        Returns:
            The ordered list of joint names defining the joint space.
        """
        return self.__robot_joint_space

    @property
    def position_names(self) -> list[str]:
        """List of joint names that have valid positions.

        Returns:
            The list of joint names with valid position data.
        """
        return self.__position_names

    @property
    def position_indices(self) -> wp.array:
        """List of joint indices that have valid positions.

        Returns:
            A 1D warp array of joint indices with valid position data.
        """
        if self.__position_indices is _UNSET:
            self.__position_indices = self.__build_indices_array(self.__position_valid_idx)
        return self.__position_indices

    @property
    def positions(self) -> wp.array | None:
        """Valid positions as a warp array.

        Returns:
            A 1D warp array containing position values for joints with valid positions.
            Returns None if no positions are valid.
        """
        if self.__valid_positions is _UNSET:
            self.__valid_positions = self.__build_data_array(row=0, valid_idx=self.__position_valid_idx)
        return self.__valid_positions

    @property
    def velocity_names(self) -> list[str]:
        """List of joint names that have valid velocities.

        Returns:
            The list of joint names with valid velocity data.
        """
        return self.__velocity_names

    @property
    def velocity_indices(self) -> wp.array:
        """List of joint indices that have valid velocities.

        Returns:
            A 1D warp array of joint indices with valid velocity data.
        """
        if self.__velocity_indices is _UNSET:
            self.__velocity_indices = self.__build_indices_array(self.__velocity_valid_idx)
        return self.__velocity_indices

    @property
    def velocities(self) -> wp.array | None:
        """Valid velocities as a warp array.

        Returns:
            A 1D warp array containing velocity values for joints with valid velocities.
            Returns None if no velocities are valid.
        """
        if self.__valid_velocities is _UNSET:
            self.__valid_velocities = self.__build_data_array(row=1, valid_idx=self.__velocity_valid_idx)
        return self.__valid_velocities

    @property
    def effort_names(self) -> list[str]:
        """List of joint names that have valid efforts.

        Returns:
            The list of joint names with valid effort data.
        """
        return self.__effort_names

    @property
    def effort_indices(self) -> wp.array:
        """List of joint indices that have valid efforts.

        Returns:
            A 1D warp array containing the indices of joints with valid efforts.
        """
        if self.__effort_indices is _UNSET:
            self.__effort_indices = self.__build_indices_array(self.__effort_valid_idx)
        return self.__effort_indices

    @property
    def efforts(self) -> wp.array | None:
        """Valid efforts as a warp array.

        Returns:
            A 1D warp array containing effort values for joints with valid efforts.
            Returns None if no efforts are valid.
        """
        if self.__valid_efforts is _UNSET:
            self.__valid_efforts = self.__build_data_array(row=2, valid_idx=self.__effort_valid_idx)
        return self.__valid_efforts

    @property
    def data_array(self) -> wp.array:
        """Full data array.

        Returns:
            A 2D warp array with shape (3, N) where N is the length of robot_joint_space.
            Row 0 contains positions, row 1 contains velocities, row 2 contains efforts.
        """
        return self.__data_array

    @property
    def valid_array(self) -> wp.array:
        """Valid flags array.

        Returns:
            A 2D boolean warp array with shape (3, N) indicating which fields are valid
            for each joint. Row 0 corresponds to positions, row 1 to velocities, row 2 to efforts.
        """
        return self.__valid_array

    def __build_indices_array(self, valid_idx: np.ndarray) -> wp.array:
        """Wrap a numpy index array as a CPU wp.array without an H2D copy.

        ``wp.array(np_data, copy=False, device="cpu")`` references the numpy buffer
        directly via ``_init_from_ptr`` and skips the ``warp.copy`` call that
        ``wp.from_numpy`` would otherwise issue. The returned array is read-only in
        practice — callers that mutate it would alias ``valid_idx`` — but the
        existing API treats these arrays as immutable views.

        Args:
            valid_idx: Numpy array of valid joint indices.

        Returns:
            A 1D CPU Warp array view of ``valid_idx`` with int32 elements.
        """
        # ``_init_from_data`` will run ``np.asarray(valid_idx, dtype=np.int32)``
        # internally, performing the int64->int32 conversion if needed (without
        # invoking ``wp.copy``).
        return wp.array(valid_idx, dtype=wp.int32, copy=False, device="cpu")

    def __build_data_array(self, row: int, valid_idx: np.ndarray) -> wp.array | None:
        """Gather selected joint values on their original device.

        Args:
            row: Row in ``self.__data_array`` to gather from.
            valid_idx: Numpy array of valid joint indices to gather.

        Returns:
            A 1D Warp array on the data device containing the selected data values, or None if
            ``valid_idx`` is empty.
        """
        if len(valid_idx) == 0:
            return None
        if self.__data_array.device.is_cuda:
            device = self.__data_array.device
            indices = wp.array(valid_idx, dtype=wp.int32, device=device)
            values = wp.empty(len(valid_idx), dtype=wp.float32, device=device)
            wp.copy(values, wp.indexedarray(self.__data_array[row], indices))
            return values
        # ``self.__data_array`` is built CPU-resident in ``from_name`` / ``from_index``,
        # so ``.numpy()`` is a zero-copy view of the underlying buffer. Fancy-indexing
        # produces a new contiguous numpy array; wrapping it with ``copy=False``
        # avoids a redundant ``wp.copy`` for the second hop.
        slice_np = self.__data_array.numpy()[row, valid_idx]
        return wp.array(slice_np, dtype=wp.float32, copy=False, device="cpu")

    def _update_data_in_place(self, positions_np: "np.ndarray | None", velocities_np: "np.ndarray | None") -> None:
        """Update position and velocity data in-place, invalidating cached property values.

        Intended for hot-path use with pre-allocated JointState objects built via the
        direct constructor. Avoids the full allocation cost of ``from_name()`` — no new
        ``wp.zeros`` arrays, no validation, no index recomputation. Cached ``positions``
        / ``velocities`` wp.arrays are invalidated and rebuilt lazily on next access
        (and skipped entirely when never read).

        Args:
            positions_np: New position values as a numpy array whose length equals
                ``len(position_names)``, written into the valid position slots.
                Pass ``None`` to leave positions unchanged.
            velocities_np: New velocity values as a numpy array whose length equals
                ``len(velocity_names)``.  Pass ``None`` to leave velocities unchanged.

        Raises:
            ValueError: The joint data is not on the CPU, so a host write would not reach it.
        """
        if not self.__data_array.device.is_cpu:
            raise ValueError(
                f"In-place host updates require CPU joint data; this state's data is on {self.__data_array.device}."
            )
        data_np = self.__data_array.numpy()
        if positions_np is not None:
            data_np[0, self.__position_valid_idx] = positions_np
            self.__valid_positions = _UNSET
        if velocities_np is not None:
            data_np[1, self.__velocity_valid_idx] = velocities_np
            self.__valid_velocities = _UNSET


class SpatialState:
    """Container for poses, twists, forces, moments, and force application positions.

    A spatial state represents the pose (position and orientation), twist (linear and angular
    velocities), forces, moments, and force application positions of a set of frames. This can be
    used for robot links, sites (tool frames), or any other frames of interest.

    The from_name and from_index constructors require at least one quantity.
    Quantities may cover different subsets of sites and are independently valid.

    User should almost never call this constructor directly. Instead, use the from_name or from_index methods.

    Args:
        spatial_space: The ordered list of frame names (e.g., link names or site names).
        position_data: Pre-allocated position data array with shape (N, 3).
        linear_velocity_data: Pre-allocated linear velocity data array with shape (N, 3).
        orientation_data: Pre-allocated orientation data array with shape (N, 4).
        angular_velocity_data: Pre-allocated angular velocity data array with shape (N, 3).
        force_data: Pre-allocated force array with shape (N, 3).
        moment_data: Pre-allocated moment array with shape (N, 3).
        force_position_data: Pre-allocated force application positions with shape (N, 3).
        valid_array: Boolean array with shape (N, 7). Columns are position,
            orientation, linear velocity, angular velocity, force, moment, and
            force application position.

    Raises:
        ValueError: If spatial_space contains duplicate frame names.
        ValueError: If a data array is not a 2D float32 Warp array with one row per
            frame and three columns (four for orientations).
        ValueError: If valid_array is not a boolean Warp array with shape (N, 7).

    Example:

    .. code-block:: python

        >>> import warp as wp
        >>> from isaacsim.robot_motion.motion_generation import RobotSpec

        >>> spec = RobotSpec(site_space=["tool"])
        >>> sites = spec.spatial_state(
        ...     forces=wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu"),
        ...     moments=wp.array([[0.0, 0.0, 2.0]], dtype=wp.float32, device="cpu"),
        ...     force_positions=wp.array([[0.0, 0.25, 0.0]], dtype=wp.float32, device="cpu"),
        ... )
        >>> pose_only = spec.spatial_state(
        ...     positions=wp.array([[0.0, 0.0, 0.0]], dtype=wp.float32, device="cpu"),
        ... )
    """

    def __init__(
        self,
        spatial_space: list[str],
        position_data: wp.array,
        linear_velocity_data: wp.array,
        orientation_data: wp.array,
        angular_velocity_data: wp.array,
        force_data: wp.array,
        moment_data: wp.array,
        force_position_data: wp.array,
        valid_array: wp.array,
    ) -> None:

        if not len(set(spatial_space)) == len(spatial_space):
            raise ValueError("spatial_space is not valid: cannot have duplicated reference frame names.")

        for name, data, width in (
            ("position_data", position_data, 3),
            ("linear_velocity_data", linear_velocity_data, 3),
            ("orientation_data", orientation_data, 4),
            ("angular_velocity_data", angular_velocity_data, 3),
            ("force_data", force_data, 3),
            ("moment_data", moment_data, 3),
            ("force_position_data", force_position_data, 3),
        ):
            if (
                not isinstance(data, wp.array)
                or data.dtype is not wp.float32
                or data.shape != (len(spatial_space), width)
            ):
                raise ValueError(f"{name} must be a float32 Warp array with shape (N, {width}).")
        if (
            not isinstance(valid_array, wp.array)
            or valid_array.dtype is not wp.bool
            or valid_array.shape != (len(spatial_space), 7)
        ):
            raise ValueError("valid_array must be a boolean Warp array with shape (N, 7).")

        self.__spatial_space = spatial_space
        self.__position_data = position_data
        self.__linear_velocity_data = linear_velocity_data
        self.__orientation_data = orientation_data
        self.__angular_velocity_data = angular_velocity_data
        self.__valid_array = valid_array
        self.__force_data = force_data
        self.__moment_data = moment_data
        self.__force_position_data = force_position_data

        # Pre-compute which frames are valid per dimension once. ``valid_array`` is
        # built CPU-resident inside ``from_name`` / ``from_index`` so ``.numpy()`` is
        # a zero-copy view; fancy column reads + ``np.where`` then run purely on the
        # host without any wp.copy traffic.
        valid_np = valid_array.numpy()
        self.__position_valid_idx = np.where(valid_np[:, 0].flatten())[0]
        self.__orientation_valid_idx = np.where(valid_np[:, 1].flatten())[0]
        self.__linear_velocity_valid_idx = np.where(valid_np[:, 2].flatten())[0]
        self.__angular_velocity_valid_idx = np.where(valid_np[:, 3].flatten())[0]
        self.__force_valid_idx = np.where(valid_np[:, 4])[0]
        self.__moment_valid_idx = np.where(valid_np[:, 5])[0]
        self.__force_position_valid_idx = np.where(valid_np[:, 6])[0]

        # Names are cheap (list comprehensions) so we materialise them eagerly.
        self.__position_names = [self.__spatial_space[i] for i in self.__position_valid_idx]
        self.__orientation_names = [self.__spatial_space[i] for i in self.__orientation_valid_idx]
        self.__linear_velocity_names = [self.__spatial_space[i] for i in self.__linear_velocity_valid_idx]
        self.__angular_velocity_names = [self.__spatial_space[i] for i in self.__angular_velocity_valid_idx]
        self.__force_names = [self.__spatial_space[i] for i in self.__force_valid_idx]
        self.__moment_names = [self.__spatial_space[i] for i in self.__moment_valid_idx]
        self.__force_position_names = [self.__spatial_space[i] for i in self.__force_position_valid_idx]

        # Per-dimension wp.arrays (data + indices) are built lazily on first property
        # access. The previous eager construction issued an H2D ``wp.from_numpy``
        # per dimension (up to eight wp.copy calls per SpatialState) — wasteful for
        # benchmark workloads where ``*_indices`` are typically never read and
        # ``positions`` / ``orientations`` are immediately re-downloaded via
        # ``.numpy()`` by the consumer.
        self.__valid_positions: _LazyOptionalWpArray = _UNSET
        self.__valid_orientations: _LazyOptionalWpArray = _UNSET
        self.__valid_linear_velocities: _LazyOptionalWpArray = _UNSET
        self.__valid_angular_velocities: _LazyOptionalWpArray = _UNSET
        self.__position_indices: _LazyWpIndices = _UNSET
        self.__orientation_indices: _LazyWpIndices = _UNSET
        self.__linear_velocity_indices: _LazyWpIndices = _UNSET
        self.__angular_velocity_indices: _LazyWpIndices = _UNSET
        self.__valid_forces: _LazyOptionalWpArray = _UNSET
        self.__valid_moments: _LazyOptionalWpArray = _UNSET
        self.__valid_force_positions: _LazyOptionalWpArray = _UNSET
        self.__force_indices: _LazyWpIndices = _UNSET
        self.__moment_indices: _LazyWpIndices = _UNSET
        self.__force_position_indices: _LazyWpIndices = _UNSET

    @classmethod
    def from_name(
        cls,
        spatial_space: list[str],
        positions: tuple[list[str], wp.array] | None = None,
        orientations: tuple[list[str], wp.array] | None = None,
        linear_velocities: tuple[list[str], wp.array] | None = None,
        angular_velocities: tuple[list[str], wp.array] | None = None,
        forces: tuple[list[str], wp.array] | None = None,
        moments: tuple[list[str], wp.array] | None = None,
        force_positions: tuple[list[str], wp.array] | None = None,
    ) -> SpatialState:
        """Create a SpatialState from frame names and data arrays.

        At least one pose, velocity, force, moment, or force application position
        quantity must be provided. Each tuple contains a list of frame names and a corresponding
        2D warp array of values.

        Args:
            spatial_space: The ordered list of frame names (e.g., link names or site names).
            positions: Tuple of (frame_names, position_array) where frame_names is a list
                of frame names and position_array is a 2D warp array with shape (N, 3).
            orientations: Tuple of (frame_names, orientation_array) where frame_names is a list
                of frame names and orientation_array is a 2D warp array with shape (N, 4).
            linear_velocities: Tuple of (frame_names, velocity_array) where frame_names is a list
                of frame names and velocity_array is a 2D warp array with shape (N, 3).
            angular_velocities: Tuple of (frame_names, angular_velocity_array) where frame_names
                is a list of frame names and angular_velocity_array is a 2D warp array with shape (N, 3).
            forces: Tuple of (frame_names, force_array), with array shape (N, 3).
            moments: Tuple of (frame_names, moment_array), with array shape (N, 3).
            force_positions: Tuple of (frame_names, position_array), with array shape (N, 3),
                containing force application positions.

        Returns:
            A SpatialState instance with the provided frame data.

        Raises:
            ValueError: If all quantities are None.
            ValueError: If any provided array is not a 2D warp array of float types.
            ValueError: If any provided array has shape[0] less than 1.
            ValueError: If the first element of any tuple is not a list of frame names.
            ValueError: If any array shape[0] doesn't match its corresponding name list length.
            ValueError: If any frame names are duplicated.
            ValueError: If any frame names are not in the spatial_space.
            ValueError: If positions, linear_velocities, or angular_velocities has shape[1] != 3.
            ValueError: If orientations has shape[1] != 4.
            ValueError: If forces, moments, or force_positions has shape[1] != 3.
        """
        quantities = (
            ("positions", positions, 3),
            ("orientations", orientations, 4),
            ("linear_velocities", linear_velocities, 3),
            ("angular_velocities", angular_velocities, 3),
            ("forces", forces, 3),
            ("moments", moments, 3),
            ("force_positions", force_positions, 3),
        )
        if all(quantity is None for _, quantity, _ in quantities):
            raise ValueError("At least one spatial quantity must be defined.")

        for field_name, quantity, width in quantities:
            if quantity is None:
                continue

            names, vector = quantity

            # Enforce that these are warp array inputs:
            if (
                not isinstance(vector, wp.array)
                or (vector.ndim != 2)
                or (vector.dtype not in (wp.float32, wp.float64, float))
            ):
                raise ValueError("Any supplied spatial quantity must be a 2D Warp array of float types.")

            if vector.shape[0] < 1:
                raise ValueError("Any supplied spatial quantity must have shape[0] >= 1")

            if not isinstance(names, list):
                raise ValueError(
                    f"Expected a list of frame names as the first element of the tuple, but got {type(names).__name__}."
                )

            if len(set(names)) != len(names):
                raise ValueError("Reference frame names must all be unique.")

            if vector.shape[0] != len(names):
                raise ValueError(
                    "Any supplied spatial quantity must have the same length as its corresponding names list."
                )

            if not (set(names).issubset(spatial_space)):
                raise ValueError("All frame names must be in the spatial space.")

            if vector.shape[1] != width:
                raise ValueError(f"{field_name} data array must have shape[1] == {width}.")

        # Allocate full-space storage and validity flags for all quantities.
        n_frames = len(spatial_space)
        frame_name_to_index = {name: idx for idx, name in enumerate(spatial_space)}
        position_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        linear_velocity_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        orientation_data = wp.zeros(shape=[n_frames, 4], dtype=wp.float32, device="cpu")
        angular_velocity_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        force_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        moment_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        force_position_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        valid = wp.zeros(shape=[n_frames, 7], dtype=wp.bool, device="cpu")

        for column, quantity, data in (
            (0, positions, position_data),
            (1, orientations, orientation_data),
            (2, linear_velocities, linear_velocity_data),
            (3, angular_velocities, angular_velocity_data),
            (4, forces, force_data),
            (5, moments, moment_data),
            (6, force_positions, force_position_data),
        ):
            if quantity is not None:
                selection, values = quantity
                indices = [frame_name_to_index[name] for name in selection]
                data.numpy()[indices, :] = values.numpy()
                valid.numpy()[indices, column] = True

        return cls(
            spatial_space,
            position_data,
            linear_velocity_data,
            orientation_data,
            angular_velocity_data,
            force_data,
            moment_data,
            force_position_data,
            valid,
        )

    @classmethod
    def from_index(
        cls,
        spatial_space: list[str],
        positions: tuple[wp.array, wp.array] | None = None,
        orientations: tuple[wp.array, wp.array] | None = None,
        linear_velocities: tuple[wp.array, wp.array] | None = None,
        angular_velocities: tuple[wp.array, wp.array] | None = None,
        forces: tuple[wp.array, wp.array] | None = None,
        moments: tuple[wp.array, wp.array] | None = None,
        force_positions: tuple[wp.array, wp.array] | None = None,
    ) -> SpatialState:
        """Create a SpatialState from frame indices and data arrays.

        At least one pose, velocity, force, moment, or force application position
        quantity must be provided. Each tuple contains a 1D warp array of frame indices and a
        corresponding 2D warp array of values.

        Args:
            spatial_space: The ordered list of frame names (e.g., link names or site names).
            positions: Tuple of (indices, position_array) where indices is a 1D warp array
                of frame indices and position_array is a 2D warp array with shape (N, 3).
            orientations: Tuple of (indices, orientation_array) where indices is a 1D warp array
                of frame indices and orientation_array is a 2D warp array with shape (N, 4).
            linear_velocities: Tuple of (indices, velocity_array) where indices is a 1D warp array
                of frame indices and velocity_array is a 2D warp array with shape (N, 3).
            angular_velocities: Tuple of (indices, angular_velocity_array) where indices is a 1D
                warp array of frame indices and angular_velocity_array is a 2D warp array with shape (N, 3).
            forces: Tuple of (indices, force_array), with array shape (N, 3).
            moments: Tuple of (indices, moment_array), with array shape (N, 3).
            force_positions: Tuple of (indices, position_array), with array shape (N, 3),
                containing force application positions.

        Returns:
            A SpatialState instance with the provided frame data.

        Raises:
            ValueError: If all quantities are None.
            ValueError: If any provided data array is not a 2D warp array of float types.
            ValueError: If any provided indices array is not a 1D warp array of int types.
            ValueError: If any provided array has shape[0] less than 1.
            ValueError: If any index is out of range for the spatial_space.
            ValueError: If any index values are duplicated.
            ValueError: If any array shape[0] doesn't match its corresponding index array length.
            ValueError: If positions, linear_velocities, or angular_velocities has shape[1] != 3.
            ValueError: If orientations has shape[1] != 4.
            ValueError: If forces, moments, or force_positions has shape[1] != 3.
        """
        quantities = (
            ("positions", positions, 3),
            ("orientations", orientations, 4),
            ("linear_velocities", linear_velocities, 3),
            ("angular_velocities", angular_velocities, 3),
            ("forces", forces, 3),
            ("moments", moments, 3),
            ("force_positions", force_positions, 3),
        )
        if all(quantity is None for _, quantity, _ in quantities):
            raise ValueError("At least one spatial quantity must be defined.")

        for field_name, quantity, width in quantities:
            if quantity is None:
                continue

            indices, vector = quantity

            # Enforce that these are warp array inputs:
            if (
                not isinstance(vector, wp.array)
                or (vector.ndim != 2)
                or (vector.dtype not in (wp.float32, wp.float64, float))
            ):
                raise ValueError("Any supplied spatial quantity must be a 2D Warp array of float types.")

            if vector.shape[0] < 1:
                raise ValueError("Any supplied spatial quantity must have shape[0] >= 1")

            if not isinstance(indices, wp.array) or (indices.ndim != 1) or (indices.dtype not in (wp.int32, int)):
                raise ValueError("All supplied spatial quantity indices must be 1D Warp arrays of int types.")

            if (indices.numpy() < 0).any() or (indices.numpy() >= len(spatial_space)).any():
                raise ValueError(
                    "All indices must be greater than or equal to 0 and less than the length of the spatial space."
                )

            if len(set(indices.numpy())) != len(indices):
                raise ValueError("Index values must all be unique.")

            if vector.shape[0] != len(indices):
                raise ValueError(
                    "Any supplied spatial quantity must have the same length as its corresponding indices list."
                )

            if vector.shape[1] != width:
                raise ValueError(f"{field_name} data array must have shape[1] == {width}.")

        # Allocate full-space storage and validity flags for all quantities.
        n_frames = len(spatial_space)
        position_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        linear_velocity_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        orientation_data = wp.zeros(shape=[n_frames, 4], dtype=wp.float32, device="cpu")
        angular_velocity_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        force_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        moment_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        force_position_data = wp.zeros(shape=[n_frames, 3], dtype=wp.float32, device="cpu")
        valid = wp.zeros(shape=[n_frames, 7], dtype=wp.bool, device="cpu")

        for column, quantity, data in (
            (0, positions, position_data),
            (1, orientations, orientation_data),
            (2, linear_velocities, linear_velocity_data),
            (3, angular_velocities, angular_velocity_data),
            (4, forces, force_data),
            (5, moments, moment_data),
            (6, force_positions, force_position_data),
        ):
            if quantity is not None:
                selection, values = quantity
                indices = selection.numpy()
                data.numpy()[indices, :] = values.numpy()
                valid.numpy()[indices, column] = True

        return cls(
            spatial_space,
            position_data,
            linear_velocity_data,
            orientation_data,
            angular_velocity_data,
            force_data,
            moment_data,
            force_position_data,
            valid,
        )

    @property
    def spatial_space(self) -> list[str]:
        """List of frame names.

        Returns:
            The ordered list of frame names defining the spatial space.
        """
        return self.__spatial_space

    @property
    def position_names(self) -> list[str]:
        """List of frame names that have valid positions.

        Returns:
            The list of frame names that have valid positions.
        """
        return self.__position_names

    @property
    def position_indices(self) -> wp.array:
        """List of frame indices that have valid positions.

        Returns:
            A 1D warp array of frame indices that have valid positions.
        """
        if self.__position_indices is _UNSET:
            self.__position_indices = self.__build_indices_array(self.__position_valid_idx)
        return self.__position_indices

    @property
    def positions(self) -> wp.array | None:
        """Valid positions as a warp array.

        Returns:
            A 2D warp array with shape (N, 3) containing position values for frames with valid
            positions. Returns None if no positions are valid.
        """
        if self.__valid_positions is _UNSET:
            self.__valid_positions = self.__build_data_array(self.__position_data, self.__position_valid_idx)
        return self.__valid_positions

    @property
    def orientation_names(self) -> list[str]:
        """List of frame names that have valid orientations.

        Returns:
            The list of frame names that have valid orientations.
        """
        return self.__orientation_names

    @property
    def orientation_indices(self) -> wp.array:
        """List of frame indices that have valid orientations.

        Returns:
            A 1D warp array of frame indices that have valid orientations.
        """
        if self.__orientation_indices is _UNSET:
            self.__orientation_indices = self.__build_indices_array(self.__orientation_valid_idx)
        return self.__orientation_indices

    @property
    def orientations(self) -> wp.array | None:
        """Valid orientations as a warp array.

        Returns:
            A 2D warp array with shape (N, 4) containing orientation values (quaternions) for
            frames with valid orientations. Returns None if no orientations are valid.
        """
        if self.__valid_orientations is _UNSET:
            self.__valid_orientations = self.__build_data_array(self.__orientation_data, self.__orientation_valid_idx)
        return self.__valid_orientations

    @property
    def linear_velocity_names(self) -> list[str]:
        """List of frame names that have valid linear velocities.

        Returns:
            The list of frame names that have valid linear velocities.
        """
        return self.__linear_velocity_names

    @property
    def linear_velocity_indices(self) -> wp.array:
        """List of frame indices that have valid linear velocities.

        Returns:
            A 1D Warp array containing the indices of frames with valid linear velocities.
        """
        if self.__linear_velocity_indices is _UNSET:
            self.__linear_velocity_indices = self.__build_indices_array(self.__linear_velocity_valid_idx)
        return self.__linear_velocity_indices

    @property
    def linear_velocities(self) -> wp.array | None:
        """Valid linear velocities as a Warp array.

        Returns:
            A 2D Warp array with shape (N, 3) containing linear velocity values for frames
            with valid linear velocities. Returns None if no linear velocities are valid.
        """
        if self.__valid_linear_velocities is _UNSET:
            self.__valid_linear_velocities = self.__build_data_array(
                self.__linear_velocity_data, self.__linear_velocity_valid_idx
            )
        return self.__valid_linear_velocities

    @property
    def angular_velocity_names(self) -> list[str]:
        """List of frame names that have valid angular velocities.

        Returns:
            A list of frame names that have valid angular velocities.
        """
        return self.__angular_velocity_names

    @property
    def angular_velocity_indices(self) -> wp.array:
        """List of frame indices that have valid angular velocities.

        Returns:
            A 1D Warp array containing the indices of frames with valid angular velocities.
        """
        if self.__angular_velocity_indices is _UNSET:
            self.__angular_velocity_indices = self.__build_indices_array(self.__angular_velocity_valid_idx)
        return self.__angular_velocity_indices

    @property
    def angular_velocities(self) -> wp.array | None:
        """Valid angular velocities as a Warp array.

        Returns:
            A 2D Warp array with shape (N, 3) containing angular velocity values for frames
            with valid angular velocities. Returns None if no angular velocities are valid.
        """
        if self.__valid_angular_velocities is _UNSET:
            self.__valid_angular_velocities = self.__build_data_array(
                self.__angular_velocity_data, self.__angular_velocity_valid_idx
            )
        return self.__valid_angular_velocities

    @property
    def force_names(self) -> list[str]:
        """Names of sites with valid forces.

        Returns:
            Site names in spatial-space order.

        Example:

        .. code-block:: python

            >>> sites.force_names
            ['tool']
        """
        return self.__force_names

    @property
    def force_indices(self) -> wp.array:
        """Indices of sites with valid forces.

        Returns:
            A 1D int32 Warp array of indices in spatial-space order.

        Example:

        .. code-block:: python

            >>> sites.force_indices.numpy().tolist()
            [0]
        """
        if self.__force_indices is _UNSET:
            self.__force_indices = self.__build_indices_array(self.__force_valid_idx)
        return self.__force_indices

    @property
    def forces(self) -> wp.array | None:
        """Valid forces.

        Returns:
            An (N, 3) Warp array in spatial-space order, or None when absent.

        Example:

        .. code-block:: python

            >>> sites.forces.numpy().tolist()
            [[1.0, 0.0, 0.0]]
            >>> print(pose_only.forces)
            None
        """
        if self.__valid_forces is _UNSET:
            self.__valid_forces = self.__build_data_array(self.__force_data, self.__force_valid_idx)
        return self.__valid_forces

    @property
    def force_data(self) -> wp.array:
        """Full array of forces.

        Returns:
            The (N, 3) Warp array for all sites, regardless of validity.

        Example:

        .. code-block:: python

            >>> sites.force_data.numpy().tolist()
            [[1.0, 0.0, 0.0]]
        """
        return self.__force_data

    @property
    def moment_names(self) -> list[str]:
        """Names of sites with valid moments.

        Returns:
            Site names in spatial-space order.

        Example:

        .. code-block:: python

            >>> sites.moment_names
            ['tool']
        """
        return self.__moment_names

    @property
    def moment_indices(self) -> wp.array:
        """Indices of sites with valid moments.

        Returns:
            A 1D int32 Warp array of indices in spatial-space order.

        Example:

        .. code-block:: python

            >>> sites.moment_indices.numpy().tolist()
            [0]
        """
        if self.__moment_indices is _UNSET:
            self.__moment_indices = self.__build_indices_array(self.__moment_valid_idx)
        return self.__moment_indices

    @property
    def moments(self) -> wp.array | None:
        """Valid moments.

        Returns:
            An (N, 3) Warp array in spatial-space order, or None when absent.

        Example:

        .. code-block:: python

            >>> sites.moments.numpy().tolist()
            [[0.0, 0.0, 2.0]]
            >>> print(pose_only.moments)
            None
        """
        if self.__valid_moments is _UNSET:
            self.__valid_moments = self.__build_data_array(self.__moment_data, self.__moment_valid_idx)
        return self.__valid_moments

    @property
    def moment_data(self) -> wp.array:
        """Full array of moments.

        Returns:
            The (N, 3) Warp array for all sites, regardless of validity.

        Example:

        .. code-block:: python

            >>> sites.moment_data.numpy().tolist()
            [[0.0, 0.0, 2.0]]
        """
        return self.__moment_data

    @property
    def force_position_names(self) -> list[str]:
        """Names of sites with valid force application positions.

        Returns:
            Site names in spatial-space order.

        Example:

        .. code-block:: python

            >>> sites.force_position_names
            ['tool']
        """
        return self.__force_position_names

    @property
    def force_position_indices(self) -> wp.array:
        """Indices of sites with valid force application positions.

        Returns:
            A 1D int32 Warp array of indices in spatial-space order.

        Example:

        .. code-block:: python

            >>> sites.force_position_indices.numpy().tolist()
            [0]
        """
        if self.__force_position_indices is _UNSET:
            self.__force_position_indices = self.__build_indices_array(self.__force_position_valid_idx)
        return self.__force_position_indices

    @property
    def force_positions(self) -> wp.array | None:
        """Valid force application positions.

        Returns:
            An (N, 3) Warp array in spatial-space order, or None when absent.

        Example:

        .. code-block:: python

            >>> sites.force_positions.numpy().tolist()
            [[0.0, 0.25, 0.0]]
            >>> print(pose_only.force_positions)
            None
        """
        if self.__valid_force_positions is _UNSET:
            self.__valid_force_positions = self.__build_data_array(
                self.__force_position_data, self.__force_position_valid_idx
            )
        return self.__valid_force_positions

    @property
    def force_position_data(self) -> wp.array:
        """Full array of force application positions.

        Returns:
            The (N, 3) Warp array for all sites, regardless of validity.

        Example:

        .. code-block:: python

            >>> sites.force_position_data.numpy().tolist()
            [[0.0, 0.25, 0.0]]
        """
        return self.__force_position_data

    @property
    def position_data(self) -> wp.array:
        """Full position data array.

        Returns:
            A 2D Warp array with shape (N, 3) containing position data for all frames in
            the spatial space, regardless of validity flags.
        """
        return self.__position_data

    @property
    def orientation_data(self) -> wp.array:
        """Full orientation data array.

        Returns:
            A 2D Warp array with shape (N, 4) containing orientation data (quaternions) for
            all frames in the spatial space, regardless of validity flags.
        """
        return self.__orientation_data

    @property
    def linear_velocity_data(self) -> wp.array:
        """Full linear velocity data array.

        Returns:
            A 2D Warp array with shape (N, 3) containing linear velocity data for all frames
            in the spatial space, regardless of validity flags.
        """
        return self.__linear_velocity_data

    @property
    def angular_velocity_data(self) -> wp.array:
        """Full angular velocity data array.

        Returns:
            A 2D Warp array with shape (N, 3) containing angular velocity data for all frames
            in the spatial space, regardless of validity flags.
        """
        return self.__angular_velocity_data

    @property
    def valid_array(self) -> wp.array:
        """Valid flags array.

        Returns:
            A 2D boolean Warp array with shape (N, 7) indicating which fields are valid
            for each frame. Column 0 corresponds to positions, column 1 to orientations,
            column 2 to linear velocities, column 3 to angular velocities, column 4 to
            forces, column 5 to moments, and column 6 to force application positions.
        """
        return self.__valid_array

    def __build_indices_array(self, valid_idx: np.ndarray) -> wp.array:
        """Wrap a numpy index array as a CPU wp.array without an H2D copy.

        ``wp.array(np_data, copy=False, device="cpu")`` references the numpy buffer
        directly via ``_init_from_ptr`` and skips the ``warp.copy`` call that
        ``wp.from_numpy`` would otherwise issue. The returned array is treated as
        immutable by the existing API.

        Args:
            valid_idx: Numpy array of valid frame indices.

        Returns:
            A 1D CPU Warp array view of ``valid_idx`` with int32 elements.
        """
        return wp.array(valid_idx, dtype=wp.int32, copy=False, device="cpu")

    def __build_data_array(self, data_array: wp.array, valid_idx: np.ndarray) -> wp.array | None:
        """Wrap a numpy slice of the per-dimension data array as a CPU wp.array without an H2D copy.

        ``data_array`` is built CPU-resident in ``from_name`` / ``from_index``, so
        ``.numpy()`` is a zero-copy view. Fancy-indexing produces a new contiguous
        numpy array; wrapping it with ``copy=False`` avoids the redundant
        ``wp.copy`` for the second hop.

        Args:
            data_array: Per-dimension data array to gather from.
            valid_idx: Numpy array of valid frame indices to gather.

        Returns:
            A 2D CPU Warp array containing the selected rows of ``data_array``,
            or None if ``valid_idx`` is empty.
        """
        if len(valid_idx) == 0:
            return None
        slice_np = data_array.numpy()[valid_idx, :]
        return wp.array(slice_np, dtype=wp.float32, copy=False, device="cpu")


class RobotState:
    """Joint, named-site, and signal state sharing a controller's RobotSpec.

    Substates are optional, but their full ordered spaces must match the spec.
    Each substate may supply only some joints, sites, or quantities. Controllers
    and other states combined with this state must have equal specs.

    Args:
        robot_spec: Shared robot interface defining the ordered joint and site layouts.
        joints: Joint data whose full joint space matches the spec, or None.
        sites: Named-frame data whose full spatial space matches the spec, or None.
        signals: Optional mapping from declared SignalKey objects to Warp arrays shaped
            ``(1, *key.shape)``. Values retain their device and are not copied or converted.

    Raises:
        ValueError: If robot_spec is not a RobotSpec, or a substate has the wrong type or ordered space.
        ValueError: If a signal key is undeclared, or a value has the wrong type, dtype, or shape.

    Example:

        .. code-block:: python

            >>> spec = RobotSpec(joint_space=["shoulder", "elbow"], site_space=["tool"])
            >>> state = RobotState(
            ...     robot_spec=spec,
            ...     joints=JointState.from_name(
            ...         robot_joint_space=spec.joint_space,
            ...         positions=(["elbow"], wp.array([0.5], dtype=wp.float32)),
            ...     ),
            ... )
            >>> state.joints.position_names
            ['elbow']
    """

    def __init__(
        self,
        robot_spec: RobotSpec,
        joints: JointState | None = None,
        sites: SpatialState | None = None,
        signals: dict[SignalKey, wp.array] | None = None,
    ) -> None:
        if not isinstance(robot_spec, RobotSpec):
            raise ValueError("robot_spec must be a RobotSpec.")
        if joints is not None and (
            not isinstance(joints, JointState) or joints.robot_joint_space != robot_spec.joint_space
        ):
            raise ValueError("joints must be a JointState with the RobotSpec's joint space.")
        if sites is not None and (not isinstance(sites, SpatialState) or sites.spatial_space != robot_spec.site_space):
            raise ValueError("sites must be a SpatialState with the RobotSpec's site space.")
        signals = {} if signals is None else signals
        if not isinstance(signals, dict):
            raise ValueError("signals must be a dictionary of SignalKey objects to Warp arrays.")
        declared_signals = robot_spec.signals
        for key, value in signals.items():
            if not isinstance(key, SignalKey) or declared_signals.get(key.name) != key:
                raise ValueError("Signal keys must be declared in the shared RobotSpec.")
            if not isinstance(value, wp.array) or value.dtype is not key.dtype or value.shape != (1, *key.shape):
                raise ValueError(
                    f"Signal {key.name!r} must be a Warp array of dtype {key.dtype} and shape {(1, *key.shape)}."
                )
        self.__signals: dict[SignalKey, wp.array] = dict(signals)
        self.__robot_spec: RobotSpec = robot_spec
        self.__joints: JointState | None = joints
        self.__sites: SpatialState | None = sites

    @property
    def robot_spec(self) -> RobotSpec:
        """The shared robot interface.

        Returns:
            The same RobotSpec object supplied at construction.

        Example:

            .. code-block:: python

                >>> spec = RobotSpec(joint_space=["elbow"])
                >>> RobotState(spec).robot_spec is spec
                True
        """
        return self.__robot_spec

    @property
    def joints(self) -> JointState | None:
        """Joint positions, velocities, and efforts, when supplied.

        Returns:
            The supplied JointState, or None when joint data is absent.

        Example:

            .. code-block:: python

                >>> RobotState(RobotSpec(joint_space=["elbow"])).joints is None
                True
        """
        return self.__joints

    @property
    def sites(self) -> SpatialState | None:
        """Poses and velocities of named frames, when supplied.

        Returns:
            The supplied SpatialState, or None when site data is absent.

        Example:

            .. code-block:: python

                >>> RobotState(RobotSpec(joint_space=[], site_space=["tool"])).sites is None
                True
        """
        return self.__sites

    @property
    def signals(self) -> dict[SignalKey, wp.array]:
        """Return the supplied signal values.

        Returns:
            A copy of the key-to-array mapping. Arrays are shared and remain mutable.
            Unprovided signals are absent from the mapping.

        Example:

            .. code-block:: python

                >>> enabled = SignalKey("enabled", dtype=wp.bool)
                >>> spec = RobotSpec(signals=[enabled])
                >>> values = wp.array([True], dtype=wp.bool)
                >>> state = RobotState(spec, signals={enabled: values})
                >>> state.signals[enabled] is values
                True
        """
        return dict(self.__signals)


def check_robot_state_specs(
    robot_spec: RobotSpec, estimated_state: RobotState | None, setpoint_state: RobotState | None
) -> bool:
    """Check that supplied states share the expected robot interface.

    Args:
        robot_spec: Expected shared interface.
        estimated_state: Estimated state, or None when absent.
        setpoint_state: Setpoint state, or None when absent.

    Returns:
        True when every supplied state has a spec equal to the expected interface; otherwise False with a warning.

    Example:

        .. code-block:: python

            >>> spec = RobotSpec(joint_space=["elbow"])
            >>> check_robot_state_specs(spec, RobotState(spec), None)
            True
    """
    if (estimated_state is not None and estimated_state.robot_spec != robot_spec) or (
        setpoint_state is not None and setpoint_state.robot_spec != robot_spec
    ):
        log.warning("RobotState RobotSpec does not match the expected interface.", capture_source=True)
        return False
    return True


def _combine_joint_states(
    joint_state_1: JointState | None, joint_state_2: JointState | None
) -> JointState | Literal[False] | None:
    """Combine two joint states into one.

    Two joint states can be combined only if:

    - They have exactly the same robot_joint_space (ensuring they are for the same robot
      configuration).
    - They have non-overlapping valid flags (i.e., no joint+field combination is set in both
      states).

    Args:
        joint_state_1: The first joint state, or None.
        joint_state_2: The second joint state, or None.

    Returns:
        The combined JointState if successful, None if both inputs are None, or False if the
        states cannot be combined due to mismatched names or overlapping valid flags.
    """
    if joint_state_1 is None:
        return joint_state_2

    if joint_state_2 is None:
        return joint_state_1

    # States must have exactly the same robot_joint_space to be combined
    # This ensures they are for the same robot configuration
    if joint_state_1.robot_joint_space != joint_state_2.robot_joint_space:
        return False

    # Check for overlap in valid flags - if any joint+field combination is set in both states, cannot combine
    joint_states_overlap = np.any(joint_state_1.valid_array.numpy() & joint_state_2.valid_array.numpy())
    if joint_states_overlap:
        return False

    # There is no overlap, we can combine these values:
    combined_data_array = np.where(
        joint_state_1.valid_array.numpy(), joint_state_1.data_array.numpy(), joint_state_2.data_array.numpy()
    )
    combined_valid_array = np.where(
        joint_state_1.valid_array.numpy(),
        joint_state_1.valid_array.numpy(),
        joint_state_2.valid_array.numpy(),
    )
    return JointState(
        robot_joint_space=joint_state_1.robot_joint_space,
        data_array=wp.from_numpy(combined_data_array, dtype=wp.float32, device="cpu"),
        valid_array=wp.from_numpy(combined_valid_array, dtype=wp.bool, device="cpu"),
    )


def _combine_spatial_states(
    spatial_state_1: SpatialState | None, spatial_state_2: SpatialState | None
) -> SpatialState | Literal[False] | None:
    """Combine two spatial states into one.

    Two spatial states can be combined only if:

    - They have exactly the same spatial_space (ensuring they are for the same robot
      configuration).
    - They have non-overlapping valid flags (i.e., no frame+field combination is set in both
      states).

    Args:
        spatial_state_1: The first spatial state, or None.
        spatial_state_2: The second spatial state, or None.

    Returns:
        The combined SpatialState if successful, None if both inputs are None, or False if the
        states cannot be combined due to mismatched names or overlapping valid flags.
    """
    if spatial_state_1 is None:
        return spatial_state_2

    if spatial_state_2 is None:
        return spatial_state_1

    # States must have exactly the same spatial_space to be combined
    # This ensures they are for the same spatial configuration
    if spatial_state_1.spatial_space != spatial_state_2.spatial_space:
        return False

    valid_1 = spatial_state_1.valid_array.numpy()
    valid_2 = spatial_state_2.valid_array.numpy()
    if np.any(valid_1 & valid_2):
        return False

    combined_data = {}
    for column, field, data_1, data_2 in (
        (0, "position_data", spatial_state_1.position_data, spatial_state_2.position_data),
        (1, "orientation_data", spatial_state_1.orientation_data, spatial_state_2.orientation_data),
        (2, "linear_velocity_data", spatial_state_1.linear_velocity_data, spatial_state_2.linear_velocity_data),
        (3, "angular_velocity_data", spatial_state_1.angular_velocity_data, spatial_state_2.angular_velocity_data),
        (4, "force_data", spatial_state_1.force_data, spatial_state_2.force_data),
        (5, "moment_data", spatial_state_1.moment_data, spatial_state_2.moment_data),
        (6, "force_position_data", spatial_state_1.force_position_data, spatial_state_2.force_position_data),
    ):
        second = data_2.numpy()
        values = np.where(valid_1[:, column, None], data_1.numpy(), second)
        combined_data[field] = wp.array(values, dtype=wp.float32, device=data_1.device)

    return SpatialState(
        spatial_space=spatial_state_1.spatial_space,
        **combined_data,
        valid_array=wp.array(valid_1 | valid_2, dtype=wp.bool, device=spatial_state_1.valid_array.device),
    )


def combine_robot_states(robot_state_1: RobotState | None, robot_state_2: RobotState | None) -> RobotState | None:
    """Merge non-overlapping states with equal RobotSpecs; return None on failure."""
    if robot_state_1 is None or robot_state_2 is None:
        log.warning("combine_robot_states: cannot combine because a state is None.", capture_source=True)
        return None
    if robot_state_1.robot_spec != robot_state_2.robot_spec:
        log.warning("combine_robot_states: cannot combine states with different RobotSpecs.", capture_source=True)
        return None
    signals_1, signals_2 = robot_state_1.signals, robot_state_2.signals
    if signals_1.keys() & signals_2.keys():
        log.warning(
            "combine_robot_states: cannot combine states that both define the same signal.", capture_source=True
        )
        return None
    joints = _combine_joint_states(robot_state_1.joints, robot_state_2.joints)
    sites = _combine_spatial_states(robot_state_1.sites, robot_state_2.sites)
    if joints is False or sites is False:
        log.warning(
            "combine_robot_states: cannot combine states with overlapping joint or site data.", capture_source=True
        )
        return None
    return RobotState(robot_spec=robot_state_1.robot_spec, joints=joints, sites=sites, signals=signals_1 | signals_2)
