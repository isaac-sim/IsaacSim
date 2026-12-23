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

"""Stage reads and property edits over the generic simulation data interface.

Worlds with an authoring capability enumerate attributes and their declared USD metadata.
Other hosts retain the candidate-attribute fallback. Runtime values come from the
simulation data interface; declared attributes without a runtime value remain visible
as unavailable rather than displaying an authored default as a current simulation value.

Edits go through the capture participant at its next activation and are answered once the simulation confirms that time.
The renderer reads a prim's transform from ``omni:xform``, so an edit of an ``xformOp:*`` attribute also writes the
local matrix recomposed from the prim's ``xformOpOrder``.
"""

from __future__ import annotations

import functools
import json
import math
import threading
import uuid
from collections.abc import Iterable, Sequence
from typing import TYPE_CHECKING, Any, cast

import numpy as np
from isaacsim.application.host.impl.transport import ReloadingError, ServiceError
from isaacsim.application.host.impl.worldstate_codec import stored_kind
from isaacsim.common.profiling import ovpc

if TYPE_CHECKING:
    from isaacsim.application.host.impl.run_loop import SimulationHost
    from isaacsim.application.host.impl.world import World
    from isaacsim.application.host.impl.world_reader import WorldReader

__all__ = [
    "CANDIDATE_ATTRIBUTES",
    "LOCAL_MATRIX_ATTRIBUTE",
    "RESET_XFORM_STACK_ATTRIBUTE",
    "compose_xform_ops",
    "reset_pose_columns",
    "StageAccess",
    "InternedText",
    "WriteRejectedError",
    "describe_attribute",
    "encode_value",
    "is_text",
]


#: The local transform OVStage keeps per prim and the renderer reads, 16 row-major values (translation last).
LOCAL_MATRIX_ATTRIBUTE = "omni:xform"

#: Whether a prim's ``omni:xform`` ignores its parent's transform, so that it holds the prim's world pose.
RESET_XFORM_STACK_ATTRIBUTE = "omni:resetXformStack"

#: Seconds an edit may wait for its activation and confirmation.
WRITE_TIMEOUT_SECONDS = 10.0


def reset_pose_columns(view: Any, paths: list[str], matrices: np.ndarray) -> list[tuple[list[str], str, Any]]:
    """Columns that place prims at world poses, the way physics publishes its bodies.

    Each prim's ``omni:xform`` holds its world pose under a reset transform stack, and OVStage derives
    ``omni:fabric:worldMatrix`` for it and its descendants. Only prims whose stack is not reset yet get a reset write,
    because each write of the reset flag changes the prim's hierarchy input again.

    Args:
        view: Active participant simulation view.
        paths: Prim paths.
        matrices: Row-vector world matrices, 16 values per prim.

    Returns:
        The local matrix column, preceded by a reset column for the prims that need one.

    Example:

        .. code-block:: python

            for paths, name, values in reset_pose_columns(view, ["/World/Cube"], np.eye(4).reshape(1, 16)):
                view.write(paths, name, values)
    """
    try:
        result = view.read(paths, RESET_XFORM_STACK_ATTRIBUTE)
        resets = np.asarray(result.numpy() if hasattr(result, "numpy") else result, dtype=bool).reshape(-1)
    except Exception:  # noqa: BLE001 - a prim without the flag inherits its parent's transform
        resets = np.zeros(len(paths), dtype=bool)
    columns: list[tuple[list[str], str, Any]] = []
    unreset = [path for path, reset in zip(paths, resets, strict=True) if not reset]
    if unreset:
        columns.append((unreset, RESET_XFORM_STACK_ATTRIBUTE, np.ones(len(unreset), dtype=bool)))
    columns.append((paths, LOCAL_MATRIX_ATTRIBUTE, np.asarray(matrices, dtype=float).reshape(len(paths), 16)))
    return columns


#: Schema families physics reads from the stage only when a run starts, and this process recognizes: UsdPhysics only.
#: Engine schemas (``Physx*``, ``Newton*``) are left out, because the host's schema registry can be built before the
#: engines register their schema plugins (the Sim Viewer opens a stage first), so it need not declare them.
PHYSICS_SCHEMA_PREFIXES = ("Physics",)

#: Attributes probed for the property pane.
CANDIDATE_ATTRIBUTES: tuple[str, ...] = (
    "visibility",
    "purpose",
    "xformOpOrder",
    "size",
    "radius",
    "height",
    "axis",
    "extent",
    "doubleSided",
    "primvars:displayColor",
    "primvars:displayOpacity",
    "focalLength",
    "horizontalAperture",
    "verticalAperture",
    "clippingRange",
    "projection",
    "focusDistance",
    "fStop",
    "inputs:intensity",
    "inputs:exposure",
    "inputs:color",
    "inputs:angle",
    "inputs:radius",
    "inputs:width",
    "inputs:height",
    "inputs:length",
    "inputs:enableColorTemperature",
    "inputs:colorTemperature",
    "inputs:texture:file",
    "physics:mass",
    "physics:density",
    "physics:velocity",
    "physics:angularVelocity",
    "physics:rigidBodyEnabled",
    "physics:kinematicEnabled",
    "physics:collisionEnabled",
    "physics:gravityDirection",
    "physics:gravityMagnitude",
    "camera",
    "resolution",
    "orderedVars",
    "sourceName",
    "dataType",
)

#: String attributes whose values are tokens rather than free text.
TOKEN_ATTRIBUTES = frozenset({"visibility", "purpose", "axis", "projection", "dataType", "xformOpOrder"})

#: String-list attributes that are relationships.
RELATIONSHIP_ATTRIBUTES = frozenset({"camera", "orderedVars", "proxyPrim", "material:binding"})

#: Attributes shown but never written: changing them would invalidate other attributes.
READ_ONLY_ATTRIBUTES = frozenset(
    {
        "xformOpOrder",
        "omni:fabric:worldMatrix",
        "worldMatrix",
        RESET_XFORM_STACK_ATTRIBUTE,
        "omni:fabric:resetXformStack",
    }
)

#: Root children never listed in the tree.
DEFAULT_HIDDEN_ROOTS = frozenset({"/TempChangeTracking"})

#: Vector widths treated as one value rather than as an array of scalars.
_VECTOR_WIDTHS = frozenset({2, 3, 4, 9, 16})


class WriteRejectedError(ValueError):
    """The edited value does not fit the property."""


#: USD value types holding text, alone or as arrays.
TEXT_TYPES = frozenset({"string", "token", "asset"})

#: Why a text attribute the runtime holds as interned identifiers is not editable.
INTERNED_TEXT_REASON = "The runtime stores this text as an interned identifier"

#: Why a string attribute that Isaac's schemas declare is not editable.
DECLARED_STRING_REASON = "Declared string attributes are read-only until text writes are supported"


@functools.cache
def declared_strings() -> frozenset[str]:
    """The string attribute names that Isaac's schemas declare, which reads present as text.

    The names come from the list ``isaacsim.usd.ovstage`` installs, the one its reads use.

    Returns:
        The names.
    """
    from isaacsim.usd.ovstage import declared_strings as listed

    return frozenset(listed())


def is_text(value: Any) -> bool:
    """Whether one prim's value is text: a string or a list of strings.

    Args:
        value: One prim's value, as read.

    Returns:
        True for text and lists of text.
    """
    return isinstance(value, str) or (isinstance(value, list) and all(isinstance(item, str) for item in value))


class InternedText:
    """Decode text the runtime holds as interned identifiers.

    OVStage population interns ``string`` values into the runtime stage's path dictionary without a text semantic, so
    reads return their identifiers as unsigned integers. Only the declared USD type tells them from ``uint64`` values.
    The identifiers are resolved in the runtime stage that holds them, so runtime updates read as current text. The
    stage is borrowed on first use and detached on exit.

    Args:
        local_context: Context owning the runtime stage, or None where no runtime stage is available.

    Example:

        .. code-block:: python

            with InternedText(world.local_context) as interned:
                text = interned.decode(world.local_context.read(["/World/Cube"], "label")[0], "string")
    """

    def __init__(self, local_context: Any) -> None:
        self._context = local_context
        self._stage: Any = None
        self._paths: Any = None

    def __enter__(self) -> InternedText:
        """Return this decoder.

        Returns:
            This decoder.
        """
        return self

    def __exit__(self, *_exc: object) -> None:
        """Detach from the runtime stage."""
        self.close()

    def close(self) -> None:
        """Detach from the runtime stage, which stays open."""
        paths, stage = self._paths, self._stage
        self._paths = self._stage = None
        if paths is not None:
            paths.destroy()
        if stage is not None:
            stage.destroy()

    def decode(self, value: Any, type_name: str | None) -> str | list[str] | None:
        """Resolve one prim's interned identifiers to text.

        Args:
            value: One prim's value, as read.
            type_name: Declared USD type name, such as ``string`` or ``string[]``.

        Returns:
            The text, or a list of texts for an array type. None when the type is not text, the value holds no
            identifiers, or the runtime stage cannot resolve them.
        """
        if (type_name or "").removesuffix("[]") not in TEXT_TYPES:
            return None
        identifiers = np.asarray(value.numpy() if hasattr(value, "numpy") else value)
        if identifiers.dtype != np.uint64:
            return None
        identifiers = identifiers.reshape(-1)
        array = (type_name or "").endswith("[]")
        if not array and identifiers.size != 1:
            return None
        paths = self._dictionary()
        if paths is None:
            return None
        import ovstage

        try:
            # The dictionary takes typed tokens; a raw uint64 is converted only at this storage boundary.
            texts = [paths.token_to_string(ovstage.Token(int(identifier))) for identifier in identifiers]
        except (RuntimeError, ValueError):
            # Not an identifier of this stage, such as the dictionary's invalid token.
            return None
        return texts if array else texts[0]

    def _dictionary(self) -> Any:
        if self._paths is None:
            pointer = getattr(self._context, "stage_pointer", 0) if self._context is not None else 0
            if not pointer:
                return None
            import ovstage
            from isaacsim.usd.ovstage import borrow_stage

            self._stage = borrow_stage(pointer)
            self._paths = ovstage.PathDictionary(self._stage)
        return self._paths


def _value_type(sample: Any, name: str) -> str:
    if is_text(sample):
        if name in RELATIONSHIP_ATTRIBUTES:
            return "relationship"
        return "token" if name in TOKEN_ATTRIBUTES else "string"
    kind = np.asarray(sample).dtype.kind
    return {"b": "boolean", "i": "integer", "u": "unsigned_integer"}.get(kind, "number")


def describe_attribute(name: str, value: Any) -> dict[str, Any]:
    """Describe attribute metadata from a runtime sample without serializing its value.

    Args:
        name: Attribute name.
        value: One prim's value: a NumPy array, a string, or a list of strings.

    Returns:
        Property metadata including type, shape and editing policy.
    """
    value_type = _value_type(value, name)
    lanes, is_array, total = 1, False, 1
    if isinstance(value, np.ndarray):
        total = int(value.size)
        if value.ndim == 1 and value.shape[0] in _VECTOR_WIDTHS:
            lanes = int(value.shape[0])
        elif value.ndim > 0:
            is_array = True
            lanes = int(value.shape[-1]) if value.ndim > 1 else 1
    elif isinstance(value, list):
        is_array = name != "camera"
        total = len(value) if is_array else 1
    group = name.rsplit(":", 1)[0] if ":" in name else "general"
    leaf = name.rsplit(":", 1)[-1].lstrip("_")
    spaced = "".join(f" {char}" if char.isupper() else char for char in leaf).strip()
    return {
        "name": name,
        "display_name": (spaced[:1].upper() + spaced[1:]) if spaced else name,
        "group": group,
        "type_name": "",
        "value_type": value_type,
        "readable": True,
        "compatible": True,
        "write_reason": "",
        "writable": name not in READ_ONLY_ATTRIBUTES,
        "authored": True,
        "semantic": "none",
        "lanes": lanes,
        "is_array": is_array,
        "total_value_count": total,
        "truncated": False,
        "time_sampled": False,
        "allowed_values": None,
        "soft_range": [None, None],
        "hard_range": [None, None],
    }


def _write_kind(name: str, value: Any, type_name: str | None, arm: str | None) -> str | None:
    """Name the packed type a write of one prim's attribute must carry.

    Args:
        name: Attribute name.
        value: The prim's value without the prim axis, or None when it has none.
        type_name: Declared USD type name, or None.
        arm: The server's wire arm of the prim's value, or None.

    Returns:
        The packed type, such as ``"packed_float3"``, or None when neither the declaration nor the value names one.
    """
    sample = value[np.newaxis] if isinstance(value, np.ndarray) else None if value is None else [value]
    try:
        return f"packed_{stored_kind(name, declared=type_name, arm=arm, sample=sample)}"
    except ServiceError:
        return None


def _flatten(value: Any) -> list[Any]:
    if isinstance(value, (list, tuple)):
        return [item for element in value for item in _flatten(element)]
    return [value]


def _convert(item: Any, kind: str, name: str) -> Any:
    try:
        if kind == "b":
            if isinstance(item, bool) or item in (0, 1):
                return bool(item)
            raise WriteRejectedError(f"{name!r} expects true or false, received {item!r}")
        if kind in "iu":
            if isinstance(item, float) and not item.is_integer():
                raise WriteRejectedError(f"{name!r} expects whole numbers, received {item!r}")
            number = int(item)
            if kind == "u" and number < 0:
                raise WriteRejectedError(f"{name!r} cannot contain negative values")
            return number
        number = float(item)
    except (TypeError, ValueError) as error:
        raise WriteRejectedError(f"{name!r} expects numbers, received {item!r}") from error
    if not math.isfinite(number):
        raise WriteRejectedError(f"{name!r} expects finite numbers, received {item!r}")
    return number


def encode_value(current: Any, value: Any, name: str) -> Any:
    """Build the values to write for one prim, shaped and typed like the attribute's current value.

    Args:
        current: The prim's current value, as read.
        value: The client's value: a scalar, a list, or a string.
        name: Attribute name, for messages.

    Returns:
        Values for ``write([path], name, values)``: an array with a leading prim axis, or a list of strings.

    Raises:
        WriteRejectedError: The value does not fit the attribute.
    """
    if name in READ_ONLY_ATTRIBUTES or name.startswith("usd-"):
        raise WriteRejectedError(f"{name!r} is not writable")
    if isinstance(current, str):
        if not isinstance(value, str):
            raise WriteRejectedError(f"{name!r} expects text, received {value!r}")
        return [value]
    if isinstance(current, list):
        items = [value] if isinstance(value, str) else _flatten(value)
        if not all(isinstance(item, str) for item in items):
            raise WriteRejectedError(f"{name!r} expects a list of text values")
        return [items]
    current = np.asarray(current)
    items = [_convert(item, current.dtype.kind, name) for item in _flatten(value)]
    if current.ndim == 0:
        if len(items) != 1:
            raise WriteRejectedError(f"{name!r} expects one value, received {len(items)}")
        shaped = np.asarray(items[0], dtype=current.dtype)
    elif current.ndim == 1 and current.shape[0] in _VECTOR_WIDTHS:
        if len(items) != current.shape[0]:
            raise WriteRejectedError(f"{name!r} expects {current.shape[0]} values, received {len(items)}")
        shaped = np.asarray(items, dtype=current.dtype)
    else:
        lanes = int(current.shape[-1]) if current.ndim > 1 else 1
        if len(items) % lanes:
            raise WriteRejectedError(f"{name!r} expects a multiple of {lanes} values, received {len(items)}")
        shaped = np.asarray(items, dtype=current.dtype).reshape((-1, *current.shape[1:]))
    return shaped[np.newaxis, ...]


def _rotation(axis: str, degrees: float) -> np.ndarray:
    """Return the row-vector 4x4 rotation about one axis.

    Args:
        axis: Rotation axis name.
        degrees: Rotation angle in degrees.

    Returns:
        Row-vector homogeneous rotation matrix.
    """
    radians = math.radians(degrees)
    cosine, sine = math.cos(radians), math.sin(radians)
    first, second = {"X": (1, 2), "Y": (2, 0), "Z": (0, 1)}[axis]
    matrix = np.eye(4)
    matrix[first, first] = matrix[second, second] = cosine
    matrix[first, second], matrix[second, first] = sine, -sine
    return matrix


def _op_matrix(kind: str, value: Any) -> np.ndarray:
    """Return the row-vector 4x4 matrix of one xformOp.

    Args:
        kind: USD transform operation kind.
        value: Value to validate and apply.

    Returns:
        Row-vector homogeneous transform matrix.

    Raises:
        ValueError: If ``kind`` is not a supported transform operation.
    """
    values = np.asarray(value, dtype=float).reshape(-1)
    matrix = np.eye(4)
    if kind == "translate":
        matrix[3, :3] = values[:3]
    elif kind == "scale":
        matrix[0, 0], matrix[1, 1], matrix[2, 2] = values[:3]
    elif kind == "orient":
        x, y, z, w = values[:4] / (np.linalg.norm(values[:4]) or 1.0)
        matrix[:3, :3] = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)],
                [2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)],
                [2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)],
            ]
        )
    elif kind == "transform":
        matrix = values[:16].reshape(4, 4).copy()
    elif kind in ("rotateX", "rotateY", "rotateZ"):
        matrix = _rotation(kind[-1], float(values[0]))
    elif kind.startswith("rotate") and len(kind) == 9:
        for axis, degrees in zip(kind[6:], values[:3], strict=True):
            matrix = matrix @ _rotation(axis, float(degrees))
    else:
        raise ValueError(f"unsupported transform operation {kind!r}")
    return matrix


def compose_xform_ops(order: Sequence[str], values: dict[str, Any]) -> np.ndarray:
    """Return the local matrix of an ``xformOpOrder``, as USD composes it.

    The first operation of the order is applied last; ``!invert!`` operations are inverted, and operations without a
    value count as identity.

    Args:
        order: Operation names, such as ``["xformOp:translate", "xformOp:orient", "xformOp:scale"]``.
        values: Value of each operation attribute; quaternions are xyzw.

    Returns:
        Row-major 4x4 matrix with the translation in the last row.

    Raises:
        ValueError: An operation kind is unsupported.
    """
    matrix = np.eye(4)
    for name in order:
        inverted = name.startswith("!invert!")
        attribute = name.removeprefix("!invert!")
        if attribute == "!resetXformStack!" or attribute not in values:
            continue
        op = _op_matrix(attribute.split(":")[1], values[attribute])
        matrix = (np.linalg.inv(op) if inverted else op) @ matrix
    return matrix


class StageAccess:
    """Property metadata, edits and camera discovery for the host's current world.

    Args:
        host: The simulation host, required by property edits and camera discovery. Omit it to describe the prims of
            a world held by the caller.
        hidden_roots: Viewer-owned roots, in addition to ``/TempChangeTracking``. The host reports them as hidden,
            rejects external writes under them, and keeps their cameras out of viewport camera lists.
            ``StageAccess`` itself does not filter its results by them.
        attributes: Attributes probed for the property pane.
    """

    def __init__(
        self,
        host: SimulationHost | None = None,
        *,
        hidden_roots: Iterable[str] = (),
        attributes: Sequence[str] = CANDIDATE_ATTRIBUTES,
    ) -> None:
        self._host = host
        self._hidden_roots = DEFAULT_HIDDEN_ROOTS | frozenset(hidden_roots)
        self._attributes = tuple(dict.fromkeys(attributes))
        self._authoring_lock = threading.Lock()
        self._transform_lock = threading.Lock()
        self._camera_lock = threading.Lock()
        self._camera_cache: tuple[tuple[int, str | None, int], list[str]] | None = None

    @staticmethod
    def read_one(world: WorldReader, path: str, name: str) -> Any:
        """Read one attribute of one prim as the simulation published it.

        Args:
            world: Open world.
            path: Prim path.
            name: Attribute name.

        Returns:
            A NumPy array without the prim axis, a string, or a list of strings.

        Raises:
            Exception: The read failed, such as for a missing value.
        """
        values = world.published.read([path], name)
        if hasattr(values, "numpy"):
            return np.asarray(values.numpy())[0, ...]
        return values[0]

    @property
    def hidden_roots(self) -> frozenset[str]:
        """Prim roots the host reports to clients as hidden.

        Returns:
            Default hidden roots and the roots supplied when this accessor was created.
        """
        return self._hidden_roots

    def prim_types(self, world: WorldReader, paths: list[str]) -> list[str]:
        """Return the type name of every path, ``""`` where it cannot be read.

        Args:
            world: Open simulation world owning the stage and participants.
            paths: Absolute prim paths to inspect.

        Returns:
            Type names in input order; unreadable prims have an empty name.
        """
        from isaacsim.common.interfaces import Query

        if not paths:
            return []
        with self._authoring_lock:
            try:
                return [str(item) for item in cast(list[str], world.local_context.read(Query(paths), "usd-prim-type"))]
            except Exception:  # noqa: BLE001 - fall back to reading one prim at a time
                types = []
                for path in paths:
                    try:
                        types.append(str(cast(list[str], world.local_context.read(Query([path]), "usd-prim-type"))[0]))
                    except Exception:  # noqa: BLE001 - a prim without a type
                        types.append("")
                return types

    def world_matrix(self, world: World, path: str) -> np.ndarray:
        """Return a prim's world matrix from the ``omni:xform`` of it and its ancestors up to a reset transform stack.

        Args:
            world: Open world.
            path: Prim path.

        Returns:
            Row-major 4x4 matrix; ancestors without a transform count as identity.

        Raises:
            KeyError: The prim does not exist.
        """
        live = world.manipulation
        if path in getattr(getattr(live, "backend", None), "paths", ()):
            return np.asarray(self.read_one(world, path, "omni:fabric:worldMatrix"), dtype=float).reshape(4, 4)
        try:
            self.children(world, [path])
        except Exception as error:  # noqa: BLE001 - the data interface raises one error type
            raise KeyError(f"no prim at {path}") from error
        matrix = np.eye(4)
        parts = [part for part in path.split("/") if part]
        for depth in range(len(parts), 0, -1):
            prefix = "/" + "/".join(parts[:depth])
            try:
                local = np.asarray(self.read_one(world, prefix, LOCAL_MATRIX_ATTRIBUTE), dtype=float).reshape(4, 4)
            except Exception:  # noqa: BLE001 - not Xformable
                continue
            matrix = matrix @ local
            try:
                if bool(np.asarray(self.read_one(world, prefix, RESET_XFORM_STACK_ATTRIBUTE)).reshape(-1)[0]):
                    break
            except Exception:  # noqa: BLE001 - a prim without the flag inherits its parent's transform
                pass
        return matrix

    def children(self, world: WorldReader, paths: list[str]) -> list[list[str]]:
        """Return the child paths of every path.

        Args:
            world: Open simulation world owning the stage and participants.
            paths: Absolute prim paths to inspect.

        Returns:
            Child paths grouped in input order.
        """
        if not paths:
            return []
        return [list(items) for items in world.published.read(paths, "usd-children")]

    @ovpc.profile(
        name="StageAccess.prim_metadata", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX
    )
    def prim_metadata(self, world: WorldReader, paths: list[str]) -> dict[str, Any]:
        """Describe metadata for attributes shared by the selected prims.

        Args:
            world: Open world, or another reader of a context, held by the caller while this reads it.
            paths: Selected prims.

        Returns:
            ``{"paths", "valid", "schemas", "schemas_available", "attributes"}``. Each attribute row's ``kind`` is
            the packed type a write must carry, or None where it is unknown; targets of different kinds are not
            compatible.
        """
        authoring = world.authoring
        metadata = [authoring.attributes(path) if authoring else {} for path in paths]
        per_prim = [self._attributes_of(world, path, declared) for path, declared in zip(paths, metadata, strict=True)]
        # Text the runtime holds only as interned identifiers is decoded from the runtime stage and is not editable.
        interned: set[tuple[str, str]] = set()
        with InternedText(getattr(world, "local_context", None)) as decoder:
            for path, values, declared in zip(paths, per_prim, metadata, strict=True):
                for name, value in list((values or {}).items()):
                    type_name = declared.get(name, {}).get("type_name")
                    if (type_name or "").removesuffix("[]") not in TEXT_TYPES or is_text(value):
                        continue
                    interned.add((path, name))
                    text = decoder.decode(value, type_name)
                    if text is None:
                        del values[name]
                    else:
                        values[name] = text
        schemas = self._schemas(world, paths[0]) if paths else []
        for path in paths[1:]:
            other_schemas = set(self._schemas(world, path))
            schemas = [schema for schema in schemas if schema in other_schemas]
        if not per_prim or any(values is None for values in per_prim):
            return {"paths": list(paths), "valid": False, "schemas": [], "schemas_available": False, "attributes": []}
        available = [dict.fromkeys([*values, *declared]) for values, declared in zip(per_prim, metadata, strict=True)]
        shared = [name for name in available[0] if all(name in other for other in available[1:])]
        from .worldstate_served import ServedReads

        # A declared type wins over the arm, so look up only names some target does not declare; an arm read
        # serializes the whole value, such as a mesh's points.
        undeclared = [
            name for name in shared if any(not declared.get(name, {}).get("type_name") for declared in metadata)
        ]
        arms = ServedReads(world).arms(list(paths), undeclared) if undeclared else {}
        rows = []
        for name in shared:
            descriptions = []
            for path, values, declared in zip(paths, per_prim, metadata, strict=True):
                description = describe_attribute(name, values.get(name))
                description.update(declared.get(name, {}))
                if authoring and name not in declared:
                    description.update(writable=False, write_reason="No durable authoring support")
                if (path, name) in interned:
                    description.update(writable=False, write_reason=INTERNED_TEXT_REASON)
                if name in declared_strings():
                    description.update(writable=False, write_reason=DECLARED_STRING_REASON)
                if name not in values:
                    description.update(readable=False, writable=False, write_reason="No runtime value is available")
                description["kind"] = _write_kind(
                    name, values.get(name), description["type_name"] or None, arms.get((path, name))
                )
                descriptions.append(description)
            row = dict(descriptions[0])
            shape = ("type_name", "value_type", "lanes", "is_array", "kind")
            compatible = all(all(item.get(key) == row.get(key) for key in shape) for item in descriptions)
            row["compatible"] = compatible
            row["writable"] = compatible and all(item["writable"] for item in descriptions)
            row["readable"] = all(item["readable"] for item in descriptions)
            if not compatible:
                row["write_reason"] = "Selected prims have incompatible attribute types or shapes"
            elif not row["writable"]:
                row["write_reason"] = next(
                    (
                        item.get("write_reason") or "Not writable on every selected prim"
                        for item in descriptions
                        if not item["writable"]
                    ),
                    "Not writable on every selected prim",
                )
            choices = [item["allowed_values"] for item in descriptions if item.get("allowed_values") is not None]
            if choices:
                row["allowed_values"] = [value for value in choices[0] if all(value in other for other in choices[1:])]
                if not row["allowed_values"]:
                    row.update(writable=False, write_reason="Selected prims have no common allowed values")
            row["authored"] = all(item.get("authored", False) for item in descriptions)
            row["time_sampled"] = any(item.get("time_sampled", False) for item in descriptions)
            rows.append(row)
        return {
            "paths": list(paths),
            "valid": True,
            "schemas": schemas,
            "schemas_available": True,
            "attributes": rows,
        }

    def write_property(
        self, path: str, name: str, value: Any, *, expected_generation: int | None = None
    ) -> dict[str, Any]:
        """Author one attribute and wait for simulation confirmation. Transform edits are serialized.

        An ``xformOp`` edit recomposes ``omni:xform`` from the other operations' current values, so two concurrent
        transform edits must not both read the values from before either applied.

        Args:
            path: Absolute prim or resource path.
            name: Attribute name to author.
            value: Value to validate and apply.
            expected_generation: Required scene generation, or None to use the current generation.

        Returns:
            Host receipt confirming whether the edit was applied.
        """
        if not name.startswith("xformOp:"):
            return self._write_property(path, name, value, expected_generation=expected_generation)
        with self._transform_lock:
            return self._write_property(path, name, value, expected_generation=expected_generation)

    def _write_property(
        self, path: str, name: str, value: Any, *, expected_generation: int | None = None
    ) -> dict[str, Any]:
        """Author one attribute through the capture participant and wait until the simulation confirms it.

        Args:
            path: Prim path.
            name: Attribute name.
            value: The client's value.
            expected_generation: Required scene generation, or None to use the current generation.

        Returns:
            ``{"applied", "path", "name", "lifecycle", "outcome"}``.

        Raises:
            ValueError: ``value`` contains a non-finite number, or too many scene commands are pending.
            KeyError: The prim or attribute has no value to edit.
            WriteRejectedError: The value does not fit the attribute, or the attribute is a string Isaac's schemas
                declare, which is read-only.
            TimeoutError: The edit was queued but not confirmed in time; it may still apply.
            ReloadingError: The world was replaced first.
        """
        if name in declared_strings():
            raise WriteRejectedError(DECLARED_STRING_REASON)
        with self._host.reading() as world:
            if expected_generation is not None and self._host.progress.generation != expected_generation:
                raise ReloadingError("The scene changed before the visualizer edit could be submitted")
            authoring = world.authoring
            if name == "visibility" and value not in ("inherited", "invisible"):
                raise WriteRejectedError("Visibility must be inherited or invisible")
            if authoring is not None:
                metadata = authoring.attributes(path).get(name)
                if not metadata or not metadata["writable"]:
                    raise WriteRejectedError("This attribute does not support durable authoring")
                if metadata["allowed_values"] and value not in metadata["allowed_values"]:
                    raise WriteRejectedError(f"Expected one of {metadata['allowed_values']}")
            try:
                current = self.read_one(world, path, name)
            except Exception as error:  # noqa: BLE001 - the data interface raises one error type for both
                raise KeyError(f"{path} has no value for {name!r}") from error
            values = encode_value(current, value, name)
            local = self._recomposed(world.published, path, name, values) if name.startswith("xformOp:") else None
            generation = self._host.progress.generation
            later = self._host.run_state.value != "stopped" and self._is_physics_schema_attribute(world, path, name)
            if local is None and authoring is None:
                future = world.commands.submit(path, name, lambda view: view.write([path], name, values))
            else:

                def validate(view: Any) -> None:
                    nonlocal authoring
                    authoring = world.authoring if self._host.run_state.value == "stopped" else None
                    if authoring is not None:
                        authoring.require_idle()

                def apply(view: Any) -> None:
                    # Re-read within the activation: an earlier timed-out command may have applied.
                    composed = None if local is None else self._recomposed(view, path, name, values)
                    if local is not None and composed is None:
                        raise WriteRejectedError("Transform operations changed before execution")

                    def write() -> None:
                        view.write([path], name, values)
                        if composed is not None:
                            view.write([path], LOCAL_MATRIX_ATTRIBUTE, composed)
                            sync = world.authoring_sync
                            if authoring is not None and sync is not None:
                                # The edited prim's local matrix is written above, also when it is a body.
                                for columns in sync.world_pose_columns(view, [path], local_paths={path}):
                                    view.write(*columns)

                    if authoring is not None:
                        authoring.edit(path, name, value, apply=write)
                    else:
                        write()

                command_id = uuid.uuid4().hex
                signature = json.dumps([generation, path, name, value], allow_nan=False, sort_keys=True)
                columns = (name,) if local is None else (name, LOCAL_MATRIX_ATTRIBUTE, RESET_XFORM_STACK_ATTRIBUTE)
                future = world.commands.submit_command(command_id, signature, columns, apply, validate=validate)
        try:
            applied_at = future.result(timeout=WRITE_TIMEOUT_SECONDS)
        except (TimeoutError, ReloadingError):
            raise
        except Exception as error:  # noqa: BLE001 - the simulation refused the write
            return {"applied": False, "path": path, "name": name, "lifecycle": "rejected", "outcome": str(error)}
        self._host.wait_for_time(applied_at, generation, WRITE_TIMEOUT_SECONDS)
        # During a run the edit goes to the live stage only, and Stop reopens the authored scene, so physics, which
        # reads these attributes when a run starts, never takes it.
        live_only = "changed the live stage only: physics reads it at start, so edit it while stopped"
        outcome = live_only if later else "success"
        return {"applied": True, "path": path, "name": name, "lifecycle": "applied", "outcome": outcome}

    def _recomposed(self, data: Any, path: str, name: str, values: Any) -> np.ndarray | None:
        """Return the local matrix after an ``xformOp`` edit, or None when it cannot be composed.

        Args:
            data: Published World State or active participant view used for reads.
            path: Absolute prim or resource path.
            name: Transform attribute being edited.
            values: Transform attribute values used for recomposition.

        Returns:
            Recomposed local matrix, or None when the transform cannot be composed. A prim whose transform stack
            physics resets, while its operations do not, gets the matrix composed with its parent's world instead.
        """

        def read(attribute: str, prim: str = path) -> Any:
            result = data.read([prim], attribute)
            return np.asarray(result.numpy())[0, ...] if hasattr(result, "numpy") else result[0]

        try:
            order = [str(op) for op in read("xformOpOrder")]
            if name not in [op.removeprefix("!invert!") for op in order]:
                return None
            ops = {name: values[0]}
            for op in order:
                attribute = op.removeprefix("!invert!")
                if attribute.startswith("xformOp:") and attribute != name:
                    try:
                        ops[attribute] = read(attribute)
                    except Exception:  # noqa: BLE001 - an op without a value is identity
                        continue
            local = compose_xform_ops(order, ops)
            try:
                reset = bool(np.asarray(read(RESET_XFORM_STACK_ATTRIBUTE)).reshape(-1)[0])
            except Exception:  # noqa: BLE001 - a prim without the flag inherits its parent's transform
                reset = False
            if reset and "!resetXformStack!" not in order:
                # Physics keeps a body's world pose in omni:xform under a reset stack, so an authored local edit is
                # placed under the nearest ancestor that has a world matrix. A prim without one, such as a non-physics
                # prim that physics-domain population leaves without transform inputs, contributes no transform.
                ancestor = path.rsplit("/", 1)[0]
                while ancestor:
                    try:
                        local = local @ np.asarray(read("omni:fabric:worldMatrix", ancestor), dtype=float).reshape(4, 4)
                        break
                    except Exception:  # noqa: BLE001 - a prim without a world matrix contributes no transform
                        ancestor = ancestor.rsplit("/", 1)[0]
            return local.reshape(1, 16)
        except Exception:  # noqa: BLE001 - an unauthored or unsupported op leaves the rendered transform alone
            return None

    def scene_cameras(self, world: World, *, exclude_prefix: str | None = None, limit: int = 50_000) -> list[str]:
        """Return the Camera prims found by a breadth-first walk of the world, up to ``limit`` prims.

        The walk does not descend into children named ``__*`` and stops once ``limit`` prims are visited, so a
        large stage can return only part of its cameras. Only the most recent ``(generation, exclude_prefix,
        limit)`` result is cached.

        Args:
            world: Open world.
            exclude_prefix: Skip cameras whose path starts with this string, such as viewer-owned ones. This is a
                plain string prefix, so ``"/Viewer"`` also skips ``"/Viewer2/Cam"``.
            limit: Prims visited before the walk stops; the last breadth-first level is visited whole, so the
                count can exceed it by up to one level.

        Returns:
            Camera prim paths, sorted.
        """
        key = (self._host.progress.generation, exclude_prefix, limit)
        with self._camera_lock:
            cached = self._camera_cache
        if cached is not None and cached[0] == key:
            return list(cached[1])
        cameras: list[str] = []
        frontier = ["/"]
        visited = 0
        while frontier and visited < limit:
            children = [child for items in self.children(world, frontier) for child in items]
            visited += len(children)
            types = self.prim_types(world, children)
            cameras.extend(path for path, kind in zip(children, types, strict=True) if kind == "Camera")
            frontier = [path for path in children if not path.rsplit("/", 1)[-1].startswith("__")]
        if exclude_prefix:
            cameras = [path for path in cameras if not path.startswith(exclude_prefix)]
        cameras.sort()
        with self._camera_lock:
            self._camera_cache = (key, cameras)
        return list(cameras)

    def _attributes_of(self, world: WorldReader, path: str, declared: dict[str, Any]) -> dict[str, Any] | None:
        try:
            self.children(world, [path])
        except Exception:  # noqa: BLE001 - the prim no longer exists
            return None
        names = list(dict.fromkeys([*declared, *self._attributes]))
        try:
            order = self.read_one(world, path, "xformOpOrder")
            names[3:3] = [str(op) for op in order if str(op) not in names and not str(op).startswith("!")]
        except Exception:  # noqa: BLE001 - not Xformable
            pass
        values: dict[str, Any] = {}
        for name in names:
            try:
                values[name] = self.read_one(world, path, name)
            except Exception:  # noqa: BLE001 - the prim has no value for this attribute
                continue
        return values

    def _is_physics_schema_attribute(self, world: World, path: str, name: str) -> bool:
        """Return whether ``name`` belongs to the prim's type or an applied UsdPhysics (``Physics*``) schema.

        Physics reads those attributes from the stage only when a run starts. Engine schemas (``Physx*``,
        ``Newton*``) are not recognized, as the host's schema registry can be built before the engines register them,
        so an edit of their attributes during a run reports plain success.

        Args:
            world: Open world.
            path: Prim path.
            name: Attribute name.

        Returns:
            True when a UsdPhysics schema of the prim declares ``name``.
        """
        from pxr import Usd

        registry = Usd.SchemaRegistry()
        for schema in [*self.prim_types(world, [path]), *self._schemas(world, path)]:
            family, _, instance = schema.partition(":")
            if not family.startswith(PHYSICS_SCHEMA_PREFIXES):
                continue
            definition = registry.FindAppliedAPIPrimDefinition(family) or registry.FindConcretePrimDefinition(family)
            if definition is None:
                continue
            names = definition.GetPropertyNames()
            if instance:
                names = [Usd.SchemaRegistry.MakeMultipleApplyNameInstance(item, instance) for item in names]
            if name in names:
                return True
        return False

    def _schemas(self, world: WorldReader, path: str) -> list[str]:
        from isaacsim.common.interfaces import Query

        with self._authoring_lock:
            try:
                return [
                    str(item)
                    for item in cast(list[list[str]], world.local_context.read(Query([path]), "usd-schemas"))[0]
                ]
            except Exception:  # noqa: BLE001 - unavailable for this prim
                return []
