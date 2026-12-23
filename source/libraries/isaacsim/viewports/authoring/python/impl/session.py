# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Durable, typed USD authoring independent of a world's transient physics state."""

from __future__ import annotations

import math
import numbers
import threading
import time
from collections.abc import Callable, Iterator, Mapping, Sequence
from contextlib import contextmanager
from pathlib import Path
from typing import TYPE_CHECKING, Any, Final, TypedDict

import numpy as np
from isaacsim.common.profiling import ovpc
from isaacsim.viewports.authoring.impl.selection_transforms import (
    GESTURE_LEASE_SECONDS,
    SelectionFrame,
    TransformGesture,
    TransformPose,
    can_transform,
    selection_frame,
)

if TYPE_CHECKING:
    from pxr import Sdf, Usd

__all__ = ["AttributeInfo", "AuthoringSession"]

_TRANSFORM_ACTIONS: Final[frozenset[str]] = frozenset({"begin", "update", "heartbeat", "end", "cancel"})
# A tuple, so an unhashable value is rejected as a value instead of raising from the membership test.
_TRANSFORM_SPACES: Final[tuple[str, ...]] = ("Local", "World")


class AttributeInfo(TypedDict):
    """Type, metadata and authoring support of one attribute, as ``AuthoringSession.attributes`` returns them."""

    #: USD value type name, such as ``"double3"``.
    type_name: str
    #: Whether a layer authors a value.
    authored: bool
    #: Whether the attribute has time samples.
    time_sampled: bool
    #: Documentation string; empty when there is none.
    documentation: str
    #: Display name, or the last component of the attribute name.
    display_name: str
    #: Display group, or the attribute's namespace, or ``"general"``.
    group: str
    #: Allowed token values, or None when any value is allowed.
    allowed_values: list[str] | None
    #: Lowercase value role, such as ``"point"``, or ``"none"``.
    semantic: str
    #: Whether ``edit`` accepts the attribute.
    writable: bool
    #: Why the attribute is read-only; empty when it is writable or inside an instance proxy.
    write_reason: str


def _describe(prim: Usd.Prim, attr: Usd.Attribute) -> AttributeInfo:
    """Describe one attribute of a prim.

    Args:
        prim: Prim owning the attribute.
        attr: Attribute to describe.

    Returns:
        The attribute's type, metadata and authoring support.
    """
    kind = attr.GetTypeName()
    name = attr.GetName()
    readonly = kind.isArray or str(kind).startswith("quat") or name == "xformOpOrder"
    return {
        "type_name": str(kind),
        "authored": attr.HasAuthoredValueOpinion(),
        "time_sampled": attr.GetNumTimeSamples() > 0,
        "documentation": attr.GetDocumentation(),
        "display_name": attr.GetDisplayName() or name.split(":")[-1],
        "group": attr.GetDisplayGroup() or (name.rsplit(":", 1)[0] if ":" in name else "general"),
        "allowed_values": list(attr.GetMetadata("allowedTokens") or []) or None,
        "semantic": str(kind.role).lower() or "none",
        "writable": not readonly and not prim.IsInstanceProxy(),
        "write_reason": (
            "Arrays, quaternion attributes, and transform operation order are read-only" if readonly else ""
        ),
    }


# Scalar USD types that hold floating-point values; Gf vectors and matrices report theirs through NumPy.
_FLOATING_SCALARS: Final[frozenset[str]] = frozenset({"half", "float", "double", "timecode"})


def _typed_value(attr: Usd.Attribute, value: Any) -> Any:
    """Convert a Python value to an attribute's USD value type.

    The rules match the values the application host accepts for an attribute.

    Args:
        attr: Attribute that receives the value.
        value: Bool, number, or string; a sequence of numbers for vector and matrix types, with matrices in row-major
            order. A bool, numeric or time code attribute also takes a one-element sequence. Bool attributes take
            0 and 1, numeric attributes take bools as 0 and 1 and numeric text such as ``"3"``, and integer
            attributes take whole floats, such as ``2.0``. Explicit NaN and infinity are kept, and a finite number
            beyond the attribute's precision is stored as the attribute stores it, such as infinity for ``1e6`` in a
            ``half``, as the application host's runtime property write does.

    Returns:
        The value as the attribute's type; values of other USD types are returned unchanged for USD to check.

    Raises:
        TypeError: The value has the wrong type for the attribute, such as text that is not a number, or a float
            that is not whole for an integer attribute.
        ValueError: The value has the wrong number of components, a number other than 0 or 1 is given for a bool,
            an integer vector component does not fit in 32 bits, or an integer is too large for any float.
    """
    from pxr import Gf, Sdf

    expected = type(attr.GetTypeName().defaultValue)
    is_gf = hasattr(expected, "dimension")
    if expected is str:
        if isinstance(value, str):
            return value
    elif expected is Sdf.AssetPath:
        if isinstance(value, (str, Sdf.AssetPath)):
            return Sdf.AssetPath(value) if isinstance(value, str) else value
    elif expected in (bool, int, float, Gf.TimeCode) or is_gf:
        if isinstance(value, expected) and expected not in (bool, int, float):
            return value
        if not isinstance(value, bytes):
            # Gf vectors have an integer dimension and matrices a (rows, columns) dimension.
            size = int(np.prod(expected.dimension)) if is_gf else 1
            # Lists are flattened in order, as the application host does, and keep each item's own type, so
            # text mixed with numbers or bools is not turned into a text array.
            items = np.asarray(_flatten(value), dtype=object) if isinstance(value, (list, tuple)) else np.asarray(value)
            # A vector or matrix takes a sequence; a lone number, None or a mapping is the wrong type.
            if items.dtype.kind in "biufOU" and not (is_gf and items.ndim == 0):
                if items.size != size:
                    raise ValueError(f"{attr.GetPath()} takes {size} values, got {items.size}")
                floating = (
                    np.issubdtype(np.asarray(expected()).dtype, np.floating)
                    if is_gf
                    else str(attr.GetTypeName()) in _FLOATING_SCALARS
                )
                components = [_component(attr, floating, item) for item in items.reshape(-1).tolist()]
                if not is_gf:
                    return expected(components[0])
                try:
                    return expected(*components)
                except OverflowError as error:
                    raise ValueError(f"{value!r} does not fit {attr.GetTypeName()} {attr.GetPath()}") from error
    else:
        return value
    raise TypeError(f"{attr.GetPath()} takes a {attr.GetTypeName()} value, got {type(value).__name__}")


def _flatten(value: Any) -> list[Any]:
    """Flatten nested lists and tuples in order.

    Args:
        value: Value or nested lists and tuples of values.

    Returns:
        The values in order.
    """
    if isinstance(value, (list, tuple)):
        return [item for element in value for item in _flatten(element)]
    return [value]


def _component(attr: Usd.Attribute, floating: bool, item: Any) -> bool | int | float:
    """Convert one scalar, or one component of a vector or matrix, for an attribute.

    Args:
        attr: Attribute that receives the value.
        floating: Whether the attribute's components are floating-point values.
        item: Component to convert.

    Returns:
        The component as a bool, int or float.

    Raises:
        TypeError: The component is not a bool or real number, or is a float that is not whole for an integer.
        ValueError: A number other than 0 or 1 is given for a bool, or an integer is too large for any float.
    """
    kind = str(attr.GetTypeName())
    is_bool_attribute = kind == "bool"
    if isinstance(item, str) and not is_bool_attribute:
        # The application host accepts numeric text for numbers, such as "3" for an int or "2.5" for a float.
        try:
            item = float(item) if floating else int(item)
        except ValueError:
            raise TypeError(f"{attr.GetPath()} takes a {kind} value, got {item!r}") from None
    if not isinstance(item, (bool, np.bool_, numbers.Real)):
        raise TypeError(f"{attr.GetPath()} takes a {kind} value, got {item!r}")
    if isinstance(item, (bool, np.bool_)):
        # Bools are 0 and 1 for numeric attributes, as for the application host.
        return bool(item) if is_bool_attribute else int(item)
    if is_bool_attribute:
        if item in (0, 1):
            return bool(item)
        raise ValueError(f"{attr.GetPath()} takes true or false, or 0 or 1, got {item!r}")
    if isinstance(item, numbers.Integral) and not floating:
        # A Python int keeps its value, so USD or the Gf constructor reports one outside the attribute's range.
        return int(item)
    try:
        number = float(item)
    except OverflowError as error:
        raise ValueError(f"{item!r} does not fit {kind} {attr.GetPath()}") from error
    if not floating:
        if number.is_integer():
            return int(number)
        raise TypeError(f"{attr.GetPath()} takes whole numbers, got {item!r}")
    # USD stores a number beyond a half or float as that type does, such as infinity, like the runtime write.
    return number


class AuthoringSession:
    """Keep a scene's edit layer across simulation resets.

    Examples assume the source scene contains a cube at ``/World/Cube``.

    Args:
        path: Original USD file; source layers remain unchanged by edits.
        clock: Monotonic clock in seconds that transform gesture leases are measured with. Each call reads it once;
            a result that is not a finite number is rejected.

    Raises:
        pxr.Tf.ErrorException: USD cannot open the source file, for example because it is missing or malformed.
        ValueError: USD returns no stage without raising an error.

    Example:

        .. code-block:: python

            from isaacsim.viewports.authoring import AuthoringSession

            session = AuthoringSession("scene.usda")
            print(session.revision)  # 0
    """

    def __init__(self, path: str, *, clock: Callable[[], float] = time.monotonic) -> None:
        from pxr import Usd

        self._clock = clock
        self._lock = threading.RLock()
        #: Stage composed from the source file and the edit layer.
        self.stage = Usd.Stage.Open(path)
        if not self.stage:
            raise ValueError(f"Cannot open authoring stage: {path}")
        #: Session layer that receives every edit.
        self.layer = self.stage.GetSessionLayer()
        self.stage.SetEditTarget(self.layer)
        #: Number of authored changes. ``edit`` and ``edit_many`` increase it when the edit layer changes; each
        #: transform ``update`` and ``cancel`` increases it.
        self.revision = 0
        self._transform: TransformGesture | None = None

    @ovpc.profile(
        name="AuthoringSession.compose",
        category="isaacsim.viewports.authoring",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def compose(self, viewer_root: str) -> str:
        """Compose the edit layer over a supplied scene root.

        Args:
            viewer_root: USD layer text, including any application-owned cameras or products.

        Returns:
            USD text merging edits and viewer definitions while preserving scene sublayers and references.
            An active gesture is completed.

        Example:

            .. code-block:: python

                root = session.stage.GetRootLayer().ExportToString()
                scene_text = session.compose(root)
                print(scene_text.startswith("#usda"))  # True
        """
        from pxr import Sdf, Usd, UsdUtils

        with self._lock:
            self._transform = None
            if self.layer.empty:
                return viewer_root
            root = Sdf.Layer.CreateAnonymous("viewer.usda")
            root.ImportFromString(viewer_root)
            paths, offsets = list(root.subLayerPaths), list(root.subLayerOffsets)
            root.subLayerPaths = []
            # Merge only the wrapper and edits; keep scene content in its original layers.
            composed = UsdUtils.FlattenLayerStack(Usd.Stage.Open(root, self.layer))
            composed.subLayerPaths = paths
            for index, offset in enumerate(offsets):
                composed.subLayerOffsets[index] = offset
            return composed.ExportToString()

    def attributes(self, path: str) -> dict[str, AttributeInfo]:
        """Inspect declared attribute types, metadata, and authoring support.

        Args:
            path: Absolute prim path in the authored stage.

        Returns:
            Attribute metadata keyed by name, or an empty mapping for a missing prim.

        Example:

            .. code-block:: python

                attributes = session.attributes("/World/Cube")
                print(attributes["size"]["type_name"])  # double
        """
        with self._lock:
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                return {}
            return {attr.GetName(): _describe(prim, attr) for attr in prim.GetAttributes()}

    def edit(self, path: str | Sdf.Path, name: str, value: Any, *, apply: Callable[[], None] | None = None) -> None:
        """Author one typed value and roll back the edit if application fails.

        Args:
            path: Absolute prim path, as a string or ``Sdf.Path``.
            name: Attribute name.
            value: Value compatible with the declared USD type and allowed tokens.
            apply: Optional callback invoked after authoring, under the session lock. Runtime writes must occur in a UI
                activation.

        Raises:
            ValueError: The attribute is unsupported, the value does not fit the attribute or is refused, or another
                gesture is active; ``edit_many`` lists the rules.
            TypeError: The value has the wrong type for the attribute, or the path or name has the wrong type.

        Example:

            .. code-block:: python

                session.edit("/World/Cube", "size", 2.0)
                print(session.stage.GetPrimAtPath("/World/Cube").GetAttribute("size").Get())  # 2.0
        """
        self.edit_many([(path, name, value)], apply=apply)

    @ovpc.profile(
        name="AuthoringSession.edit_many",
        category="isaacsim.viewports.authoring",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def edit_many(
        self, edits: Sequence[tuple[str | Sdf.Path, str, Any]], *, apply: Callable[[], None] | None = None
    ) -> None:
        """Author a batch with one revision and restore the edit layer on failure.

        Runtime application must run in a participant activation. A failing callback
        restores USD opinions only; the caller must stop or restore partial runtime writes.

        Each value is converted to its attribute's USD type, accepting what the application host accepts for
        client values. Bool, numeric and time code attributes take a value or a one-element sequence, vector
        attributes a sequence of numbers, and matrix attributes their row-major values. Bool attributes take 0 and
        1; numeric attributes take bools as 0 and 1 and numeric text such as ``"3"``; integer attributes take whole
        floats such as ``2.0``. Explicit NaN and infinity are authored as given, and a finite number beyond a
        ``half`` or ``float`` attribute's range is stored as that type stores it, such as infinity.

        Args:
            edits: Prim path (a string or ``Sdf.Path``), attribute name, and complete typed value for each edit.
            apply: Optional runtime callback, invoked once under the session lock.

        Raises:
            ValueError: A target is unsupported; a value has the wrong number of components, is a number other than
                0 or 1 for a bool, is an integer out of the attribute's range or too large for any float, is not an
                allowed token, or is refused by USD; or a gesture is active.
            TypeError: A value has the wrong type for its attribute, including text that is not a number and a
                float that is not whole for an integer attribute, or a path is not a string or ``Sdf.Path``, or a
                name is not a string.

        Example:

            .. code-block:: python

                session.edit_many([("/World/A", "size", 2.0), ("/World/B", "size", 2.0)])
        """
        from pxr import Sdf, Tf

        with self._lock:
            self.require_idle()
            prepared = []
            for path, name, value in edits:
                if not isinstance(path, (str, Sdf.Path)) or not isinstance(name, str):
                    raise TypeError(
                        f"An edit's prim path must be a string or Sdf.Path and its attribute name a string, got "
                        f"{path!r} and {name!r}"
                    )
                path = str(path)
                prim = self.stage.GetPrimAtPath(path)
                # USD raises for an empty attribute name instead of returning an invalid attribute.
                attr = prim.GetAttribute(name) if prim and name else None
                metadata = _describe(prim, attr) if attr else None
                if not metadata or not metadata["writable"]:
                    raise ValueError(f"{path}.{name} does not support durable authoring")
                value = _typed_value(attr, value)
                allowed = metadata["allowed_values"]
                if allowed and value not in allowed:
                    raise ValueError(f"{path}.{name}: Expected one of {allowed}, got {value!r}")
                prepared.append((attr, value))
            with self._layer_transaction() as before:
                for attr, value in prepared:
                    # USD reports a rejected value, such as an out-of-range integer, as an error, not a False return.
                    try:
                        attr.Set(value)
                    except (Tf.ErrorException, OverflowError) as error:
                        raise ValueError(f"USD rejected the value {value!r} authored to {attr.GetPath()}") from error
                if apply is not None:
                    apply()
            if self.layer.ExportToString() != before:
                self.revision += 1

    def can_transform(self, path: str) -> bool:
        """Check whether a prim supports direct transform authoring.

        Args:
            path: Absolute prim path.

        Returns:
            Whether the prim is transformable and outside instance proxies and prototypes.

        Example:

            .. code-block:: python

                print(session.can_transform("/World/Cube"))  # True
        """
        with self._lock:
            return can_transform(self.stage, path)

    def selection_frame(
        self, paths: Sequence[str], matrices: Mapping[str, Sequence[float]] | None = None
    ) -> SelectionFrame:
        """Describe a group pivot at the combined bounds center and its effective transform roots.

        The last selected prim supplies the local axes. Descendants inheriting a
        selected ancestor's transform are excluded from the write targets.

        Args:
            paths: Ordered selected prim paths, including the active prim last.
            matrices: Optional frame-matched world matrices of 16 row-major values, keyed by selected path.

        Returns:
            Selected paths, effective roots, pivot matrix and its capture key.

        Raises:
            ValueError: A target is unsupported, mirrored, singular, or the group exceeds 128 prims.
            KeyError: ``matrices`` omits a selected path.

        Example:

            .. code-block:: python

                frame = session.selection_frame(["/World/A", "/World/B"])
                print(frame["roots"])
        """
        with self._lock:
            return selection_frame(self.stage, paths, matrices)

    def require_idle(self) -> None:
        """Reject overlapping edits, releasing an expired transform gesture first.

        Raises:
            ValueError: A transform gesture is still active, or the clock returned a time that is not finite.
            TypeError: The clock returned a value that is not a number.

        Example:

            .. code-block:: python

                session.require_idle()
                session.edit("/World/Cube", "size", 1.5)
        """
        with self._lock:
            self._require_idle(self._now())

    @ovpc.profile(
        name="AuthoringSession.transform",
        category="isaacsim.viewports.authoring",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def transform(
        self,
        owner: str,
        body: Mapping[str, Any],
        *,
        apply: Callable[[str, np.ndarray], None] | None = None,
    ) -> TransformPose:
        """Author an ordered world-space transform gesture.

        ``begin`` captures the selection and its pivot. ``update`` authors each effective root once as a single
        matrix operation. ``heartbeat`` renews the gesture, ``end`` finishes it, and ``cancel`` restores the edit
        layer from before ``begin``. A gesture that receives no command for 3 seconds expires, and later commands
        for it are rejected.

        Args:
            owner: Client identity that owns the gesture.
            body: ``action`` (``"begin"``, ``"update"``, ``"heartbeat"``, ``"end"`` or ``"cancel"``), ``path`` or a
                ``paths`` list, ``gesture`` identifier, and a nonnegative integer ``sequence`` that increases within
                the gesture. ``begin`` accepts a ``space`` of ``"Local"`` (the default) or ``"World"`` for the scale
                axes. Updates also carry ``position``, xyzw ``orientation``, and optional relative ``scale``.
            apply: Optional callback receiving each effective root's path and local matrix during update or cancel,
                under the session lock. The caller supplies an active UI simulation view when synchronizing runtime
                state. A callback exception propagates after the edit layer is restored and ends the gesture.

        Returns:
            Current gesture position and xyzw orientation.

        Raises:
            ValueError: A field is malformed: ``action`` is not a supported action, ``gesture`` is not a nonempty
                string, ``sequence`` is not a nonnegative int, ``path`` is not a string or ``paths`` not a list of
                strings, or the ``space`` of ``begin`` is not ``"Local"`` or ``"World"``. Or the gesture is stale,
                expired or belongs to another owner, another gesture is active at ``begin``, the selection is
                unsupported, or the pose or scale is invalid. Or the clock returned a time that is not finite; the
                session is then unchanged.
            TypeError: ``owner`` is not a string, or the clock returned a value that is not a number.
            KeyError: ``body`` omits ``action``, ``path``, ``gesture`` or ``sequence``, or an update omits
                ``position`` or ``orientation``.
            numpy.linalg.LinAlgError: A parent transform is singular or rotation decomposition does not converge.

        Example:

            .. code-block:: python

                gesture = {"path": "/World/Cube", "gesture": "move-cube", "action": "begin", "sequence": 0}
                pose = session.transform("editor", gesture)
                session.transform("editor", gesture | {"action": "update", "sequence": 1,
                    "position": [2, 0, 3], "orientation": pose["orientation"]})
                session.transform("editor", gesture | {"action": "end", "sequence": 2})
                print(session.revision)  # Increases when an update is authored.
        """
        if not isinstance(owner, str):
            raise TypeError(f"The gesture owner must be a string, got {type(owner).__name__}")
        action, gesture_id, sequence = body["action"], body["gesture"], body["sequence"]
        # One path is the selection of one prim; every gesture uses the same selection engine.
        paths = body["paths"] if "paths" in body else [body["path"]]
        # Only begin reads the scale axes; later commands ignore the field.
        space = body.get("space", "Local") if action == "begin" else "Local"
        if not isinstance(action, str) or action not in _TRANSFORM_ACTIONS:
            raise ValueError(f"Unsupported transform action {action!r}")
        if not isinstance(gesture_id, str) or not gesture_id:
            raise ValueError(f"The gesture identifier must be a nonempty string, got {gesture_id!r}")
        if type(sequence) is not int or sequence < 0:
            raise ValueError(f"Manipulation sequence must be a nonnegative integer, got {sequence!r}")
        if not isinstance(paths, (list, tuple)) or not all(isinstance(path, str) for path in paths):
            raise ValueError(f"The gesture path must be a string and paths a list of strings, got {paths!r}")
        if space not in _TRANSFORM_SPACES:
            raise ValueError(f"The gesture space must be 'Local' or 'World', got {space!r}")
        identity = (owner, gesture_id, tuple(paths))
        with self._lock:
            # Read the clock once, before any change, for both the expiry check and the renewal.
            now = self._now()
            self._release_expired_gesture(now)
            if action == "begin":
                self._require_idle(now)
                self._transform = TransformGesture(self.stage, identity, sequence, space, self.layer.ExportToString())
            gesture = self._transform
            if gesture is None or gesture.identity != identity:
                raise ValueError("The authoring gesture expired or belongs to another client")
            if sequence <= gesture.sequence:
                raise ValueError(f"Manipulation sequence must increase past {gesture.sequence}, got {sequence}")
            if action == "update":
                pose, locals_ = gesture.prepare_update(
                    body["position"], body["orientation"], body.get("scale", (1.0, 1.0, 1.0))
                )
                try:
                    with self._layer_transaction():
                        gesture.author(self.stage, locals_)
                        if apply is not None:
                            for path, local in locals_.items():
                                apply(path, local)
                except Exception:
                    self._transform = None
                    raise
                gesture.pose = pose
                self.revision += 1
            elif action == "cancel":
                self._transform = None
                with self._layer_transaction():
                    self.layer.ImportFromString(gesture.before)
                    if apply is not None:
                        for path, local in gesture.initial_locals().items():
                            apply(path, local)
                self.revision += 1
            elif action == "end":
                self._transform = None
            gesture.sequence, gesture.deadline = sequence, now + GESTURE_LEASE_SECONDS
            return {"position": list(gesture.pose["position"]), "orientation": list(gesture.pose["orientation"])}

    @ovpc.profile(
        name="AuthoringSession.export",
        category="isaacsim.viewports.authoring",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def export(self, path: str) -> None:
        """Export the composed authored scene to a new USD file.

        Args:
            path: New destination ending in .usd, .usda, or .usdc.

        Raises:
            ValueError: The extension is unsupported, the destination exists, or USD reports that the export
                failed without raising an error.
            pxr.Tf.ErrorException: USD cannot write the destination, for example because its directory is
                missing or not writable.

        Example:

            .. code-block:: python

                session.export("edited-scene.usda")
                # Open the new file to recover authored edits; live physics poses are excluded.
        """
        target = Path(path).expanduser().resolve()
        if target.suffix.lower() not in {".usd", ".usda", ".usdc"}:
            raise ValueError(f"Save path must end in .usd, .usda, or .usdc: {path}")
        if target.exists():
            raise ValueError(f"Save As requires a new file; existing files are not overwritten: {target}")
        with self._lock:
            if not self.stage.Export(str(target)):
                raise ValueError(f"USD could not save the scene to {target}")

    def _now(self) -> float:
        """Read the session clock.

        Returns:
            The clock's time in seconds.

        Raises:
            TypeError: The clock returned a bool or a value that is not a real number.
            ValueError: The clock returned a time that is not finite.
        """
        now = self._clock()
        if isinstance(now, bool) or not isinstance(now, numbers.Real):
            raise TypeError(f"The clock must return a float, got {type(now).__name__}")
        if not math.isfinite(now):
            raise ValueError("The clock must return a finite time")
        return float(now)

    def _release_expired_gesture(self, now: float) -> None:
        """Drop the transform gesture when its lease has expired at ``now``. The caller holds the session lock.

        Args:
            now: Current time on the session clock.
        """
        if self._transform and self._transform.deadline <= now:
            self._transform = None

    def _require_idle(self, now: float) -> None:
        """Release an expired gesture and reject an active one. The caller holds the session lock.

        Args:
            now: Current time on the session clock.

        Raises:
            ValueError: A transform gesture is active.
        """
        self._release_expired_gesture(now)
        if self._transform:
            raise ValueError("Finish the transform gesture before editing other attributes")

    @contextmanager
    def _layer_transaction(self) -> Iterator[str]:
        """Restore the edit layer when the block raises. The caller holds the session lock.

        Yields:
            Edit layer text from before the block.
        """
        before = self.layer.ExportToString()
        try:
            yield before
        except Exception:
            self.layer.ImportFromString(before)
            raise
