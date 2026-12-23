# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Prepare typed property updates and derived transforms before publishing any value."""

from __future__ import annotations

from collections.abc import Callable, Iterator, Mapping, Sequence
from http import HTTPStatus
from typing import Any

import numpy as np
from isaacsim.common.exceptions import StatusCode, StatusError

from .external_client import ExternalWrite
from .stage_access import (
    DECLARED_STRING_REASON,
    INTERNED_TEXT_REASON,
    LOCAL_MATRIX_ATTRIBUTE,
    RESET_XFORM_STACK_ATTRIBUTE,
    TEXT_TYPES,
    declared_strings,
    describe_attribute,
    encode_value,
    is_text,
)
from .transport import ServiceError
from .worldstate import native_error
from .worldstate_codec import invalid, stored_kind, unsupported


def _read_property_rows(view: Any, paths: Sequence[str], name: str) -> Iterator[Any]:
    """Read and transfer a compatible column once, falling back for mixed or incomplete storage.

    Args:
        view: Activation-scoped data view.
        paths: Absolute prim paths, in row order.
        name: Attribute to read.

    Yields:
        One single-row sample per path, in ``paths`` order.

    Raises:
        ServiceError: A native read fails or a per-path read does not return exactly one row.
    """  # noqa: DOC501
    try:
        samples = view.read(list(paths), name)
        values = samples.numpy() if hasattr(samples, "numpy") else samples
    except StatusError as error:
        if len(paths) == 1 or error.code not in (StatusCode.INVALID_ARGUMENT, StatusCode.NOT_SUPPORTED):
            raise native_error(error) from error
    else:
        if len(values) == len(paths):
            for index in range(len(paths)):
                yield values[index : index + 1]
            return

    for path in paths:
        try:
            samples = view.read([path], name)
            values = samples.numpy() if hasattr(samples, "numpy") else samples
        except StatusError as error:
            raise native_error(error) from error
        if len(values) != 1:
            raise invalid(f"{path}.{name} has an incomplete property column")
        yield values


def prepare_properties(
    stage: Any,
    world: Any,
    view: Any,
    writes: Sequence[ExternalWrite],
    *,
    authoring: Any,
    component: int | None,
    arms: Mapping[tuple[str, str], str] | None = None,
) -> Callable[[], None]:
    """Validate every row and return a transaction publishing values and recomposed transforms.

    Args:
        stage: Property metadata and transform composition service.
        world: World accepting the batch.
        view: Active external participant view.
        writes: Decoded typed attribute columns.
        authoring: Durable authoring session, or None for runtime edits.
        component: Zero-based component index to edit, or None to replace the whole value; other components
            keep their current values. A scalar or text value has only component 0, the whole value; a numeric
            vector or one-dimensional array, after one trailing unit axis is dropped, has one per element.
        arms: The server's wire arm of each ``(path, attribute)``; a target without one takes its kind from its
            declaration or its value.

    Returns:
        Callback to apply the complete validated batch during this activation.

    Raises:
        ServiceError: The authoring session is not idle, or a target, value, type, component, or transform stack
            is invalid.
    """  # noqa: DOC501
    replacement = {}
    columns = []
    durable = []
    transforms = {}
    if authoring is not None:
        try:
            authoring.require_idle()
        except ValueError as error:
            raise ServiceError(HTTPStatus.PRECONDITION_FAILED, "PRECONDITION_FAILED", str(error)) from error
    attributes = {write.attribute for write in writes}
    # Refused before any value of the batch is read or published, so a refusal leaves every column as it was.
    if read_only := sorted(attributes & declared_strings()):
        raise invalid(f"{read_only[0]} is not editable: {DECLARED_STRING_REASON}")
    if any(name.startswith("xformOp:") for name in attributes) and attributes & {
        LOCAL_MATRIX_ATTRIBUTE,
        "omni:fabric:worldMatrix",
    }:
        raise invalid("A transform batch cannot also replace its derived matrices")
    for write in writes:
        rows = []
        samples = _read_property_rows(view, write.paths, write.attribute)
        for index, (path, sample) in enumerate(zip(write.paths, samples, strict=True)):
            current = sample[0]
            metadata = describe_attribute(write.attribute, current)
            if world.authoring is not None:
                declared = world.authoring.attributes(path).get(write.attribute)
                if not declared:
                    raise invalid(f"{path}.{write.attribute} has no authoring support")
                metadata.update(declared)
                if declared["type_name"].removesuffix("[]") in TEXT_TYPES and not is_text(current):
                    raise invalid(f"{path}.{write.attribute} is not editable: {INTERNED_TEXT_REASON}")
            if not metadata["writable"]:
                raise invalid(f"{path}.{write.attribute} is not editable")
            arm = (arms or {}).get((path, write.attribute))
            kind = stored_kind(write.attribute, declared=metadata.get("type_name") or None, arm=arm, sample=sample)
            if kind != write.kind:
                raise invalid(f"{path}.{write.attribute} requires packed_{kind}")
            value = write.values[index]
            if isinstance(value, np.ndarray):
                if np.asarray(current).size != value.size:
                    raise unsupported("Changing an attribute's shape is not supported")
                value = value.tolist()
            elif isinstance(value, np.generic):
                value = value.item()
            preserve = None
            if component is not None:
                # A scalar or text has lane 0 alone; a vector or array has its elements, past one trailing unit axis.
                shape = () if isinstance(current, str) else np.shape(current)
                shape = shape[:-1] if len(shape) > 1 and shape[-1] == 1 else shape
                numeric = isinstance(current, str) or np.asarray(current).dtype.kind in "biuf"
                if component >= (shape or (1,))[0] or len(shape) > 1 or not numeric or kind.startswith("matrix"):
                    raise invalid(f"{path}.{write.attribute} has no editable component {component}")
                if shape:
                    edited = np.asarray(current).reshape(-1).tolist()
                    edited[component] = np.asarray(value).reshape(-1).tolist()[component]
                    value = edited
                    preserve = np.array(current, copy=True)
            allowed = metadata.get("allowed_values")
            if allowed is not None and value not in allowed:
                raise invalid(f"{path}.{write.attribute} expected one of {allowed}")
            try:
                checked = value
                if preserve is not None:
                    checked = np.zeros_like(preserve).reshape(-1).tolist()
                    checked[component] = value[component]
                with np.errstate(over="raise", invalid="raise"):
                    encoded = encode_value(current, checked, write.attribute)
                if isinstance(encoded, np.ndarray) and encoded.dtype.kind == "f" and not np.isfinite(encoded).all():
                    raise ValueError("Value exceeds the runtime storage range")
                if preserve is not None:
                    preserve.reshape(-1)[component] = encoded.reshape(-1)[component]
                    encoded = preserve[np.newaxis, ...]
            except (ValueError, TypeError, OverflowError, FloatingPointError) as error:
                raise invalid(str(error)) from error
            replacement[path, write.attribute] = encoded
            rows.append(encoded)
            durable.append((path, write.attribute, value))
            if write.attribute.startswith("xformOp:"):
                transforms[path] = write.attribute
        # Native admission is per (prim path, attribute), so disjoint dtype groups may
        # publish separately without promoting rows to a different storage type.
        groups = {}
        for path, row in zip(write.paths, rows, strict=True):
            key = (row.dtype.str, row.shape[1:]) if isinstance(row, np.ndarray) else ("text",)
            targets, grouped = groups.setdefault(key, ([], []))
            targets.append(path)
            grouped.append(row)
        for targets, grouped in groups.values():
            values = (
                np.concatenate(grouped) if isinstance(grouped[0], np.ndarray) else [v for row in grouped for v in row]
            )
            columns.append((targets, write.attribute, values))

    composed: dict[str, np.ndarray] = {}

    def first(path: str, name: str) -> np.ndarray | None:
        try:
            result = view.read([path], name)
        except Exception:  # noqa: BLE001 - a prim without the attribute
            return None
        return np.asarray(result.numpy() if hasattr(result, "numpy") else result)[0]

    def batch_world(path: str) -> np.ndarray | None:
        """World matrix of a prim from the locals this batch composes, or None when no edit affects it."""
        if not path or not any(edited == path or path.startswith(edited + "/") for edited in composed):
            return None
        local = composed.get(path)
        if local is None:
            stored = first(path, LOCAL_MATRIX_ATTRIBUTE)
            local = np.eye(4) if stored is None else np.asarray(stored, dtype=float).reshape(4, 4)
        reset = first(path, RESET_XFORM_STACK_ATTRIBUTE)
        if reset is not None and bool(np.asarray(reset).reshape(-1)[0]):
            return local
        parent = path.rsplit("/", 1)[0]
        parent_world = batch_world(parent)
        # Above the batch's edits, the nearest ancestor with a world matrix places the prim, as for a single edit.
        ancestor = parent
        while parent_world is None and ancestor:
            stored = first(ancestor, "omni:fabric:worldMatrix")
            parent_world = None if stored is None else np.asarray(stored, dtype=float).reshape(4, 4)
            ancestor = ancestor.rsplit("/", 1)[0]
        return local if parent_world is None else local @ parent_world

    class Overlay:
        """Read all proposed transform operations together when recomposing a prim."""

        def read(self, paths: list[str], name: str) -> Any:
            """Read a prepared operation, a world the batch's edited ancestors move, or the current input."""
            key = paths[0], name
            if len(paths) == 1 and name == "omni:fabric:worldMatrix":
                world = batch_world(paths[0])
                if world is not None:
                    return world.reshape(1, 16)
            return replacement[key] if len(paths) == 1 and key in replacement else view.read(paths, name)

    # Compose ancestors first, so a body placed under an edited ancestor uses the ancestor's new world.
    for path, name in sorted(transforms.items(), key=lambda item: item[0].count("/")):
        local = stage._recomposed(Overlay(), path, name, replacement[path, name])
        if local is None:
            raise invalid(f"{path} has an unsupported transform operation stack")
        composed[path] = local.reshape(4, 4)
    if composed:
        columns.append(
            (list(transforms), LOCAL_MATRIX_ATTRIBUTE, np.stack([composed[path].reshape(16) for path in transforms]))
        )

    def publish() -> None:
        def apply() -> None:
            pending = list(columns)
            sync = getattr(world, "authoring_sync", None)
            if authoring is not None and sync is not None and transforms:
                # Compute descendant poses once from the fully authored batch. Cameras that
                # were themselves edited already have a local matrix in `columns`.
                pending.extend(sync.world_pose_columns(view, list(transforms), local_paths=set(transforms)))
            for paths, name, values in pending:
                view.write(paths, name, values)

        if authoring is None:
            apply()
        else:
            authoring.edit_many(durable, apply=apply)

    return publish
