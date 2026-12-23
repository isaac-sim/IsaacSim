# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Compose authored transforms with authoritative physics body poses."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

import numpy as np
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.viewports.authoring.bindings._bindings import read_capture_value

if TYPE_CHECKING:
    from isaacsim.common.interfaces import IContext

__all__ = ["parent_world_matrix", "world_matrix"]


def read_optional(view: IContext, path: str, attribute: str, default: Any = None) -> Any:
    """Read an optional transform attribute, treating absent transform properties as defaults.

    Args:
        view: Active data context.
        path: Absolute prim path.
        attribute: Attribute name.
        default: Value returned when the attribute is absent.

    Returns:
        Attribute value or the supplied default.

    Raises:
        StatusError: The read fails for a reason other than a missing attribute or prim.
    """
    try:
        return read_capture_value(view, path, attribute)
    except StatusError as error:
        if (error.code != StatusCode.INVALID_ARGUMENT or "absent" not in error.details) and error.code not in (
            StatusCode.NOT_FOUND,
            StatusCode.OUT_OF_RANGE,
        ):
            raise
        return default


def _resets_transform_stack(view: IContext, path: str) -> bool:
    """Return whether a prim's local transform ignores its ancestors.

    Physics publishes a body's world pose below a runtime ``omni:resetXformStack`` that USD's op order does not
    record, so both spellings count.

    Args:
        view: Active data context.
        path: Absolute prim path.

    Returns:
        Whether the prim resets the transform stack.
    """
    return bool(read_optional(view, path, "omni:resetXformStack", False)) or "!resetXformStack!" in read_optional(
        view, path, "xformOpOrder", ()
    )


def world_matrix(view: IContext, path: str, bodies: set[str] | None = None) -> np.ndarray:
    """Compose a world matrix using physics world poses and transform reset stacks.

    Args:
        view: Active participant simulation view.
        path: Absolute prim path.
        bodies: Known physics body paths, or None to read rigid-body enablement on each ancestor.

    Returns:
        A row-vector 4 by 4 world transform.

    Raises:
        StatusError: A transform read fails for a reason other than a missing attribute or prim.

    Example:

        .. code-block:: python

            matrix = world_matrix(view, "/World/Cube/Camera", {"/World/Cube"})
            print(matrix.shape)  # (4, 4)
    """
    result = np.eye(4)
    while path and path != "/":
        is_body = (
            path in bodies if bodies is not None else bool(read_optional(view, path, "physics:rigidBodyEnabled", False))
        )
        if is_body:
            return result @ np.asarray(read_capture_value(view, path, "omni:fabric:worldMatrix")).reshape(4, 4)
        result = result @ np.asarray(read_optional(view, path, "omni:xform", np.eye(4))).reshape(4, 4)
        if _resets_transform_stack(view, path):
            break
        path = path.rsplit("/", 1)[0]
    return result


def parent_world_matrix(view: IContext, path: str, bodies: set[str] | None = None) -> np.ndarray:
    """Return the world transform that a prim's local transform is relative to.

    This is the identity when the prim resets the transform stack, and otherwise the world matrix of its parent,
    composed like :func:`world_matrix`. Multiply a desired row-vector world matrix by its inverse to get the local
    transform to author.

    Args:
        view: Active participant simulation view.
        path: Absolute prim path.
        bodies: Known physics body paths, or None to read rigid-body enablement on each ancestor.

    Returns:
        A row-vector 4 by 4 world transform.

    Raises:
        StatusError: A transform read fails for a reason other than a missing attribute or prim.

    Example:

        .. code-block:: python

            local = desired_world @ np.linalg.inv(parent_world_matrix(view, "/World/Camera"))
            view.write("/World/Camera", "omni:xform", local.reshape(1, 16))
    """
    if _resets_transform_stack(view, path):
        return np.eye(4)
    return world_matrix(view, path.rsplit("/", 1)[0], bodies)
