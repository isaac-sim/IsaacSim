# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Resolve the configured Isaac Sim asset root."""

from __future__ import annotations

import ntpath
import os
import warnings

_DEFAULT_ASSET_ROOT = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.3"


def get_asset_root_path() -> str:
    """Return the configured root directory or URL for Isaac Sim assets.

    Read ``ISAACSIM_ASSET_ROOT`` on each call and strip surrounding whitespace.
    An unset, empty, or whitespace-only value selects the public Isaac asset
    collection. Remove trailing slashes and backslashes,
    preserving filesystem roots such as ``/`` and ``C:/``. Relative paths remain
    relative; no filesystem or network access is performed.

    Returns:
        The asset root selected from the environment or the public default.

    Example:

    .. code-block:: python

        >>> from isaacsim.storage.native import get_asset_root_path

        >>> get_asset_root_path()  # doctest: +NO_CHECK
        'https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.3'
    """
    root = os.environ.get("ISAACSIM_ASSET_ROOT", "").strip() or _DEFAULT_ASSET_ROOT
    scheme, separator, location = root.partition("://")
    if separator:
        return scheme + separator + (location.rstrip("/\\") or location[:1])
    drive, path = ntpath.splitdrive(root)
    return drive + (path.rstrip("/\\") or path[:1])


def get_assets_root_path() -> str:
    """Return the configured asset root using the deprecated plural name.

    .. deprecated:: 7.0.0a2
        Use :func:`get_asset_root_path` instead.

    Returns:
        The root returned by :func:`get_asset_root_path`.
    """
    warnings.warn(
        "get_assets_root_path() is deprecated; use get_asset_root_path() instead.",
        DeprecationWarning,
        stacklevel=2,
    )
    return get_asset_root_path()
