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

"""Resolve portable asset locations in floating-gripper definitions."""

from __future__ import annotations

from pathlib import Path

from ._definitions import resolve_definition_asset_path_async


async def resolve_floating_gripper_asset_path_async(
    asset_path: str,
    *,
    assets_root: str | None = None,
    base_dir: str | Path | None = None,
    verify: bool = True,
) -> str:
    """Resolve a gripper asset URI, local file, definition-relative file, or assets-root fragment.

    Resolution prefers a URI with a scheme, then an existing absolute local file,
    then an existing file relative to ``base_dir``. Anything else is appended to
    the configured assets root. This preserves fragments such as
    ``/Isaac/Robots/Ufactory/xarm_gripper/xarm_gripper.usd``, which also look like
    absolute POSIX paths. Missing local files therefore fall through to the root;
    use a ``file://`` URI to explicitly require a local location.

    The assets root is queried only for fragments. Relative paths use the
    definition directory, never the process working directory. Without
    ``base_dir``, a relative path is an assets-root fragment. Verification checks
    the resulting location, not its transitive USD references or physics setup.

    Args:
        asset_path: Location authored in the definition.
        assets_root: Explicit asset root, or None to resolve the configured root on demand.
        base_dir: Definition's local directory, or None when it has no source directory.
        verify: Check accessibility of the resolved location. Local existence checks
            used to distinguish the four forms still run when this is False.

    Returns:
        Location suitable for a USD reference.

    Raises:
        ValueError: If the authored path is empty or verification fails.
        RuntimeError: If an assets-root fragment needs an unavailable root.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import resolve_floating_gripper_asset_path_async

        >>> print(await resolve_floating_gripper_asset_path_async(  # doctest: +NO_CHECK
        ...     "overlay.usda", base_dir="/data/my_gripper"))
        /data/my_gripper/overlay.usda
    """
    return await resolve_definition_asset_path_async(
        asset_path, label="Gripper", assets_root=assets_root, base_dir=base_dir, verify=verify
    )
