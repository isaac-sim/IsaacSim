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

"""Thumbnail generation after an asset import, for the URDF and MJCF importers."""

from __future__ import annotations

import asyncio
from pathlib import Path

import carb
from isaacsim.asset.thumbnail.impl.kit_worker import run_in_worker
from isaacsim.asset.thumbnail.impl.models import ThumbnailRequest, ThumbnailResult, ThumbnailStatus

__all__ = ["IMPORT_THUMBNAIL_TOOLTIP", "generate_thumbnail_after_import", "schedule_thumbnail_after_import"]

#: Tooltip for the importers' "Generate Thumbnail" option.
IMPORT_THUMBNAIL_TOOLTIP = (
    "After import, render a 256x256 thumbnail of the imported USD into .thumbs/256x256 beside it. "
    "Runs in a background Isaac Sim process; the import is not delayed and the stage is not changed."
)


def _notify(message: str, *, ok: bool) -> None:
    try:
        from omni.kit.notification_manager import NotificationStatus, post_notification
    except ImportError:
        return
    post_notification(message, status=NotificationStatus.INFO if ok else NotificationStatus.WARNING)


async def generate_thumbnail_after_import(usd_path: str | Path) -> ThumbnailResult:
    """Generate the default thumbnail for an imported USD file and report the outcome.

    Failures are logged and reported as notifications; they never raise, so an import cannot fail because of its
    thumbnail.

    Args:
        usd_path: Top-level USD file written by the importer.

    Returns:
        The thumbnail result.

    Example:

        .. code-block:: python

            from isaacsim.asset.thumbnail import generate_thumbnail_after_import

            result = await generate_thumbnail_after_import("/data/imported_robot.usd")
    """
    request = ThumbnailRequest(Path(usd_path))
    result = (await run_in_worker([request]))[0]
    if result.status is ThumbnailStatus.CAPTURED:
        carb.log_info(f"Import thumbnail written: {result.output_path}")
        _notify(f"Thumbnail created: {result.output_path.name}", ok=True)
    else:
        carb.log_warn(f"Import thumbnail for {usd_path} failed: {result.message}")
        _notify(f"Thumbnail for {Path(usd_path).name} failed: {result.message}", ok=False)
    return result


def schedule_thumbnail_after_import(usd_path: str | Path) -> asyncio.Future:
    """Start `generate_thumbnail_after_import` in the background and return immediately.

    Args:
        usd_path: Top-level USD file written by the importer.

    Returns:
        Future for the thumbnail result.

    Example:

        .. code-block:: python

            from isaacsim.asset.thumbnail import schedule_thumbnail_after_import

            task = schedule_thumbnail_after_import("/data/imported_robot.usd")
    """
    return asyncio.ensure_future(generate_thumbnail_after_import(usd_path))
