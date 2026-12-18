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

"""Thumbnail output paths."""

from __future__ import annotations

from pathlib import Path

from isaacsim.asset.thumbnail.impl.models import Background, Resolution

__all__ = ["THUMBS_FOLDER", "compute_output_path"]

#: Folder beside the asset that holds generated thumbnails.
THUMBS_FOLDER = ".thumbs"


def compute_output_path(asset_path: Path, resolution: Resolution, background: Background) -> Path:
    """Compute the default PNG path for an asset.

    The layout matches the Omniverse/Nucleus convention used by the existing Isaac Sim thumbnails, with the folder
    named after the real image size: `<asset dir>/.thumbs/<W>x<H>/<file>.png` for dark, and
    `<file>_light.png` / `<file>_transparent.png` for the other backgrounds, where `<file>` keeps the USD extension.

    Args:
        asset_path: USD file the thumbnail belongs to.
        resolution: Image size, which names the folder.
        background: Background preset, which suffixes non-dark file names.

    Returns:
        Absolute PNG path.

    Example:

    .. code-block:: python

        >>> from pathlib import Path
        >>> from isaacsim.asset.thumbnail import Background, Resolution, compute_output_path
        >>> compute_output_path(Path("/assets/robot.usd"), Resolution(512, 512), Background.LIGHT).as_posix()
        '/assets/.thumbs/512x512/robot.usd_light.png'
    """
    asset = Path(asset_path).absolute()
    suffix = "" if background is Background.DARK else f"_{background.value}"
    return asset.parent / THUMBS_FOLDER / resolution.folder_name / f"{asset.name}{suffix}.png"
