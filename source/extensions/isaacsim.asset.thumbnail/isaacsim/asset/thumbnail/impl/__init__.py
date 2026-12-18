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

"""Renderer-independent asset thumbnail generation built on the SimReady review stage."""

from isaacsim.asset.thumbnail.impl.asset import STUB_PRIM_PATH, inspect_asset, refresh_loaded_layer, write_capture_stub
from isaacsim.asset.thumbnail.impl.layout import THUMBS_FOLDER, compute_output_path
from isaacsim.asset.thumbnail.impl.look import CAMERA_PRIM_NAME, LIGHTING_PRIM_NAME, SETUP_PRIM_NAME, save_look
from isaacsim.asset.thumbnail.impl.models import (
    AssetReport,
    Background,
    CaptureAttempt,
    CaptureError,
    ImageCheck,
    Resolution,
    ReviewStage,
    ThumbnailError,
    ThumbnailRequest,
    ThumbnailResult,
    ThumbnailStatus,
)
from isaacsim.asset.thumbnail.impl.pipeline import CaptureFunction, ReviewBuilder, generate_thumbnail
from isaacsim.asset.thumbnail.impl.review import (
    SUPPORTED_SIMREADY_THUMBNAIL_VERSION,
    build_review_stage,
    default_setup_layer,
    matte_transparent,
    update_review_stage,
)
from isaacsim.asset.thumbnail.impl.validation import check_image

__all__ = [
    "AssetReport",
    "Background",
    "CAMERA_PRIM_NAME",
    "CaptureAttempt",
    "CaptureError",
    "CaptureFunction",
    "ImageCheck",
    "LIGHTING_PRIM_NAME",
    "Resolution",
    "ReviewBuilder",
    "ReviewStage",
    "SETUP_PRIM_NAME",
    "STUB_PRIM_PATH",
    "SUPPORTED_SIMREADY_THUMBNAIL_VERSION",
    "THUMBS_FOLDER",
    "ThumbnailError",
    "ThumbnailRequest",
    "ThumbnailResult",
    "ThumbnailStatus",
    "build_review_stage",
    "check_image",
    "compute_output_path",
    "default_setup_layer",
    "generate_thumbnail",
    "inspect_asset",
    "matte_transparent",
    "refresh_loaded_layer",
    "save_look",
    "update_review_stage",
    "write_capture_stub",
]
