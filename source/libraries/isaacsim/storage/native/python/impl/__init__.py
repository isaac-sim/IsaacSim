# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Implementation exports for asset storage locations."""

from isaacsim.storage.native.impl.assets import get_asset_root_path, get_assets_root_path

__all__ = ["get_asset_root_path", "get_assets_root_path"]
