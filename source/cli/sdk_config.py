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


"""Read SDK catalog settings for source builds."""

from __future__ import annotations

import sys
import tomllib
from pathlib import Path


def load_sdk_config(package_root: Path, *, public: bool = False) -> dict:
    """Load defaults, then replace settings supplied by an optional local overlay.

    Args:
        package_root: Directory containing the SDK configuration.
        public: Use only the default configuration.

    Returns:
        Combined settings, with overlay lists replacing default lists.
    """
    settings = tomllib.loads((package_root / "sdk.toml").read_text(encoding="utf-8"))
    overlay = package_root / "sdk.internal.toml"
    if not public and overlay.is_file():
        settings.update(tomllib.loads(overlay.read_text(encoding="utf-8")))
        print(f"Using SDK configuration overlay: {overlay.name}", file=sys.stderr)
    return settings
