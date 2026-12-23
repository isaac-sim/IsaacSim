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

"""Define the library documentation version and output location."""

from __future__ import annotations

from pathlib import Path

LIBRARY_VERSION = (Path(__file__).parents[3] / "source" / "libraries" / "VERSION").read_text(encoding="utf-8").strip()
_VERSION_COMPONENTS = LIBRARY_VERSION.split(".", maxsplit=2)
if len(_VERSION_COMPONENTS) < 2 or not all(component.isdigit() for component in _VERSION_COMPONENTS[:2]):
    raise ValueError(f"Library version does not start with a numeric major.minor series: {LIBRARY_VERSION!r}")
RELEASE_SERIES = ".".join(_VERSION_COMPONENTS[:2])
OUTPUT_RELATIVE = Path("_build/docs/isaac-sim") / RELEASE_SERIES
OUTPUT_ROOT = Path(__file__).resolve().parents[3] / OUTPUT_RELATIVE
PROJECT_NAME = f"Isaac Sim {RELEASE_SERIES} libraries"


if __name__ == "__main__":
    print(OUTPUT_ROOT)
