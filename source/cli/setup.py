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

"""Build a CLI distribution only from a project that build.sh or build.bat prepared."""

from pathlib import Path

from setuptools import setup

project = Path(__file__).resolve().parent
missing = [
    name
    for name in ("LICENSE", "THIRD-PARTY.txt", "VERSION", "release.json", "_templates", "core/system_requirements.toml")
    if not (project / name).exists()
]
if missing:
    raise SystemExit(
        f"Missing CLI distribution files: {', '.join(missing)}. Build with ./build.sh cli or build.bat cli."
    )
setup()
