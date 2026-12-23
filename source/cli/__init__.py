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

"""Isaac Sim CLI and optional terminal frontend."""

from pathlib import Path

_package = Path(__file__).resolve().parent
# Checkout sources report the live library version; distributions bundle the version they were built with.
_version_file = _package.parent / "libraries/VERSION" if _package.name == "cli" else _package / "VERSION"
__version__ = _version_file.read_text(encoding="utf-8").strip()
