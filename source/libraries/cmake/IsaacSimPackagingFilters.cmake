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

include_guard(GLOBAL)

# Keep developer-tool caches and Python bytecode out of staged and installed
# packages. Expand this list unquoted in file(COPY) and install(DIRECTORY).
set(ISAACSIM_PACKAGING_EXCLUDE_ARGS
    PATTERN "__pycache__" EXCLUDE
    PATTERN ".pytest_cache" EXCLUDE
    PATTERN ".mypy_cache" EXCLUDE
    PATTERN ".ruff_cache" EXCLUDE
    PATTERN "*.pyc" EXCLUDE
    PATTERN "*.pyo" EXCLUDE
)

# Apply the same policy to file inventories used as custom-command dependencies.
set(ISAACSIM_PACKAGING_EXCLUDE_REGEX
    "/(__pycache__|\\.pytest_cache|\\.mypy_cache|\\.ruff_cache)/|\\.(pyc|pyo)$"
)
