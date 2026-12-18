-- SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
-- SPDX-License-Identifier: Apache-2.0
--
-- Licensed under the Apache License, Version 2.0 (the "License");
-- you may not use this file except in compliance with the License.
-- You may obtain a copy of the License at
--
-- http://www.apache.org/licenses/LICENSE-2.0
--
-- Unless required by applicable law or agreed to in writing, software
-- distributed under the License is distributed on an "AS IS" BASIS,
-- WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
-- See the License for the specific language governing permissions and
-- limitations under the License.

local ext = get_current_extension_info()

project_ext(ext)

repo_build.prebuild_link {
    { "data", ext.target_dir .. "/data" },
    { "docs", ext.target_dir .. "/docs" },
    { "scripts", ext.target_dir .. "/scripts" },
    { "isaacsim/asset/thumbnail/impl", ext.target_dir .. "/isaacsim/asset/thumbnail/impl" },
    { "isaacsim/asset/thumbnail/tests", ext.target_dir .. "/isaacsim/asset/thumbnail/tests" },
    -- simready-thumbnail (deps/pip_simready_thumbnail.toml), installed without its OVRTX dependencies.
    { "$root/_build/target-deps/isaac_simready_thumbnail_prebundle", ext.target_dir .. "/pip_prebundle_simready" },
}

repo_build.prebuild_copy {
    { "isaacsim/asset/thumbnail/__init__.py", ext.target_dir .. "/isaacsim/asset/thumbnail/__init__.py" },
    { "isaacsim/asset/thumbnail/extension.py", ext.target_dir .. "/isaacsim/asset/thumbnail/extension.py" },
    { "isaacsim/asset/thumbnail/py.typed", ext.target_dir .. "/isaacsim/asset/thumbnail/py.typed" },
}
