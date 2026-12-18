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

project_ext_bindings {
    ext = ext,
    project_name = "isaacsim.gui.stage_variables.python",
    module = "_isaacsim_gui_stage_variables",
    src = "bindings/isaacsim.gui.stage_variables",
    -- Keep generated binaries outside the source-linked isaacsim directory.
    target_subdir = "_isaacsim_stage_variables/bindings",
}
add_usd { "boost", "python" }

repo_build.prebuild_link {
    { "docs", ext.target_dir .. "/docs" },
    { "data", ext.target_dir .. "/data" },
    { "isaacsim", ext.target_dir .. "/isaacsim" },
}
