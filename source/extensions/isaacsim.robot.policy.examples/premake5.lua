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
local python_path = "isaacsim/robot/policy/examples"
local ogn = get_ogn_project_information(ext, python_path)
project_ext_ogn(ext, ogn)
project_ext(ext, { generate_ext_project = true })
add_ogn_dependencies(ogn, { python_path .. "/graph/nodes" })

-- Leave the build package directory writable for the generated OGN database.
repo_build.prebuild_copy {
    { python_path .. "/*.py", ogn.python_target_path },
}

repo_build.prebuild_link {
    { "docs", ext.target_dir .. "/docs" },
    { "data", ext.target_dir .. "/data" },
    { python_path .. "/bundled", ogn.python_target_path .. "/bundled" },
    { python_path .. "/controllers", ogn.python_target_path .. "/controllers" },
    { python_path .. "/graph", ogn.python_target_path .. "/graph" },
    { python_path .. "/interactive", ogn.python_target_path .. "/interactive" },
    { python_path .. "/robots", ogn.python_target_path .. "/robots" },
    { python_path .. "/tests", ogn.python_tests_target_path },
    { python_path .. "/utils", ogn.python_target_path .. "/utils" },
}
