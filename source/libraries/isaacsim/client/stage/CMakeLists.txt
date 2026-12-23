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

isaacsim_add_module(
    NAME isaacsim.client.stage
    EXPORT_HEADER isaacsim/client/stage/Export.h
    EXPORT_MACRO ISAACSIM_CLIENT_STAGE_API
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
    PRIVATE_DEPENDENCIES
        isaacsim::client-utils
    PUBLIC_CPP_HEADERS
        isaacsim/client/stage/Stage.hpp
    SOURCES
        src/Stage.cpp
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.client.stage
    REQUIRES_NO_BINDINGS
    RESOURCE_DIR resources/tests/isaacsim.client.stage
    SOURCES
        tests/cpp/Stage.cpp
    DEPENDENCIES
        isaacsim::client-utils
        isaacsim::context-usd
)

isaacsim_add_nanobind(
    MODULE isaacsim.client.stage
    SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
)

isaacsim_add_python_tests(
    MODULE isaacsim.client.stage
    REQUIRES_BINDINGS
    TEST_DEPENDENCIES
        generate-isaacsim-client-stage-python-stub
        stage-isaacsim-context-usd-python
        stage-isaacsim-simulation-python
    RESOURCE_DIR resources/tests/isaacsim.client.stage
)
