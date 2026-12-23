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
    NAME isaacsim.client.utils
    EXPORT_HEADER isaacsim/client/utils/Export.h
    EXPORT_MACRO ISAACSIM_CLIENT_UTILS_API
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
    PUBLIC_CPP_HEADERS
        isaacsim/client/utils/Context.hpp
        isaacsim/client/utils/Prim.hpp
        isaacsim/client/utils/Semantics.hpp
    SOURCES
        src/Context.cpp
        src/Prim.cpp
        src/Semantics.cpp
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.client.utils
    REQUIRES_NO_BINDINGS
    SOURCES
        tests/cpp/Context.cpp
        tests/cpp/Prim.cpp
        tests/cpp/Semantics.cpp
    DEPENDENCIES
        isaacsim::context-usd
)

isaacsim_add_nanobind(
    MODULE isaacsim.client.utils
    SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
)

isaacsim_add_python_tests(
    MODULE isaacsim.client.utils
    REQUIRES_BINDINGS
    TEST_DEPENDENCIES
        generate-isaacsim-client-utils-python-stub
        stage-isaacsim-context-usd-python
)

# Exercise an external context through the installed Client SDK, without a local runtime.
set_property(TARGET isaacsim-client-utils PROPERTY
    ISAACSIM_INSTALL_CONTRACT_CPP_DEFINITIONS ISAACSIM_INSTALL_CONTRACT_CLIENT_CONTEXT
)
