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
    NAME isaacsim.context.usd
    EXPORT_HEADER isaacsim/context/usd/Export.h
    EXPORT_MACRO ISAACSIM_CONTEXT_USD_API
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
    PRIVATE_DEPENDENCIES
        isaacsim::common-ovstage
        isaacsim::common-exceptions
        isaacsim::usd-openusd
        isaacsim::usd-ovstage
    PUBLIC_CPP_HEADERS
        isaacsim/context/usd/details/ArticulationAttributes.hpp
        isaacsim/context/usd/details/GeneratedAttributes.hpp
        isaacsim/context/usd/details/RunInputRelease.hpp
        isaacsim/context/usd/details/StoredTable.hpp
        isaacsim/context/usd/Backend.hpp
        isaacsim/context/usd/UsdContext.hpp
    SOURCES
        src/UsdContext.cpp
        src/details/ArticulationAttributes.cpp
        src/details/ArticulationAttributes.hpp
        src/details/AttributeLayout.cpp
        src/details/AttributeLayout.hpp
        src/details/GeneratedAttributes.cpp
        src/details/GeneratedAttributes.hpp
        src/details/UsdOperations.cpp
        src/details/UsdOperations.hpp
)

isaacsim_add_instrumentation(MODULE isaacsim.context.usd RUNTIME_OWNER isaacsim_common)

isaacsim_add_cpp_tests(
    MODULE isaacsim.context.usd
    REQUIRES_NO_BINDINGS
    RESOURCE_DIR resources/tests/isaacsim.context.usd
    SOURCES
        tests/cpp/UsdContext.cpp
    DEPENDENCIES
        isaacsim::usd-openusd
        isaacsim::usd-ovstage
)

isaacsim_add_nanobind(
    MODULE isaacsim.context.usd
    SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
)

isaacsim_add_python_tests(
    MODULE isaacsim.context.usd
    REQUIRES_BINDINGS
    RESOURCE_DIR resources/tests/isaacsim.context.usd
)
