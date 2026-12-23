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

isaacsim_add_header_module(
    NAME isaacsim.common.ovstage
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
    PUBLIC_CPP_HEADERS
        isaacsim/common/ovstage/IOrdinalParticipant.hpp
        isaacsim/common/ovstage/StageInputWatermarks.hpp
        isaacsim/common/ovstage/TransformJournal.hpp
)

# Native SDK adapters are shared inside the build and are not installed as common public API.
target_include_directories(isaacsim-common-ovstage INTERFACE
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>")

isaacsim_add_cpp_tests(
    MODULE isaacsim.common.ovstage
    SOURCES
        tests/cpp/NativeInput.cpp
        tests/cpp/NativeOutputAttribution.cpp
        tests/cpp/ReadColumn.cpp
        tests/cpp/StageInputWatermarks.cpp
        tests/cpp/TransformMath.cpp
    # The OVStage adapters compile against the OVStage SDK headers that their consumers link.
    DEPENDENCIES ovstage::ovstage
)
