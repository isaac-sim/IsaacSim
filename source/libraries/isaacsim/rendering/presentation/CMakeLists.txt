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
    NAME isaacsim.rendering.presentation
    EXPORT_HEADER isaacsim/rendering/presentation/Export.h
    EXPORT_MACRO ISAACSIM_RENDERING_PRESENTATION_API
    PUBLIC_CPP_HEADERS
        isaacsim/rendering/presentation/Completion.hpp
        isaacsim/rendering/presentation/DeferredImage.hpp
        isaacsim/rendering/presentation/DmaBufImage.hpp
    SOURCES
        src/Completion.cpp
        src/DeferredImage.cpp
        src/DmaBufImage.cpp
    PUBLIC_DEPENDENCIES isaacsim::common-frames
    PRIVATE_DEPENDENCIES Threads::Threads
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.rendering.presentation
    SOURCES tests/cpp/Presentation.cpp
    DEPENDENCIES Threads::Threads
)
