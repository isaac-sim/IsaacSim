// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <carb/InterfaceUtils.h>

#include <isaacsim/ros2/core/IRos2Core.hpp>
#include <isaacsim/ros2/core/Ros2Types.hpp>

#include <cstdint>
#include <memory>

extern "C" CARB_EXPORT uint64_t getRos2ContextIdentity(uint64_t handle)
{
    using namespace isaacsim::ros2::core;
    auto* bridge = carb::getCachedInterface<Ros2Bridge>();
    const auto* context = reinterpret_cast<const std::shared_ptr<Ros2ContextHandle>*>(
        handle ? bridge->getHandle(handle) : reinterpret_cast<void*>(bridge->getDefaultContextHandleAddr()));
    return context && *context && (*context)->isValid() ? reinterpret_cast<uint64_t>((*context)->getContext()) : 0;
}
