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

#pragma once

#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>

#include <string>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace manager
{

/**
 * @brief The inputs a renderer declares: where the physics bodies are, then the configured inputs.
 * @param[in] bodies The enabled physics bodies of the renderer's stage: the caller leaves out, of those
 * isaacsim::usd::ovstage::readPhysicsBodyPaths() lists, the bodies whose `physics:rigidBodyEnabled` is false.
 * @param[in] configured RendererConfig::inputs.
 * @return One input per transform attribute of the bodies (`omni:xform`, `omni:resetXformStack`), if any, followed by
 * the configured inputs.
 */
inline std::vector<common::ovstage::NativeInput> makeRendererInputs(
    const std::vector<std::string>& bodies, const std::vector<common::ovstage::NativeInput>& configured)
{
    std::vector<common::ovstage::NativeInput> inputs;
    if (!bodies.empty())
    {
        for (const char* attribute : { "omni:xform", "omni:resetXformStack" })
        {
            inputs.push_back({ bodies, attribute });
        }
    }
    inputs.insert(inputs.end(), configured.begin(), configured.end());
    return inputs;
}

} // namespace manager
} // namespace rendering
} // namespace isaacsim
