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

#include "RtxConfig.hpp"

#include <isaacsim/rendering/registration/ProviderConfig.hpp>

#include <memory>

namespace
{

/** @brief RTX settings of an anonymous-namespace type whose name matches one in TestRenderer.cpp. */
class Settings final : public isaacsim::rendering::manager::tests::RtxConfig
{
public:
    std::shared_ptr<const isaacsim::rendering::registration::ProviderConfig> clone() const override
    {
        return std::make_shared<Settings>(*this);
    }
};

} // namespace

namespace isaacsim::rendering::manager::tests
{

std::shared_ptr<const isaacsim::rendering::registration::ProviderConfig> makeOtherSettings()
{
    return std::make_shared<Settings>();
}

} // namespace isaacsim::rendering::manager::tests
