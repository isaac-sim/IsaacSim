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

#include <doctest/doctest.h>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>

#include <cstdlib>
#include <memory>
#include <string>
#include <utility>

namespace isaacsim::rendering::manager::tests
{

/**
 * @brief The RTX renderer library that ISAACSIM_FULL_RTX_LIBRARY names, opened with global symbols as it requires.
 * @details The tests run against the ovrtx distribution's runtime; the CTest environment names it.
 */
class RtxConfig : public isaacsim::rendering::registration::ProviderConfig
{
public:
    RtxConfig() : isaacsim::rendering::registration::ProviderConfig(_library())
    {
    }

    /** @brief Names the RTX renderer library by another spelling of its path. */
    explicit RtxConfig(std::string library) : isaacsim::rendering::registration::ProviderConfig(std::move(library))
    {
    }

    isaacsim::common::system::SharedLibrary openLibrary() const override
    {
        isaacsim::common::system::LoadOptions options;
        options.scope = isaacsim::common::system::SymbolScope::eGlobal;
        options.search = isaacsim::common::system::SearchPolicy::eLibraryDirectory;
        return isaacsim::common::system::SharedLibrary::open(getLibrary(), options);
    }

    std::shared_ptr<const isaacsim::rendering::registration::ProviderConfig> clone() const override
    {
        return std::make_shared<RtxConfig>(*this);
    }

private:
    static std::string _library()
    {
        const char* path = std::getenv("ISAACSIM_FULL_RTX_LIBRARY");
        REQUIRE_MESSAGE(path, "ISAACSIM_FULL_RTX_LIBRARY names the RTX renderer library");
        return path;
    }
};

/** @brief Settings of an anonymous-namespace type named like one in TestRenderer.cpp, made in another translation unit.
 */
std::shared_ptr<const isaacsim::rendering::registration::ProviderConfig> makeOtherSettings();

} // namespace isaacsim::rendering::manager::tests
