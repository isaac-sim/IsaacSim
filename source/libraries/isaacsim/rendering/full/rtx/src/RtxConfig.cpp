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

#include "isaacsim/rendering/full/rtx/RtxConfig.hpp"

#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>

#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>

namespace isaacsim
{
namespace rendering
{
namespace full
{
namespace rtx
{

namespace
{

#if defined(_WIN32)
constexpr char g_kLibraryName[] = "ovrtx-dynamic.dll";
#else
constexpr char g_kLibraryName[] = "libovrtx-dynamic.so";
#endif
constexpr char g_kLibraryVariable[] = "ISAACSIM_FULL_RTX_LIBRARY";

/** @brief The library the environment names, or the distribution's file name; an empty value counts as unset. */
std::string library()
{
    const char* path = std::getenv(g_kLibraryVariable);
    return path != nullptr && *path != '\0' ? std::string(path) : std::string(g_kLibraryName);
}

} // namespace

RtxConfig::RtxConfig() : registration::ProviderConfig(library())
{
}

common::system::SharedLibrary RtxConfig::openLibrary() const
{
    common::system::LoadOptions options;
    options.scope = common::system::SymbolScope::eGlobal;
    common::system::SharedLibrary loaded = common::system::SharedLibrary::findLoaded(g_kLibraryName, options);
    if (loaded.isLoaded())
    {
        return loaded;
    }
    if (std::filesystem::path(getLibrary()).is_absolute())
    {
        // Resolve its dependencies beside it and in the directories Python registered, not on PATH.
        options.search = common::system::SearchPolicy::eLibraryDirectory;
    }
    return common::system::SharedLibrary::open(getLibrary(), options);
}

std::shared_ptr<const registration::ProviderConfig> RtxConfig::clone() const
{
    return std::make_shared<RtxConfig>(*this);
}

} // namespace rtx
} // namespace full
} // namespace rendering
} // namespace isaacsim
