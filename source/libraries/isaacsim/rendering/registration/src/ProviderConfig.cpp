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

// Out-of-line definitions give these classes one exported vtable and type, which derived configurations in other
// libraries and their Python bindings share.

#include "isaacsim/rendering/registration/ProviderConfig.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>

#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <utility>

namespace isaacsim
{
namespace rendering
{
namespace registration
{

ProviderExtensions::~ProviderExtensions() = default;

ProviderConfig::ProviderConfig(std::string library) : m_library(std::move(library))
{
}

ProviderConfig::~ProviderConfig() = default;

const std::string& ProviderConfig::getLibrary() const noexcept
{
    return m_library;
}

common::system::SharedLibrary ProviderConfig::openLibrary() const
{
    common::system::LoadOptions options;
    // Windows searches a library's own directory only for an absolute path; a file name uses the default search.
    if (std::filesystem::path(m_library).is_absolute())
    {
        options.search = common::system::SearchPolicy::eLibraryDirectory;
    }
    return common::system::SharedLibrary::open(m_library, options);
}

common::interfaces::Result<void> ProviderConfig::apply(const ProviderExtensions& extensions) const
{
    static_cast<void>(extensions);
    return {};
}

bool ProviderConfig::supportsSelectionOutline() const
{
    return true;
}

std::shared_ptr<const ProviderConfig> ProviderConfig::clone() const
{
    return std::make_shared<ProviderConfig>(*this);
}

std::shared_ptr<const ProviderConfig> ProviderConfig::copy() const
{
    auto copied = clone();
    if (!copied || typeid(*copied) != typeid(*this))
    {
        throw std::invalid_argument("ProviderConfig::clone() of this configuration did not return a copy of its type");
    }
    return copied;
}

} // namespace registration
} // namespace rendering
} // namespace isaacsim
