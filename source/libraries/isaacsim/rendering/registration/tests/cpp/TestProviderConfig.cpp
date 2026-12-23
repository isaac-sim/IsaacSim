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

#include <doctest/doctest.h>
#include <isaacsim/rendering/registration/DmaBufOutput.h>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>

#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace registration = isaacsim::rendering::registration;

/** @brief Library settings that do not override clone(), so a copy would lose their type. */
class Uncopied final : public registration::ProviderConfig
{
public:
    Uncopied() : registration::ProviderConfig("/providers/libprovider.so")
    {
    }
};

/** @brief Library settings whose clone() returns nothing. */
class NoCopy final : public registration::ProviderConfig
{
public:
    NoCopy() : registration::ProviderConfig("/providers/libprovider.so")
    {
    }

    std::shared_ptr<const registration::ProviderConfig> clone() const override
    {
        return nullptr;
    }
};

/** @brief Library settings that copy their own type. */
class Copied final : public registration::ProviderConfig
{
public:
    explicit Copied(int setting) : registration::ProviderConfig("/providers/libprovider.so"), setting(setting)
    {
    }

    std::shared_ptr<const registration::ProviderConfig> clone() const override
    {
        return std::make_shared<Copied>(*this);
    }

    int setting;
};

/** @brief Settings of a library whose selection functions fail. */
class NoSelection final : public registration::ProviderConfig
{
public:
    NoSelection() : registration::ProviderConfig("/providers/libprovider.so")
    {
    }

    bool supportsSelectionOutline() const override
    {
        return false;
    }
};

/** @brief A renderer library without extensions. */
class NoExtensions final : public registration::ProviderExtensions
{
public:
    const void* queryExtension(const char* name) const override
    {
        static_cast<void>(name);
        return nullptr;
    }

    void* getRenderer() const override
    {
        return nullptr;
    }

    std::string getLastError() const override
    {
        return {};
    }
};

} // namespace

TEST_SUITE("ProviderConfig")
{
    TEST_CASE("a configuration names its library and applies no settings")
    {
        const registration::ProviderConfig config("/providers/libprovider.so");
        CHECK(config.getLibrary() == "/providers/libprovider.so");
        CHECK(registration::ProviderConfig("libprovider.so").getLibrary() == "libprovider.so");
        CHECK(config.apply(NoExtensions()));
    }

    TEST_CASE("a library draws selection outlines unless its configuration says it does not")
    {
        CHECK(registration::ProviderConfig("/providers/libprovider.so").supportsSelectionOutline());
        const std::unique_ptr<registration::ProviderConfig> derived = std::make_unique<NoSelection>();
        CHECK_FALSE(derived->supportsSelectionOutline());
    }

    TEST_CASE("the DMA-BUF output extension has a stable name and an empty image leases nothing")
    {
        CHECK(std::strcmp(ISAACSIM_RENDERING_DMA_BUF_OUTPUT_V1, "isaacsim.rendering.dma_buf_output.v1") == 0);
        const isaacsim_dma_buf_output_v1 image{};
        CHECK(image.lease == nullptr);
    }

    TEST_CASE("copying keeps a derived type's settings and refuses a copy that would lose them")
    {
        const registration::ProviderConfig base("/providers/libprovider.so");
        const auto copied = base.copy();
        REQUIRE(copied);
        CHECK(copied.get() != &base);
        CHECK(copied->getLibrary() == base.getLibrary());

        const auto derived = Copied(7).copy();
        REQUIRE(dynamic_cast<const Copied*>(derived.get()));
        CHECK(dynamic_cast<const Copied&>(*derived).setting == 7);

        CHECK_THROWS_AS(Uncopied().copy(), std::invalid_argument);
        CHECK_THROWS_AS(NoCopy().copy(), std::invalid_argument);
    }

    TEST_CASE("opening a missing library reports why it failed")
    {
        const registration::ProviderConfig config("/missing/libprovider-that-does-not-exist.so");
        const auto library = config.openLibrary();
        CHECK_FALSE(library.isLoaded());
        CHECK_FALSE(library.getError().empty());
    }
}
