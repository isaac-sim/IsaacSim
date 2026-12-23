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

#include "TestContext.hpp"

#include <isaacsim/client/prims/render/RenderProduct.hpp>
#include <isaacsim/client/prims/render/RenderVar.hpp>
#include <isaacsim/common/array/Array.hpp>

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace array = isaacsim::common::array;
using namespace isaacsim::client::prims::render;

TEST_SUITE("Render prims")
{
    TEST_CASE("publication schema defaults and definition-time opt-out work without Python")
    {
        for (const auto backend : { test::Backend::eOpenUsd, test::Backend::eOvStage })
        {
            CAPTURE(test::getBackendName(backend));
            auto context = test::makeTestContext(backend);
            auto defaults = RenderProduct::define(context, std::vector<std::string>{ "/A", "/B" });
            CHECK(defaults.hasApi("IsaacSensorPublicationAPI").flatten().get<std::vector<bool>>() ==
                  std::vector<bool>{ true, true });
            if (backend == test::Backend::eOpenUsd)
            {
                CHECK(std::get<array::Array>(defaults.getAttributeValues("isaac:sensor:enabled"))
                          .flatten()
                          .get<std::vector<bool>>() == std::vector<bool>{ true, true });
            }
            auto plain = RenderProduct::define(context, "/Plain", std::nullopt, std::vector<std::string>{});
            CHECK(plain.hasApi("IsaacSensorPublicationAPI").flatten().get<std::vector<bool>>() ==
                  std::vector<bool>{ false });
            CHECK(RenderProduct(context, "/Plain").getAppliedSchemas() == plain.getAppliedSchemas());
            auto custom = RenderProduct::define(
                context, "/Custom", std::nullopt, std::vector<std::string>{ "CollectionAPI:selection" });
            CHECK(custom.hasApi("CollectionAPI", "selection").flatten().get<std::vector<bool>>() ==
                  std::vector<bool>{ true });
            CHECK(custom.hasApi("IsaacSensorPublicationAPI").flatten().get<std::vector<bool>>() ==
                  std::vector<bool>{ false });
        }
    }

    TEST_CASE("define, wrap, and author render products and variables")
    {
        for (const auto backend : { test::Backend::eOpenUsd, test::Backend::eOvStage })
        {
            CAPTURE(test::getBackendName(backend));
            auto context = test::makeTestContext(backend);
            auto variables = RenderVar::define(context, std::vector<std::string>{ "/Vars/Color", "/Vars/Depth" },
                                               std::vector<std::string>{ "LdrColor", "Depth" });
            variables.setDataTypes("color3f");
            variables.setDataTypes("float", array::Array(std::vector<int64_t>{ 1 }));
            CHECK(variables.getDataTypes() == std::vector<std::string>{ "color3f", "float" });
            auto products = RenderProduct::define(context, std::vector<std::string>{ "/Render/A", "/Render/B" });
            products.setCameraPaths("/Camera");
            products.setOrderedVarPaths({ variables.paths() });
            products.setResolutions(array::Array(std::vector<int64_t>{ 640, 480 }));
            CHECK(products.getResolutions().flatten().get<std::vector<int32_t>>() ==
                  std::vector<int32_t>{ 640, 480, 640, 480 });
            CHECK(products.getCameraPaths() == std::vector<std::string>{ "/Camera", "/Camera" });
            CHECK(products.getOrderedVarPaths() ==
                  std::vector<std::vector<std::string>>{ variables.paths(), variables.paths() });
            auto wrapped = RenderProduct(context, "/Render/.*");
            CHECK(wrapped.paths() == products.paths());
            CHECK(wrapped.getResolutions().flatten().get<std::vector<int32_t>>() ==
                  std::vector<int32_t>{ 640, 480, 640, 480 });
            products.setOrderedVarPaths({ {} }, array::Array(std::vector<int64_t>{ 0 }));
            CHECK(products.getOrderedVarPaths() == std::vector<std::vector<std::string>>{ {}, variables.paths() });
            CHECK_THROWS_AS(RenderProduct::define(context, "/Render/A"), std::runtime_error);
            CHECK_THROWS_AS(RenderVar(context, "/Render/A"), std::runtime_error);
            CHECK_THROWS_AS(products.setResolutions(array::Array(std::vector<double>{ 0, 10 })), std::invalid_argument);
        }
    }

    TEST_CASE("define products with shared and per-product source names")
    {
        for (const auto backend : { test::Backend::eOpenUsd, test::Backend::eOvStage })
        {
            CAPTURE(test::getBackendName(backend));
            auto context = test::makeTestContext(backend);
            auto shared = RenderProduct::define(context, std::vector<std::string>{ "/Shared/A", "/Shared/B" },
                                                std::vector<std::string>{ "NormalSD", "LdrColor" });
            CHECK(shared.getOrderedVarPaths() ==
                  std::vector<std::vector<std::string>>{ { "/Shared/A/NormalSD", "/Shared/A/LdrColor" },
                                                         { "/Shared/B/NormalSD", "/Shared/B/LdrColor" } });
            CHECK(RenderVar(context, "/Shared/A/NormalSD").getSourceNames() == std::vector<std::string>{ "NormalSD" });
            auto different = RenderProduct::define(context, std::vector<std::string>{ "/Different/A", "/Different/B" },
                                                   std::vector<std::vector<std::string>>{ {}, { "DepthSD" } });
            CHECK(different.getOrderedVarPaths() ==
                  std::vector<std::vector<std::string>>{ {}, { "/Different/B/DepthSD" } });
            auto single = RenderProduct::define(context, "/Single", std::vector<std::string>{ "LdrColor" });
            CHECK(single.getOrderedVarPaths() == std::vector<std::vector<std::string>>{ { "/Single/LdrColor" } });
        }
    }
}
