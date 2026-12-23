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
#include <isaacsim/rendering/full/rtx/RtxConfig.hpp>
#include <isaacsim/rendering/manager/Renderer.hpp>

#include <cstdlib>
#include <memory>
#include <stdlib.h>
#include <string>

namespace
{

namespace manager = isaacsim::rendering::manager;
namespace rtx = isaacsim::rendering::full::rtx;

} // namespace

TEST_SUITE("RtxConfig")
{
    TEST_CASE("the configuration names the RTX library from the environment and copies its type")
    {
        // The CTest environment names the ovrtx distribution's library.
        const char* library = std::getenv("ISAACSIM_FULL_RTX_LIBRARY");
        REQUIRE(library);
        const rtx::RtxConfig config;
        CHECK(config.getLibrary() == library);
        const auto copied = config.copy();
        CHECK(dynamic_cast<const rtx::RtxConfig*>(copied.get()));
        CHECK(copied->getLibrary() == library);
    }

#if !defined(_WIN32)
    TEST_CASE("an empty environment variable names the distribution's library file")
    {
        const std::string library = std::getenv("ISAACSIM_FULL_RTX_LIBRARY");
        REQUIRE(setenv("ISAACSIM_FULL_RTX_LIBRARY", "", 1) == 0);
        const rtx::RtxConfig config;
        REQUIRE(setenv("ISAACSIM_FULL_RTX_LIBRARY", library.c_str(), 1) == 0);
        CHECK(config.getLibrary() == "libovrtx-dynamic.so");
    }
#endif

#if !defined(_WIN32)
    TEST_CASE("a loaded RTX library takes precedence over the environment variable")
    {
        auto loaded = rtx::RtxConfig().openLibrary();
        REQUIRE_MESSAGE(loaded.isLoaded(), loaded.getError());
        // Renderer libraries are never unloaded once opened.
        loaded.keepLoaded();
        const std::string library = std::getenv("ISAACSIM_FULL_RTX_LIBRARY");
        REQUIRE(setenv("ISAACSIM_FULL_RTX_LIBRARY", "/missing/libovrtx-dynamic.so", 1) == 0);
        const rtx::RtxConfig config;
        REQUIRE(setenv("ISAACSIM_FULL_RTX_LIBRARY", library.c_str(), 1) == 0);
        // The configuration reports the variable, which it reads once, but uses the copy already loaded.
        CHECK(config.getLibrary() == "/missing/libovrtx-dynamic.so");
        const auto opened = config.openLibrary();
        REQUIRE_MESSAGE(opened.isLoaded(), opened.getError());
        CHECK(opened.getNativeHandle() == loaded.getNativeHandle());
    }
#endif

    TEST_CASE("the RTX library opens and registers its schemas")
    {
        const rtx::RtxConfig config;
        const auto opened = config.openLibrary();
        REQUIRE_MESSAGE(opened.isLoaded(), opened.getError());
        CHECK(opened.getSymbol("ovrtx_create_renderer"));
        CHECK(manager::registerRendererSchemas(config));
    }
}
