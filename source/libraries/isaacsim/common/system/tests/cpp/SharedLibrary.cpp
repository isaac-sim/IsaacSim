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
#include <isaacsim/common/system/SharedLibrary.hpp>

#include <cstddef>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <utility>

#if defined(__linux__)
#    include <dlfcn.h>
#endif

using namespace isaacsim::common::system;

namespace
{

// A library every supported host provides, and a C function it exports.
#if defined(_WIN32)
constexpr const char* g_kSystemLibrary = "kernel32.dll";
constexpr const char* g_kSystemFunction = "GetCurrentProcessId";
#elif defined(__APPLE__)
constexpr const char* g_kSystemLibrary = "libSystem.B.dylib";
constexpr const char* g_kSystemFunction = "strlen";
#else
constexpr const char* g_kSystemLibrary = "libc.so.6";
constexpr const char* g_kSystemFunction = "strlen";
#endif

constexpr const char* g_kMissingLibrary = "isaacsim-common-system-missing-library";

#if defined(__linux__)
// Part of glibc, but linked by nothing in this process, so whether it is mapped shows whether it was unloaded.
constexpr const char* g_kUnusedLibrary = "libanl.so.1";

bool isMapped(const char* name)
{
    void* handle = ::dlopen(name, RTLD_LAZY | RTLD_NOLOAD);
    if (handle)
    {
        ::dlclose(handle);
    }
    return handle != nullptr;
}
#endif

std::filesystem::path getSystemModulePath()
{
    return getModulePath(reinterpret_cast<const void*>(&getSharedLibraryFileName));
}

} // namespace

TEST_SUITE("SharedLibrary")
{

    TEST_CASE("getSharedLibraryFileName applies the platform prefix and extension")
    {
#if defined(_WIN32)
        CHECK_EQ(getSharedLibraryFileName("isaacsim-common-system"), "isaacsim-common-system.dll");
#elif defined(__APPLE__)
        CHECK_EQ(getSharedLibraryFileName("isaacsim-common-system"), "libisaacsim-common-system.dylib");
#else
        CHECK_EQ(getSharedLibraryFileName("isaacsim-common-system"), "libisaacsim-common-system.so");
#endif
    }

    TEST_CASE("getModulePath resolves the library that contains an address")
    {
        const std::filesystem::path path = getSystemModulePath();
        REQUIRE_FALSE(path.empty());
        CHECK_UNARY(std::filesystem::is_regular_file(path));
        CHECK_NE(path.filename().string().find("isaacsim-common-system"), std::string::npos);
    }

    TEST_CASE("getModulePath returns an empty path outside any module")
    {
        int stackValue = 0;
        CHECK_UNARY(getModulePath(nullptr).empty());
        CHECK_UNARY(getModulePath(&stackValue).empty());
    }

    TEST_CASE("open loads a library by path")
    {
        const SharedLibrary library = SharedLibrary::open(getSystemModulePath());
        CHECK_UNARY(library.isLoaded());
        CHECK_UNARY(library.getError().empty());
    }

    TEST_CASE("open searches for a bare file name and resolves its symbols")
    {
        LoadOptions options;
        options.binding = SymbolBinding::eLazy;
        options.search = SearchPolicy::eSystemDirectory;
        const SharedLibrary library = SharedLibrary::open(g_kSystemLibrary, options);
        REQUIRE_MESSAGE(library.isLoaded(), library.getError());
        CHECK_NE(library.getSymbol(g_kSystemFunction), nullptr);
#if !defined(_WIN32)
        const auto length = library.getFunction<std::size_t (*)(const char*)>(g_kSystemFunction);
        CHECK_EQ(length("isaac"), 5);
#endif
    }

    TEST_CASE("open searches the library's own directory for a library given by absolute path")
    {
        LoadOptions options;
        options.search = SearchPolicy::eLibraryDirectory;
        const SharedLibrary library = SharedLibrary::open(getSystemModulePath(), options);
        CHECK_MESSAGE(library.isLoaded(), library.getError());
    }

    TEST_CASE("getNativeHandle identifies a library however it is opened")
    {
        const SharedLibrary byPath = SharedLibrary::open(getSystemModulePath());
        REQUIRE_MESSAGE(byPath.isLoaded(), byPath.getError());
        const std::filesystem::path module = getSystemModulePath();
        const SharedLibrary respelled = SharedLibrary::open(module.parent_path() / "." / module.filename());
        REQUIRE_MESSAGE(respelled.isLoaded(), respelled.getError());
        CHECK_NE(byPath.getNativeHandle(), nullptr);
        CHECK_EQ(byPath.getNativeHandle(), respelled.getNativeHandle());
        const SharedLibrary other = SharedLibrary::open(g_kSystemLibrary);
        REQUIRE_MESSAGE(other.isLoaded(), other.getError());
        CHECK_NE(other.getNativeHandle(), byPath.getNativeHandle());
        CHECK_EQ(SharedLibrary().getNativeHandle(), nullptr);
    }

    TEST_CASE("findLoaded returns a library the process has loaded")
    {
        const SharedLibrary library = SharedLibrary::findLoaded(g_kSystemLibrary);
        REQUIRE_MESSAGE(library.isLoaded(), library.getError());
        CHECK_UNARY(library.getError().empty());
        CHECK_NE(library.getSymbol(g_kSystemFunction), nullptr);
    }

    TEST_CASE("findLoaded does not load a library")
    {
        const SharedLibrary missing = SharedLibrary::findLoaded(g_kMissingLibrary);
        CHECK_FALSE(missing.isLoaded());
        CHECK_NE(missing.getError().find(g_kMissingLibrary), std::string::npos);
#if defined(__linux__)
        if (isMapped(g_kUnusedLibrary))
        {
            MESSAGE("skipped: ", g_kUnusedLibrary, " is already loaded by this process");
            return;
        }
        CHECK_FALSE(SharedLibrary::findLoaded(g_kUnusedLibrary).isLoaded());
        CHECK_FALSE(isMapped(g_kUnusedLibrary));
        CHECK_EQ(::dlerror(), nullptr);

        const SharedLibrary loaded = SharedLibrary::open(g_kUnusedLibrary);
        REQUIRE_MESSAGE(loaded.isLoaded(), loaded.getError());
        {
            // The found reference is counted separately, so releasing it leaves the library loaded.
            const SharedLibrary found = SharedLibrary::findLoaded(g_kUnusedLibrary);
            CHECK_UNARY(found.isLoaded());
        }
        CHECK_UNARY(isMapped(g_kUnusedLibrary));
#endif
    }

    TEST_CASE("open reports the loader's error for a missing library")
    {
        const SharedLibrary library = SharedLibrary::open(g_kMissingLibrary);
        CHECK_FALSE(library.isLoaded());
        CHECK_NE(library.getError().find(g_kMissingLibrary), std::string::npos);
        CHECK_EQ(library.getSymbol(g_kSystemFunction), nullptr);
        CHECK_THROWS_AS(library.getFunction<void (*)()>(g_kSystemFunction), std::runtime_error);
    }

    TEST_CASE("openFirst returns the first candidate that loads")
    {
        const SharedLibrary library =
            SharedLibrary::openFirst({ g_kMissingLibrary, g_kSystemLibrary, getSystemModulePath() });
        REQUIRE_MESSAGE(library.isLoaded(), library.getError());
        CHECK_UNARY(library.getError().empty());
        CHECK_NE(library.getSymbol(g_kSystemFunction), nullptr);
    }

    TEST_CASE("openFirst reports every candidate's failure")
    {
        const std::string second = std::string(g_kMissingLibrary) + "-second";
        const SharedLibrary library = SharedLibrary::openFirst({ g_kMissingLibrary, second });
        CHECK_FALSE(library.isLoaded());
        CHECK_NE(library.getError().find(g_kMissingLibrary), std::string::npos);
        CHECK_NE(library.getError().find(second), std::string::npos);

        const SharedLibrary empty = SharedLibrary::openFirst({});
        CHECK_FALSE(empty.isLoaded());
        CHECK_FALSE(empty.getError().empty());
    }

    TEST_CASE("getSymbol and getFunction report a missing symbol")
    {
        const SharedLibrary library = SharedLibrary::open(g_kSystemLibrary);
        REQUIRE_MESSAGE(library.isLoaded(), library.getError());
        CHECK_EQ(library.getSymbol("isaacsimCommonSystemMissingSymbol"), nullptr);
        CHECK_EQ(library.getSymbol(nullptr), nullptr);
        CHECK_THROWS_AS(library.getFunction<void (*)()>("isaacsimCommonSystemMissingSymbol"), std::runtime_error);
    }

    TEST_CASE("a default-constructed library holds nothing")
    {
        const SharedLibrary library;
        CHECK_FALSE(library.isLoaded());
        CHECK_UNARY(library.getError().empty());
        CHECK_EQ(library.getSymbol(g_kSystemFunction), nullptr);
    }

    TEST_CASE("moving transfers ownership of the library and its error")
    {
        SharedLibrary source = SharedLibrary::open(g_kSystemLibrary);
        REQUIRE_MESSAGE(source.isLoaded(), source.getError());

        SharedLibrary moved(std::move(source));
        CHECK_FALSE(source.isLoaded());
        CHECK_UNARY(moved.isLoaded());

        SharedLibrary failed = SharedLibrary::open(g_kMissingLibrary);
        moved = std::move(failed);
        CHECK_FALSE(moved.isLoaded());
        CHECK_FALSE(moved.getError().empty());
        CHECK_UNARY(failed.getError().empty());
    }

    TEST_CASE("the destructor unloads the library unless keepLoaded was called")
    {
#if defined(__linux__)
        if (isMapped(g_kUnusedLibrary))
        {
            MESSAGE("skipped: ", g_kUnusedLibrary, " is already loaded by this process");
            return;
        }
        {
            const SharedLibrary library = SharedLibrary::open(g_kUnusedLibrary);
            REQUIRE_MESSAGE(library.isLoaded(), library.getError());
            CHECK_UNARY(isMapped(g_kUnusedLibrary));
        }
        CHECK_FALSE(isMapped(g_kUnusedLibrary));
        {
            SharedLibrary library = SharedLibrary::open(g_kUnusedLibrary);
            REQUIRE_MESSAGE(library.isLoaded(), library.getError());
            library.keepLoaded();
            // The kept state moves with ownership, so neither object unloads the library.
            const SharedLibrary moved(std::move(library));
        }
        CHECK_UNARY(isMapped(g_kUnusedLibrary));
#endif
    }

    TEST_CASE("keepLoaded leaves the library usable")
    {
        SharedLibrary library = SharedLibrary::open(g_kSystemLibrary);
        REQUIRE_MESSAGE(library.isLoaded(), library.getError());
        library.keepLoaded();
        CHECK_UNARY(library.isLoaded());
        CHECK_NE(library.getSymbol(g_kSystemFunction), nullptr);
    }
}
