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

#include "gl/EglHeadless.h"

#include <EGL/egl.h>
#include <doctest/doctest.h>

#include <cstdlib>
#include <filesystem>
#include <optional>
#include <stdlib.h> // POSIX setenv and unsetenv; <cstdlib> declares only the standard C functions.
#include <string>

namespace
{

/** Set an environment variable for one scope and restore its previous value. */
class ScopedEnvironment
{
public:
    ScopedEnvironment(const char* name, const char* value) : m_name(name)
    {
        if (const char* previous = std::getenv(name))
        {
            m_previous = previous;
        }
        setenv(name, value, 1);
    }
    ~ScopedEnvironment()
    {
        if (m_previous)
        {
            setenv(m_name, m_previous->c_str(), 1);
        }
        else
        {
            unsetenv(m_name);
        }
    }
    ScopedEnvironment(const ScopedEnvironment&) = delete;
    ScopedEnvironment& operator=(const ScopedEnvironment&) = delete;

private:
    const char* m_name;
    std::optional<std::string> m_previous;
};

bool mesaEglInstalled()
{
    return std::filesystem::exists("/usr/share/glvnd/egl_vendor.d/50_mesa.json");
}

} // namespace

TEST_SUITE("opengl egl headless")
{
    TEST_CASE("forced software rendering marks every context that shares the Mesa display")
    {
        EglHeadless* first = nullptr;
        EglHeadless* second = nullptr;
        {
            ScopedEnvironment force("ISAACSIM_LITE_GL_FORCE_SOFTWARE", "1");
            first = liteGlEglHeadlessCreate(4, 4);
            if (first == nullptr)
            {
                // Only a host without Mesa's EGL vendor library has no software device to force.
                REQUIRE_FALSE(mesaEglInstalled());
                MESSAGE("Mesa software EGL device unavailable; skipping");
                return;
            }
            second = liteGlEglHeadlessCreate(4, 4);
        }
        REQUIRE(second != nullptr);
        CHECK(liteGlEglHeadlessIsSoftware(first) == 1);
        // The second context reuses the shared display instead of selecting a device.
        CHECK(liteGlEglHeadlessIsSoftware(second) == 1);
        liteGlEglHeadlessDestroy(second);
        liteGlEglHeadlessDestroy(first);
    }

    TEST_CASE("a context can still be created after another client terminates the shared display")
    {
        EglHeadless* first = liteGlEglHeadlessCreate(4, 4);
        if (first == nullptr)
        {
            // Only a host without Mesa's EGL vendor library can have no EGL device at all.
            REQUIRE_FALSE(mesaEglInstalled());
            MESSAGE("No EGL device available; skipping");
            return;
        }
        REQUIRE(liteGlEglHeadlessMakeCurrent(first) == 1);
        const EGLDisplay display = eglGetCurrentDisplay();
        REQUIRE(display != EGL_NO_DISPLAY);
        liteGlEglHeadlessReleaseCurrent(first);

        // Another client of the same per-device display, such as NVIDIA's GLX library, terminates it while the first
        // context is not current, which loses that context.
        REQUIRE(eglTerminate(display) == EGL_TRUE);

        EglHeadless* second = liteGlEglHeadlessCreate(4, 4);
        REQUIRE(second != nullptr);
        // The first context is lost: it neither becomes current nor resizes, even where NVIDIA gave its handles to the
        // second context, and destroying it leaves the second context usable.
        CHECK(liteGlEglHeadlessMakeCurrent(first) == 0);
        CHECK(liteGlEglHeadlessResize(first, 8, 8) == 0);
        liteGlEglHeadlessDestroy(first);
        CHECK(liteGlEglHeadlessMakeCurrent(second) == 1);
        CHECK(eglGetCurrentDisplay() == display);
        CHECK(liteGlEglHeadlessResize(second, 8, 8) == 1);
        liteGlEglHeadlessReleaseCurrent(second);
        liteGlEglHeadlessDestroy(second);
    }
}
