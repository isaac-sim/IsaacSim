// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "InputWindow.hpp"

#include <doctest/doctest.h>
#include <ovr/extensions.h>

#include <cstdint>
#include <cstring>

namespace
{
namespace details = isaacsim::rendering::manager::details;

struct FakeProvider;
FakeProvider* g_provider = nullptr;

struct FakeProvider
{
    ovr_input_window_v1 inputWindow{ 1, &declare };
    // Whether the provider offers the input-window table.
    bool supported = true;
    bool nullTable = false;
    bool standardFails = false;
    uint64_t declared = 0;
    uint64_t declaredStart = 0;
    uint64_t declaredOrdinal = 0;
    // The standard updates counted when the last input window was declared.
    uint64_t standardUpdatesAtDeclaration = 0;
    uint64_t standardUpdates = 0;
    uint64_t lastOrdinal = 0;

    FakeProvider()
    {
        g_provider = this;
    }

    ~FakeProvider()
    {
        g_provider = nullptr;
    }

    ovrtx_renderer_t* renderer()
    {
        return reinterpret_cast<ovrtx_renderer_t*>(this);
    }

    static ovrtx_result_t query(const char* name, const void** output)
    {
        CHECK(std::strcmp(name, OVR_EXTENSION_INPUT_WINDOW_V1) == 0);
        *output = g_provider->supported && !g_provider->nullTable ? &g_provider->inputWindow : nullptr;
        return { g_provider->supported ? OVRTX_API_SUCCESS : OVRTX_API_ERROR };
    }

    static ovrtx_result_t declare(ovrtx_renderer_t* renderer, uint64_t start, uint64_t ordinal)
    {
        auto& provider = *reinterpret_cast<FakeProvider*>(renderer);
        ++provider.declared;
        provider.declaredStart = start;
        provider.declaredOrdinal = ordinal;
        provider.standardUpdatesAtDeclaration = provider.standardUpdates;
        return { OVRTX_API_SUCCESS };
    }

    static ovrtx_enqueue_result_t standard(ovrtx_renderer_t* renderer, ovstage_ordinal_t ordinal)
    {
        auto& provider = *reinterpret_cast<FakeProvider*>(renderer);
        ++provider.standardUpdates;
        provider.lastOrdinal = ordinal;
        return { provider.standardFails ? OVRTX_API_ERROR : OVRTX_API_SUCCESS, OVRTX_INVALID_OP_ID };
    }
};
} // namespace

TEST_SUITE("Renderer input windows")
{
    TEST_CASE("a provider with the input-window table takes the window's start before the standard update")
    {
        FakeProvider provider;
        details::InputWindow window;
        window.attach(&FakeProvider::query);
        window.set(3);
        CHECK(window.update(provider.renderer(), 5, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
        CHECK(provider.declared == 1);
        CHECK(provider.declaredStart == 3);
        CHECK(provider.declaredOrdinal == 5);
        CHECK(provider.standardUpdatesAtDeclaration == 0);
        CHECK(provider.standardUpdates == 1);
        CHECK(provider.lastOrdinal == 5);
        // A retry at the same ordinal declares the same start again.
        CHECK(window.update(provider.renderer(), 5, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
        CHECK(provider.declared == 2);
        CHECK(provider.declaredStart == 3);
        CHECK(provider.standardUpdates == 2);
    }

    TEST_CASE("a window without a start, or one that begins after the input, declares nothing")
    {
        FakeProvider provider;
        details::InputWindow window;
        window.attach(&FakeProvider::query);
        SUBCASE("initialization")
        {
            window.set(0);
        }
        SUBCASE("a window that begins after the input")
        {
            window.set(6);
        }
        SUBCASE("no start set")
        {
        }
        CHECK(window.update(provider.renderer(), 5, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
        CHECK(provider.declared == 0);
        CHECK(provider.standardUpdates == 1);
    }

    TEST_CASE("a window that begins at the input ordinal is declared")
    {
        FakeProvider provider;
        details::InputWindow window;
        window.attach(&FakeProvider::query);
        window.set(5);
        CHECK(window.update(provider.renderer(), 5, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
        CHECK(provider.declared == 1);
        CHECK(provider.declaredStart == 5);
    }

    TEST_CASE("missing, unsupported and malformed tables leave only the standard update")
    {
        FakeProvider provider;
        details::InputWindow window;
        SUBCASE("no extension query")
        {
            window.attach(nullptr);
        }
        SUBCASE("unsupported extension")
        {
            provider.supported = false;
            window.attach(&FakeProvider::query);
        }
        SUBCASE("missing table")
        {
            provider.nullTable = true;
            window.attach(&FakeProvider::query);
        }
        SUBCASE("wrong version")
        {
            provider.inputWindow.version = 2;
            window.attach(&FakeProvider::query);
        }
        SUBCASE("missing callback")
        {
            provider.inputWindow.declare = nullptr;
            window.attach(&FakeProvider::query);
        }
        window.set(3);
        CHECK(window.update(provider.renderer(), 5, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
        CHECK(provider.declared == 0);
        CHECK(provider.standardUpdates == 1);
    }

    TEST_CASE("a failing standard update keeps its result")
    {
        FakeProvider provider;
        provider.standardFails = true;
        details::InputWindow window;
        window.attach(&FakeProvider::query);
        window.set(3);
        CHECK(window.update(provider.renderer(), 5, &FakeProvider::standard).status == OVRTX_API_ERROR);
        CHECK(provider.declared == 1);
        CHECK(provider.standardUpdates == 1);
    }

    TEST_CASE("windows set again before an update declare the first window's start")
    {
        FakeProvider provider;
        details::InputWindow window;
        window.attach(&FakeProvider::query);
        window.set(3);
        CHECK(window.update(provider.renderer(), 4, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
        CHECK(provider.declaredStart == 3);
        // Steps at windows 6 and 8 render nothing, so the window at 10 declares 6.
        window.set(6);
        window.set(8);
        window.set(10);
        CHECK(window.update(provider.renderer(), 11, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
        CHECK(provider.declaredStart == 6);
        CHECK(provider.declaredOrdinal == 11);
        // The window after that update declares its own start again.
        window.set(12);
        CHECK(window.update(provider.renderer(), 13, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
        CHECK(provider.declaredStart == 12);
        CHECK(provider.declared == 3);
    }

    TEST_CASE("a skipped window without a start declares nothing until the next update")
    {
        FakeProvider provider;
        details::InputWindow window;
        window.attach(&FakeProvider::query);
        SUBCASE("the skipped window has no start")
        {
            window.set(0);
            window.set(8);
        }
        SUBCASE("the later window has no start")
        {
            window.set(6);
            window.set(0);
            window.set(8);
        }
        CHECK(window.update(provider.renderer(), 9, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
        CHECK(provider.declared == 0);
        CHECK(provider.standardUpdates == 1);
        window.set(10);
        CHECK(window.update(provider.renderer(), 11, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
        CHECK(provider.declared == 1);
        CHECK(provider.declaredStart == 10);
    }

    TEST_CASE("a failed update leaves its window's start for the next one")
    {
        FakeProvider provider;
        provider.standardFails = true;
        details::InputWindow window;
        window.attach(&FakeProvider::query);
        window.set(3);
        CHECK(window.update(provider.renderer(), 4, &FakeProvider::standard).status == OVRTX_API_ERROR);
        provider.standardFails = false;
        window.set(5);
        CHECK(window.update(provider.renderer(), 6, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
        CHECK(provider.declared == 2);
        CHECK(provider.declaredStart == 3);
        CHECK(provider.declaredOrdinal == 6);
    }

    TEST_CASE("attachment and detachment discard a window no update used")
    {
        FakeProvider provider;
        details::InputWindow window;
        window.attach(&FakeProvider::query);
        window.set(3);
        SUBCASE("reattach")
        {
            window.attach(&FakeProvider::query);
            window.set(5);
            CHECK(window.update(provider.renderer(), 6, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
            CHECK(provider.declared == 1);
            CHECK(provider.declaredStart == 5);
        }
        SUBCASE("detach")
        {
            window.reset();
            window.set(5);
            CHECK(window.update(provider.renderer(), 6, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
            CHECK(provider.declared == 0);
        }
        SUBCASE("detach, then attach")
        {
            window.reset();
            window.attach(&FakeProvider::query);
            window.set(5);
            CHECK(window.update(provider.renderer(), 6, &FakeProvider::standard).status == OVRTX_API_SUCCESS);
            CHECK(provider.declared == 1);
            CHECK(provider.declaredStart == 5);
        }
        CHECK(provider.standardUpdates == 1);
    }
}
