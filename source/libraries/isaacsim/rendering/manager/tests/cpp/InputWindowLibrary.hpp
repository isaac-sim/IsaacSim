// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>

/**
 * @file
 * @brief Interface of the test renderer library that adds a counting ovrtx.raster.input_window.v1 table to the RTX one.
 * @details The library links the real renderer library, so every ovrtx_ entry point resolves to it. It replaces only
 * ovrtx_query_extension, to return an ovr_input_window_v1 table whose declare() records each declaration and accepts
 * it. Tests find the functions below by name. The test cases that use it run only when
 * ISAACSIM_TEST_INPUT_WINDOW_LIBRARY names it, as their ctest entry does.
 */

/** @brief Declarations of the table since the library loaded or since the last reset. */
struct InputWindowDeclarations
{
    /** @brief declare() calls. */
    uint64_t count = 0;
    /** @brief Input start of the last call. */
    uint64_t start = 0;
    /** @brief Ordinal of the last call. */
    uint64_t ordinal = 0;
};

/** @brief Read the declarations. */
using GetInputWindowDeclarations = InputWindowDeclarations (*)();
/** @brief Forget the declarations so far. */
using ResetInputWindowDeclarations = void (*)();

/** @brief Name of the GetInputWindowDeclarations entry point. */
constexpr char g_kGetInputWindowDeclarations[] = "isaacsim_test_input_window_declarations";
/** @brief Name of the ResetInputWindowDeclarations entry point. */
constexpr char g_kResetInputWindowDeclarations[] = "isaacsim_test_input_window_reset";
