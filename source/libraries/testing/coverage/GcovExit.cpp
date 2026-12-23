// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <cstdlib>

// The GCC runtime defines this name.
extern "C" void __gcov_dump(); // NOLINT(readability-identifier-naming)

/**
 * @brief Save native coverage before a test dependency terminates the process.
 * @param[in] status Process exit status.
 * @note Preloaded only for coverage tests; coverage file I/O is not signal-safe.
 */
// Interposes the C library function, so it keeps the C library name.
extern "C" [[noreturn]] void _exit(int status) // NOLINT(readability-identifier-naming)
{
    // OvPhysX's shutdown handler calls _exit before GCC's normal exit handlers.
    // The preloaded GCC runtime shares __gcov_master with instrumented libraries.
    __gcov_dump();
    std::_Exit(status);
}
