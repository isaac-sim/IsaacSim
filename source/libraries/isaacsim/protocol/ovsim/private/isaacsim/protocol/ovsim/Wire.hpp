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

/**
 * @file
 * @brief The single include point of the generated World State messages, safe to combine with the Windows headers.
 */

#pragma once

#if defined(_WIN32)
// Every header that uses IN must be parsed before IN is removed below, so that its include guard skips it when a later
// header includes it again; parsed for the first time after the removal, it fails to compile. Parse the Winsock and
// Windows headers that use it here.
#    if !defined(NOMINMAX)
#        define ISAACSIM_PROTOCOL_OVSIM_DEFINED_NOMINMAX
#        define NOMINMAX
#    endif
#    if !defined(WIN32_LEAN_AND_MEAN)
#        define ISAACSIM_PROTOCOL_OVSIM_DEFINED_WIN32_LEAN_AND_MEAN
#        define WIN32_LEAN_AND_MEAN
#    endif
#    include <winsock2.h> // IWYU pragma: keep
#    include <ws2tcpip.h> // IWYU pragma: keep
// mswsock.h must follow the Winsock headers.
#    include <mswsock.h> // IWYU pragma: keep
#    include <windows.h> // IWYU pragma: keep
#    if defined(ISAACSIM_PROTOCOL_OVSIM_DEFINED_WIN32_LEAN_AND_MEAN)
#        undef WIN32_LEAN_AND_MEAN
#        undef ISAACSIM_PROTOCOL_OVSIM_DEFINED_WIN32_LEAN_AND_MEAN
#    endif
#    if defined(ISAACSIM_PROTOCOL_OVSIM_DEFINED_NOMINMAX)
#        undef NOMINMAX
#        undef ISAACSIM_PROTOCOL_OVSIM_DEFINED_NOMINMAX
#    endif
#endif

#include <nvidia/omniverse/simulation/worldstate/v1/worldstate.pb.h> // IWYU pragma: export

// windows.h defines IN as empty and GetMessage as GetMessageA or GetMessageW, which break FilterOp::IN and
// Reflection::GetMessage. Protobuf hides these macros only inside its own headers, so remove them for every file that
// includes this one.
#undef IN
#undef GetMessage
