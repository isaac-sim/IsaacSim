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
 * @brief The single include point of the gRPC platform headers and the generated World State messages for code that
 * uses gRPC.
 */

#pragma once

#if defined(_WIN32)
// gRPC's own selection of the Winsock headers, parsed before isaacsim/protocol/ovsim/Wire.hpp removes IN.
#    include <grpc/event_engine/port.h> // IWYU pragma: keep
#endif

#include <isaacsim/protocol/ovsim/Wire.hpp> // IWYU pragma: export
