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

#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <nanobind/nanobind.h>

namespace nb = nanobind;
namespace ovsim = isaacsim::protocol::ovsim;

NB_MODULE(_bindings, module)
{
    module.doc() = "Backend handles of the OV Sim World State protocol.";

    nb::class_<ovsim::IWorldStateConnection>(module, "IWorldStateConnection",
                                             R"doc(A client's connection to an OV Sim World State service.

An opaque handle, unstable until a second backend exists. Construct one with a transport, such as
``GrpcConnection.create()`` of ``isaacsim.transport.grpc``.)doc");

    nb::class_<ovsim::IWorldStateListener>(module, "IWorldStateListener",
                                           R"doc(Accepts OV Sim World State calls for one server.

An opaque handle, unstable until a second backend exists. Construct one with a transport, such as
``GrpcListener.create()`` of ``isaacsim.transport.grpc``.)doc");
}
