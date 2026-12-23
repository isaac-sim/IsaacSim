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

#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>

#include <string>
#include <utility>

namespace nb = nanobind;
using isaacsim::common::interfaces::bindings::checked;
namespace ovsim = isaacsim::protocol::ovsim;
namespace transport = isaacsim::transport::grpc;

NB_MODULE(_bindings, module)
{
    module.doc() = "Carry the OV Sim World State protocol over gRPC.";
    // isaacsim.common.exceptions registers the translator that raises StatusError, and isaacsim.protocol.ovsim
    // registers the IWorldStateConnection and IWorldStateListener base types.
    nb::module_::import_("isaacsim.common.exceptions");
    nb::module_::import_("isaacsim.protocol.ovsim");
    // Defaults come from the C++ settings, so the two cannot drift.
    const transport::GrpcListenerConfig listenerDefaults;

    nb::class_<transport::GrpcConnectionConfig>(module, "GrpcConnectionConfig", "Settings of a GrpcConnection.")
        .def(
            "__init__",
            [](transport::GrpcConnectionConfig* self, std::string target)
            { new (self) transport::GrpcConnectionConfig{ std::move(target) }; },
            nb::arg("target"),
            R"doc(Create connection settings.

Args:
    target: Address of the World State service, as ``host:port`` or any gRPC target.

Example:

.. code-block:: python

    >>> config = GrpcConnectionConfig("127.0.0.1:50051"))doc")
        .def_rw("target", &transport::GrpcConnectionConfig::target, "Address of the World State service.");

    nb::class_<transport::GrpcConnection, ovsim::IWorldStateConnection>(
        module, "GrpcConnection",
        R"doc(A connection to an OV Sim World State service over one unencrypted gRPC channel without message size
limits, which connects on its first call. Connections to one target share a gRPC connection.)doc")
        .def_static(
            "create",
            [](transport::GrpcConnectionConfig config)
            { return checked(transport::GrpcConnection::create(std::move(config))); },
            nb::arg("config"),
            R"doc(Create a connection.

Args:
    config: Connection settings.

Returns:
    The connection.

Raises:
    StatusError: ``INVALID_ARGUMENT`` for an empty target.

Example:

.. code-block:: python

    >>> connection = GrpcConnection.create(GrpcConnectionConfig("127.0.0.1:50051")))doc")
        .def_prop_ro("target", &transport::GrpcConnection::getTarget, "Address the connection calls.");

    nb::class_<transport::GrpcListenerConfig>(module, "GrpcListenerConfig", "Settings of a GrpcListener.")
        .def(
            "__init__",
            [](transport::GrpcListenerConfig* self, std::string address, int maximumRequestBytes, int maximumThreads) {
                new (self) transport::GrpcListenerConfig{ std::move(address), maximumRequestBytes, maximumThreads };
            },
            nb::arg("address") = listenerDefaults.address, nb::kw_only(),
            nb::arg("maximum_request_bytes") = listenerDefaults.maximumRequestBytes,
            nb::arg("maximum_threads") = listenerDefaults.maximumThreads,
            R"doc(Create listener settings.

Args:
    address: Address to listen on, as ``host:port``; port 0 selects a free port.
    maximum_request_bytes: Largest request accepted, in bytes; must be positive. Responses are not limited.
    maximum_threads: Most calls served at once; must be positive. Later calls fail with ``RESOURCE_EXHAUSTED`` until
        one finishes.

Example:

.. code-block:: python

    >>> config = GrpcListenerConfig("127.0.0.1:0", maximum_threads=4))doc")
        .def_rw("address", &transport::GrpcListenerConfig::address, "Address to listen on, as ``host:port``.")
        .def_rw("maximum_request_bytes", &transport::GrpcListenerConfig::maximumRequestBytes,
                "Largest request accepted, in bytes.")
        .def_rw("maximum_threads", &transport::GrpcListenerConfig::maximumThreads, "Most calls served at once.");

    nb::class_<transport::GrpcListener, ovsim::IWorldStateListener>(
        module, "GrpcListener",
        R"doc(Accepts OV Sim World State calls over gRPC, on an unencrypted port that no other server shares. It binds
its address when the server that uses it starts.)doc")
        .def_static(
            "create",
            [](transport::GrpcListenerConfig config)
            { return checked(transport::GrpcListener::create(std::move(config))); },
            nb::arg("config"),
            R"doc(Create a listener.

Args:
    config: Listener settings.

Returns:
    The listener, not yet bound.

Raises:
    StatusError: ``INVALID_ARGUMENT`` for a request size or thread limit that is not positive.

Example:

.. code-block:: python

    >>> listener = GrpcListener.create(GrpcListenerConfig()))doc")
        .def_prop_ro("port", &transport::GrpcListener::getPort,
                     "Port the listener bound, such as the free port that port 0 selects; 0 before it starts.");
}
