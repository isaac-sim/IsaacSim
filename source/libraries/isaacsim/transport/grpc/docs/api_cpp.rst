..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.
.. _isaacsim-transport-grpc-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Link ``isaacsim::transport-grpc``. The installed SDK declares ``GrpcConnection.hpp`` and
``GrpcListener.hpp``, which name no gRPC type. The service stubs and the gRPC calls behind them use
gRPC types, so they are available only to modules built with this library.

Connect and listen
------------------

``GrpcConnection`` implements the ``IWorldStateConnection`` of :ref:`isaacsim-protocol-ovsim` over
one unencrypted gRPC channel without message size limits. ``GrpcConnection::create()`` takes a
``GrpcConnectionConfig`` with the service's ``host:port`` target and fails with
``StatusCode::eInvalidArgument`` for an empty one; the channel connects on the first call.
Connections to one target share a gRPC connection through gRPC's global subchannel pool.

``GrpcListener`` implements ``IWorldStateListener`` from :ref:`isaacsim-protocol-ovsim`.
Pass a ``GrpcListenerConfig`` to ``GrpcListener::create()``. Specify a listening address,
a maximum request size, and a maximum number of concurrent calls. Both limits must be
positive. Otherwise, creation fails with ``StatusCode::eInvalidArgument``.

The listener binds its address during ``start()``, for example when a
:ref:`SimulationServer <isaacsim-server-simulation>` starts. It rejects a port that another
server uses. To select a free port, specify port 0 and call ``getPort()`` after ``start()``
to find the bound port. The listener dispatches each call on a gRPC thread with gRPC messages.

Use the service stubs
---------------------

Modules built with this library can include the generated gRPC service stubs,
``nvidia/omniverse/simulation/worldstate/v1/worldstate.grpc.pb.h`` and
``nvidia/omniverse/simulation/v1/simulation.grpc.pb.h``. Their messages are compiled into
:ref:`isaacsim-protocol-ovsim` only, which keeps one registration of each protobuf type in a
process.
