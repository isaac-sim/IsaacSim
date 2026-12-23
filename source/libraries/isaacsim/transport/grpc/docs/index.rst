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
.. _isaacsim-transport-grpc:

=======================
isaacsim-transport-grpc
=======================

Use ``isaacsim-transport-grpc`` (CMake group ``isaacsim_transport_grpc``) to send
OV Sim World State requests over gRPC. The distribution includes the gRPC runtime and
its notices. It depends on Common and :ref:`isaacsim-protocol-ovsim`.

* On the host, pass a ``GrpcListener`` to :ref:`isaacsim-server-simulation`.
* In the client process, pass a ``GrpcConnection`` to :ref:`isaacsim-context-remote`.

The server and client depend only on the transport interfaces for these calls.
In Python, ``isaacsim.transport.grpc`` provides ``GrpcConnectionConfig`` and
``GrpcListenerConfig`` to configure the connection and listener. The resulting objects
are ``IWorldStateConnection`` and ``IWorldStateListener`` handles from
``isaacsim.protocol.ovsim``. Failures raise ``isaacsim.common.exceptions.StatusError``.

In C++, use ``GrpcConnection.hpp`` and ``GrpcListener.hpp``. Only modules built with this
library can use the service stubs and calls directly because they expose gRPC types.
See :doc:`api_cpp`.

.. toctree::
    :maxdepth: 2

    api_cpp
