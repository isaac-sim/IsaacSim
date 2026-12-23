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

.. _isaacsim-protocol-ovsim:

=======================
isaacsim-protocol-ovsim
=======================

The ``isaacsim-protocol-ovsim`` distribution (CMake group ``isaacsim_protocol_ovsim``)
defines how the :ref:`server <isaacsim-server-simulation>` and
:ref:`remote client <isaacsim-context-remote>` exchange simulation data.
It depends on Common and Protobuf and works with different transports, including
:ref:`isaacsim-transport-grpc`. It does not require gRPC.

The public C++ headers define the protocol independently of the transport.

- ``Protocol.hpp`` identifies the pinned protocol revision and Protobuf packages.
- ``Call.hpp``, ``IWorldStateConnection.hpp``, and ``IWorldStateListener.hpp`` define the
  call, connection, and listener interfaces for World State requests.
- ``Messages.hpp`` declares the messages that these interfaces use.

Only modules built with this library can use the generated messages, value codec, and status
helpers because they expose Protobuf types. See :doc:`api_cpp`.

In Python, ``isaacsim.protocol.ovsim`` registers ``IWorldStateConnection`` and
``IWorldStateListener`` as opaque handles. The transport creates these handles.

The distribution includes the following protocol definitions.

- ``WorldStateService`` in ``nvidia/omniverse/simulation/worldstate/v1/worldstate.proto`` reads and
  writes time-indexed attribute values.
- ``ControlPlaneService`` in ``nvidia/omniverse/simulation/v1/simulation.proto`` creates and
  controls simulations.
- ``WorldStateTermination`` in ``isaacsim/multinode/lifecycle/v1/world_state_termination.proto`` is
  the typed detail of a call refused because its simulation is not running.

The protocol files are unchanged copies from omniverse-simulation-internal at revision
``e43178dfb6d6889f4dd702deb87aaf9b3461d7f3``. The build checks them against their pinned digests
and compiles their C++ messages into this library only; a transport generates its own service
stubs from the same files.

.. toctree::
    :maxdepth: 2

    api_cpp
