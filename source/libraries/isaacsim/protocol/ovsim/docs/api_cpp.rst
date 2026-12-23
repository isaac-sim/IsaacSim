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

.. _isaacsim-protocol-ovsim-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Link ``isaacsim::protocol-ovsim``. The SDK includes the following headers.

* ``Protocol.hpp`` identifies the protocol revision and packages.
* ``Call.hpp``, ``IWorldStateConnection.hpp``, and ``IWorldStateListener.hpp`` define
  the call, connection, and listener interfaces.
* ``Messages.hpp`` declares the messages that the interfaces use.

The SDK exposes no Protobuf definitions or headers. Only modules built with this library
can use the generated messages, value codec, and status helpers that depend on Protobuf.

Carry calls
-----------

The interfaces carry World State calls independently of the backend. They are unstable until a
second backend exists.

- ``Call.hpp`` declares how a call ends, ``CallStatus``, with a ``CallCode`` numbered as
  ``google.rpc.Code``; a client call's settings, ``CallOptions``, with its deadline and request
  metadata; the features a backend carries, ``Capabilities``; and the client and server views of
  one call, ``IClientCall`` and ``IServerCall``.
- ``IWorldStateConnection.hpp`` declares a client's ``IWorldStateConnection``. ``prepareCall()``
  creates a call with its options, and ``readWorldState()``, ``writeWorldState()`` and
  ``readSimulationTime()`` send it with the caller's messages and return its ``CallStatus``; the
  call then holds the trailing metadata, and another thread can ``cancel()`` it while it is in
  flight.
- ``IWorldStateListener.hpp`` declares a server's ``IWorldStateListener``, which dispatches calls to
  an ``IWorldStateHandler`` from ``start()`` until ``shutdown()``. The handler reads each call's
  request metadata, deadline and cancellation, adds trailing metadata, and returns its
  ``CallStatus``.

The interfaces name the generated messages through ``Messages.hpp``, which only declares them, so
code that sends or serves calls is built with this library. A transport implements them;
:ref:`isaacsim-transport-grpc` implements them over gRPC.

Convert values
--------------

The generated messages are in ``nvidia::omniverse::simulation::worldstate::v1`` and
``nvidia::omniverse::simulation::v1``. Include the World State messages through
``isaacsim/protocol/ovsim/Wire.hpp``, which also keeps the Windows headers from breaking them.

``ValueCodec.hpp`` of ``isaacsim::protocol-ovsim`` declares ``encodeValues`` and ``decodeValues``,
which convert one attribute's ``Values`` to and from a ``ValueColumn``:

.. code-block:: cpp

    #include <isaacsim/protocol/ovsim/ValueCodec.hpp>

    namespace interfaces = isaacsim::common::interfaces;
    namespace wire = nvidia::omniverse::simulation::worldstate::v1;
    using isaacsim::protocol::ovsim::decodeValues;
    using isaacsim::protocol::ovsim::encodeValues;

    interfaces::Values positions(isaacsim::common::array::Array(
        std::vector<std::vector<float>>{ { 0.f, 0.f, 1.f }, { 0.f, 0.f, 2.f } }));
    positions.setTypeName("point3f");

    wire::Column column;
    column.mutable_attribute()->set_attribute_name("position");
    if (auto encoded = encodeValues(positions, *column.mutable_values()); !encoded.hasValue())
    {
        // encoded.getError() explains why the values have no protocol encoding.
    }

    auto decoded = decodeValues(column.values()); // Two float3 rows, named "point3f".

Decoded values use the row layout that ``isaacsim::usd::ovstage::WorldState`` reads: one row per
prim, the components of a value as a trailing axis, and an element axis after the prim axis for an
array value per prim. Encoding also accepts the other layouts and type spellings a ``WorldState``
write to a new attribute accepts. Send one row per prim: a column carries no prim count, so unlike a
``WorldState`` write, encoding does not broadcast a single string, or one numeric value to an
existing attribute, and does not split flat values across prims. Values without a type name are
encoded as ``WorldState`` stores a new attribute, in a column without ``type_name``, which is also
how a structural type name such as ``float_array`` travels: ``decodeValues()`` names such a column
with its structural type, while ``decodeWrittenValues()``, with which a host decodes writes, leaves
a one-component or text column untyped, so an existing attribute takes it as its stored type. Set
``type_name`` on the column for a structural type that the reader must check. The pinned protocol
describes ``type_name`` as a semantic type; a structural name there, such as ``double_array`` over
``packed_double_array``, decodes as that type too, and Isaac Sim's remote clients send one for a
structural type that their caller names. A ``uint64`` column decodes named
``uint64``, while a ``WorldState`` read leaves ``uint64`` values unnamed because USD strings and
tokens share that storage. A semantic type such as ``point3f`` travels as its structural type
(``float3``) and names itself in the column's ``type_name``.

The protocol and ``Values`` do not hold exactly the same data:

- Array values of different lengths in one column decode with ``StatusCode::eNotSupported``, since
  numeric values are rectangular.
- Opaque columns and multi-array values have no counterpart and report
  ``StatusCode::eNotSupported``.
- Element types without a protocol type, such as ``int16``, report ``StatusCode::eNotSupported``.
- Text must be UTF-8, as protocol strings are; other text reports
  ``StatusCode::eInvalidArgument``.
