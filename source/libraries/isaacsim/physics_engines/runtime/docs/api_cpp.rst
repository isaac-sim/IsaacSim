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
.. _isaacsim-physics-engines-runtime-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/physics_engines/runtime/PathResolution.hpp`` and
``isaacsim/physics_engines/runtime/SchemaQuery.hpp``. Link
``isaacsim::physics_engines-runtime``.

``resolvePaths()`` resolves prim paths and patterns on a borrowed OVStage stage, given as an opaque
``ovstage_instance_t`` pointer, and returns the existing and non-existing paths. A valid prim path selects its prim;
in any other pattern, each ``/`` segment is an ECMAScript regular expression that must match the whole prim name at
that depth. Resolution uses only the OVStage C API.

``haveAppliedSchemas()`` takes prim paths and API schema names and returns a CPU ``bool`` array with one entry per
prim path, true where the prim has every schema applied. Engines use it to decide which entity
types can wrap a selection.

``countAppliedSchemasInPrimRange()`` takes the same arguments and returns a CPU ``int64`` array with one entry per
prim path, the number of prims in the prim range of that prim (the prim and all its descendants) that have every
schema applied.
Engines use it to find the articulation root under a selected prim.

The declarations and Doxygen comments in ``PathResolution.hpp`` and ``SchemaQuery.hpp`` are the authoritative C++
reference.
