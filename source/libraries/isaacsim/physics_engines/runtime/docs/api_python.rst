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

.. _isaacsim-physics-engines-runtime-api-python:

==============================
Python guide and API reference
==============================

.. currentmodule:: isaacsim.physics_engines.runtime

Before the first OVStage population, call :func:`setup`. Also call it before you import a backend
that must use the packaged runtime directly. Setup prepares all installed engines, regardless
of which engine the application selects, and delegates generic OVStage loading to
:ref:`isaacsim.usd.ovstage <isaacsim-usd-ovstage>`. When the Newton engine is installed, setup
registers the necessary Newton and PhysX USD schemas. To convert between Python stages and stage
pointers, use :func:`isaacsim.usd.ovstage.get_stage_pointer` and
:func:`isaacsim.usd.ovstage.borrow_stage`.

To resolve prim paths and per-segment regular-expression patterns on a stage, pass the address of its native
``ovstage_instance_t`` to :func:`resolve_paths`. To check which API schemas the selected prims have applied, pass
the same address to :func:`have_applied_schemas`. To count the prims with given API schemas in the prim range (the prim
and all its descendants) of each selected prim, pass it to :func:`count_applied_schemas_in_prim_range`.

* :func:`count_applied_schemas_in_prim_range`: Count, for each listed prim, the prims in its prim range that have
  all the given API schemas applied.
* :func:`have_applied_schemas`: Report, for each listed prim, whether it has all the given API schemas applied.
* :func:`resolve_paths`: Resolve prim paths and path patterns to the prims they select.
* :func:`setup`: Prepare the installed physics engines and the OVStage runtime.

.. autofunction:: count_applied_schemas_in_prim_range

.. autofunction:: have_applied_schemas

.. autofunction:: resolve_paths

.. autofunction:: setup
