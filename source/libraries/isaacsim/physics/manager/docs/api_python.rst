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

.. _isaacsim-physics-manager-api-python:

==============================
Python guide and API reference
==============================

.. currentmodule:: isaacsim.physics.manager

.. automodule:: isaacsim.physics.manager
    :members:
    :undoc-members:
    :show-inheritance:

Warp tensor views
=================

Use ``create_entity`` to create views that read and write Warp
arrays. The engine supplies the registered operations. The manager checks the dispatch contract
and preserves direct Python callbacks and their returned buffers.

Native engine integration
-------------------------

``NativeTensorAdapter`` connects a native engine's buffer requirements to the Warp data plane.
An engine registers its adapter during activation with ``register_native_tensor_adapter`` and
removes it during shutdown with ``unregister_native_tensor_adapter``.
The engine name matches the name passed to ``create_entity`` exactly. New views retain the adapter
selected at creation; replacing or removing a registration does not change existing views.

The default adapter waits for Warp producers before calling the blocking native tensor API.
An engine adapter can also adjust device placement, indexing, or private buffer layouts.
OvPhysX owns these adjustments in its backend. Python-registered callbacks bypass native adapters
so their stream ordering and CUDA graph capture behavior are preserved.

``attach_warp_dispatch`` supports engines that construct their own views. It attaches dispatch
once per view. Attaching an attached view again replaces a default adapter, so such an engine can
still register an adapter. Attaching again with the same adapter or none does nothing; attaching with
a different adapter in place of an engine-specific one raises ``ValueError``.
``invalid_fill_value`` supplies the shared dropped-row marker for indexed reads.
Import shared tensor enums, specifications, and the tensor registry from
``isaacsim.physics.registration``.
