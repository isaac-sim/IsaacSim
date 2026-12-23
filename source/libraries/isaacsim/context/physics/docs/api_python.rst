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

.. _isaacsim-context-physics-api-python:

==============================
Python guide and API reference
==============================

The Python API exposes the ``PhysicsContext`` class and the ``make_physics_context`` factory. It
re-exports ``StatusError`` and ``StatusCode``: every failed operation raises ``StatusError``, whose
``code`` classifies the failure. ``PhysicsContext`` derives from
``isaacsim.common.interfaces.IStage``, so you pass it as the ``context`` argument of the
physics entity wrappers.

.. _isaacsim-context-physics-python-summary:

Summary
=======

* ``make_physics_context``
* ``PhysicsContext``
* ``StatusError``
* ``StatusCode``

.. _isaacsim-context-physics-python-usage:

Usage
=====

Read and write the data of entity views, such as ``transforms``. The first access to a selection
resolves its entity types and creates the view that serves the attribute with the physics manager's
active engine. Numeric values are ``warp.array``
values whose first dimension indexes the entities. Numbers written to a floating-point engine
tensor, such as ``float32`` for PhysX rigid-body data, are cast to its dtype; a Boolean or integer
tensor takes them as given. Multi-buffer operations read and write tuples of arrays. See the
:doc:`C++ guide <cpp_api/index>` for the attribute names.

This example assumes an active physics engine with rigid bodies at ``/World/A`` and
``/World/B``. Creating a ``PhysicsContext`` alone does not start the engine.

.. literalinclude:: snippets/read_write.py
   :language: python
   :start-after: # [start-read-write]
   :end-before: # [end-read-write]

.. _isaacsim-context-physics-python-reference:

Reference
=========

.. autofunction:: isaacsim.context.physics.make_physics_context

.. autoclass:: isaacsim.context.physics.PhysicsContext
    :members:

The module re-exports ``StatusError`` and ``StatusCode`` from ``isaacsim.common.exceptions``.
