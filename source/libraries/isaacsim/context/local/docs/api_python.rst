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

.. _isaacsim-context-local-api-python:

==============================
Python guide and API reference
==============================

The Python API exposes the ``LocalContext`` and the
``make_local_context`` factory, which creates an empty context or borrows
an open stage. It re-exports ``StatusError`` and ``StatusCode``: every failed
operation raises ``StatusError``, whose ``code`` classifies the failure.
``LocalContext`` derives from
``isaacsim.common.interfaces.IStage``.

.. _isaacsim-context-local-python-usage:

Usage
=====

Author the stage. Finalize it. Initialize the physics manager with the
simulation stage. ``export_to_string`` is available before ``finalize`` only,
because OVStage stages do not support serialization:

.. literalinclude:: snippets/simulate.py
   :language: python
   :start-after: # [start-simulate]
   :end-before: # [end-simulate]

Pass a stage identifier and backend to ``make_local_context`` to borrow a stage that another
owner opened, such as a ``UsdContext``. A borrowed OVStage stage starts the simulation phase, and
a borrowed OpenUSD stage starts authoring. The context only detaches a borrowed stage, so the owner
keeps it open while the context uses it:

.. literalinclude:: snippets/borrow.py
   :language: python
   :start-after: # [start-borrow]
   :end-before: # [end-borrow]

The Python example is :ref:`Borrow an open stage <isaacsim-libraries-example-context.borrowed_stage.python>`.

.. _isaacsim-context-local-python-summary:

Summary
=======

* ``make_local_context``
* ``LocalContext``
* ``run_command_statistics``
* ``StatusError``
* ``StatusCode``

.. _isaacsim-context-local-python-reference:

Reference
=========

.. autofunction:: isaacsim.context.local.make_local_context

.. autofunction:: isaacsim.context.local.run_command_statistics

.. autoclass:: isaacsim.context.local.LocalContext
    :members:
    :inherited-members:

``StatusError`` and ``StatusCode`` are re-exported from ``isaacsim.common.exceptions``.
