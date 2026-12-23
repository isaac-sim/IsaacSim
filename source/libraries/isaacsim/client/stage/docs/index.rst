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

.. _isaacsim-client-stage:
.. _isaacsim-client-stage-overview:

=====================
isaacsim.client.stage
=====================

Use ``isaacsim.client.stage`` to work with an entire stage. Pass a simulation context such
as a ``UsdContext`` from :ref:`isaacsim.context.usd <isaacsim-context-usd>`. For individual
prims, see :ref:`isaacsim.client.prims <isaacsim-client-prims>`.

:py:class:`~isaacsim.client.stage.Stage` is a view over a context. It defines, moves, and removes
prims, adds references, reads and writes stage metadata, and saves the stage. It does not create
or open a stage; ``close_stage`` closes the context's stage. First, create the stage through the
context implementation. The view rejects ``None``.

The view accesses the context only through the ``isaacsim.common.interfaces`` types. It casts the
context to ``IPrim`` for prim edits. For stage metadata, references, and saving, it
casts the context to ``IStage``. Contexts without the necessary capability raise
``StatusError`` with code ``NOT_SUPPORTED``.

.. literalinclude:: snippets/stage_view.py
   :language: python
   :start-after: # [start-stage]
   :end-before: # [end-stage]

Prim wrappers return a view over their context from ``get_stage()``.

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
