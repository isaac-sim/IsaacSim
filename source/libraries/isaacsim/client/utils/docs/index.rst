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

.. _isaacsim-client-utils:
.. _isaacsim-client-utils-overview:

=====================
isaacsim.client.utils
=====================

Use ``isaacsim.client.utils`` to query prims and assign semantic labels.

.. _isaacsim-client-utils-stage-prim-semantics:

Context, prim, and semantics utilities
--------------------------------------

Every prim and semantics function takes a simulation context as its first argument: a
``std::shared_ptr<isaacsim::common::interfaces::IContext>`` in C++, or an
``isaacsim.common.interfaces.IContext`` in Python. Pass a ``UsdContext`` stage from
:ref:`isaacsim.context.usd <isaacsim-context-usd>`.

The functions use only the context interfaces.
They read prim hierarchies through generated attributes such as ``usd-children``. They cast the
context to ``IPrim`` to edit API schemas. The functions reject a null or ``None``
context. Failed context operations report a ``StatusError`` exception.

The ``prim`` and ``semantics`` sub-modules group the prim hierarchy queries and semantic labeling
functions. The C++ header ``Context.hpp`` also exposes helpers for client modules. These helpers
validate a context, cast it to its capabilities, and convert failed ``Result`` values into
``StatusError``.

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
