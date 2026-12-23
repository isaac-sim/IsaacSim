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

.. _isaacsim-client-utils-api-python:

==============================
Python guide and API reference
==============================

.. currentmodule:: isaacsim.client.utils

.. _isaacsim-client-utils-python-summary:

Summary
=======

* :ref:`Prim <isaacsim-client-utils-python-prim>`
* :ref:`Semantics <isaacsim-client-utils-python-semantics>`

Every function takes a simulation context (``isaacsim.common.interfaces.IContext``) as
its first argument, such as a created ``UsdContext`` stage. Functions reject ``None``. Failed
context operations raise ``isaacsim.common.exceptions.StatusError``:

.. literalinclude:: snippets/prims_and_labels.py
   :language: python
   :start-after: # [start-utils]
   :end-before: # [end-utils]

.. _isaacsim-client-utils-python-prim:

Prim
====

Prim functions traverse the hierarchy of the context. Paths are absolute USD path strings (for
example, ``"/World/Cube"``).

.. autofunction:: isaacsim.client.utils.prim.find_matching_prim_paths

.. autofunction:: isaacsim.client.utils.prim.get_all_matching_child_prims

.. autofunction:: isaacsim.client.utils.prim.get_first_matching_child_prim

.. autofunction:: isaacsim.client.utils.prim.get_first_matching_parent_prim

.. _isaacsim-client-utils-python-semantics:

Semantics
=========

The semantic functions store labels under ``SemanticsLabelsAPI`` with taxonomy as the key (default:
``"class"``).

.. autofunction:: isaacsim.client.utils.semantics.add_labels

.. autofunction:: isaacsim.client.utils.semantics.get_labels

.. autofunction:: isaacsim.client.utils.semantics.remove_labels

.. autofunction:: isaacsim.client.utils.semantics.remove_all_labels
