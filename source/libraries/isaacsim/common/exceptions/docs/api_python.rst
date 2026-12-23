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

.. _isaacsim-common-exceptions-api-python:

==============================
Python guide and API reference
==============================

The Python API exposes the exception types below through nanobind. Native-only
``CudaRuntimeError`` is not exported. Every exception
is a subclass of ``IsaacSimException``, which is itself a subclass of the built-in ``Exception``.

.. _isaacsim-common-exceptions-python-summary:

Summary
========

* ``IsaacSimException``
* ``PrimPathError``
* ``PrimPathStringError``
* ``AttributeNameError``
* ``ValueTypeError``
* ``StatusError``

Native operations set the structured attributes of ``PrimPathError``, ``PrimPathStringError``,
``AttributeNameError`` and ``ValueTypeError``. Constructing these exceptions directly in Python
accepts positional message arguments only, and the instance has no structured attributes. When an
exception may come from either source, read its attributes with ``getattr``, such as
``getattr(error, "prim_path", None)``.
``StatusError`` accepts its code and details in Python as well.

.. _isaacsim-common-exceptions-python-base:

IsaacSimException
==================

Catch ``IsaacSimException`` to handle any Isaac Sim exception, independently of its subtype:

.. literalinclude:: snippets/handling.py
   :language: python
   :start-after: # [start-base]
   :end-before: # [end-base]
   :dedent: 4

.. _isaacsim-common-exceptions-python-invalid-prim-path:

PrimPathError
================

This exception indicates that a USD prim path does not refer to a usable prim. It exposes the
invalid path through ``prim_path``.

.. _isaacsim-common-exceptions-python-invalid-prim-path-string:

PrimPathStringError
=======================

This exception indicates that a string does not parse as a valid USD prim path. It exposes the
invalid string through ``prim_path``.

.. _isaacsim-common-exceptions-python-invalid-attribute-name:

AttributeNameError
======================

This exception indicates that a caller references a nonexistent or unsupported attribute name. It
exposes the invalid name through ``attribute_name``.

.. _isaacsim-common-exceptions-python-invalid-value-type:

ValueTypeError
==================

This exception indicates that a value's type does not match the expected attribute type. It exposes
``attribute_name``, ``expected_type``, and ``actual_type``.

.. _isaacsim-common-exceptions-python-status-error:

StatusError
===========

This exception indicates a failed operation that reports failure through an
``isaacsim.common.interfaces`` result. It exposes the ``StatusCode`` through ``code``. It exposes
typed diagnostics, such as a failed participant, through ``details``. Python code can also raise
this exception, for example to report a specific code from an orchestration participant:

.. literalinclude:: snippets/handling.py
   :language: python
   :start-after: # [start-status]
   :end-before: # [end-status]
   :dedent: 4

.. autoexception:: isaacsim.common.exceptions.StatusError
    :members:

.. autoclass:: isaacsim.common.exceptions.StatusCode
    :members:
