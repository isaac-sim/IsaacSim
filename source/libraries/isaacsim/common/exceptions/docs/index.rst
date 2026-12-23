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

.. _isaacsim-common-exceptions:
.. _isaacsim-common-exceptions-overview:

==========================
isaacsim.common.exceptions
==========================

``isaacsim.common.exceptions`` defines the C++ and Python exception hierarchy that Isaac Sim's own
validation code raises. Every exception derives from a common ``IsaacSimException`` base. Callers
can catch any Isaac Sim exception through this base, or catch a specific subtype to inspect its
structured data.

The exception types are:

- ``PrimPathError`` --- a USD prim path does not refer to a usable prim. It contains the invalid
  path.
- ``PrimPathStringError`` --- a string does not parse as a valid USD prim path. It contains the
  invalid string.
- ``AttributeNameError`` --- a caller referenced an attribute name that does not exist or is not
  accepted. It contains the invalid attribute name.
- ``ValueTypeError`` --- a value's type does not match the type expected for an attribute. It
  contains the attribute name, the expected type, and the actual type.
- ``CudaRuntimeError`` --- a native CUDA operation failed or CUDA is unavailable. The C++ type
  exposes the operation name through ``getCallerName()`` and an optional result code through
  ``getErrorCode()``. This type has no Python binding.
- ``StatusError`` --- an operation that reports failure through an
  :ref:`isaacsim.common.interfaces <isaacsim-common-interfaces>` result failed at a throwing
  boundary. It contains the status code and typed diagnostic details. The
  ``isaacsim.common.interfaces`` module declares the C++ class. Python exports it and the
  ``StatusCode`` enumeration from ``isaacsim.common.exceptions``.

Each exception formats a human-readable message from its fields, available through ``what()`` in C++
and ``str(exception)`` in Python. The C++ base derives from ``std::exception``, so callers can also
catch ``std::exception`` when only a generic failure signal is necessary.

.. _isaacsim-common-exceptions-python-usage:

Python usage
------------

.. literalinclude:: snippets/handling.py
   :language: python
   :start-after: # [start-status]
   :end-before: # [end-status]
   :dedent: 4

See :doc:`api_cpp` and :doc:`api_python` for language-specific references.

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
