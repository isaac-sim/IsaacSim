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

.. _isaacsim-libraries-coding-standards-c-api-docs:

===================
C API documentation
===================

Use Doxygen comments to describe the public contract of a C API. A comment describes what a caller
can rely on. It does not describe the implementation history. For the code rules of the C API, see
:ref:`isaacsim-libraries-coding-standards-c`.

.. _isaacsim-libraries-coding-standards-c-api-docs-scope:

Document every public item
==========================

Document every exported function, typedef, structure, structure field, enumeration, enumeration
value, callback, constant, and public macro.

Start each comment with a short ``@brief`` sentence. Add details only when they are necessary
for callers to use the API correctly. Use complete sentences, US English, and the repository
120-column limit.

.. _isaacsim-libraries-coding-standards-c-api-docs-params:

Describe parameters and results
===============================

Tell the caller what to pass and what to expect in return.

- Use ``@param[in]``, ``@param[out]``, and ``@param[in,out]`` for every function parameter.
- Use ``@return`` to describe the result and the meaning of each status category.
- Check the comment against the implementation. List only the statuses that the function can
  return, and the conditions that cause them. Name only functions, types, and files that exist.

.. _isaacsim-libraries-coding-standards-c-api-docs-memory:

Describe pointers, buffers, and values
======================================

Document the memory and the values that cross the API.

- For each pointer, state whether it can be ``NULL``, who owns it, and how long it remains valid.
  Also state whether the called function keeps the pointer.
- For buffers and strings, document the size units, null termination, truncation, and required
  capacity.
- Document numeric units, valid ranges, sentinel values, and zero-initialization behavior.

.. _isaacsim-libraries-coding-standards-c-api-docs-threading:

Describe threading and ABI behavior
===================================

Document the rules that a caller must follow to use the API safely and to keep the ABI stable.

- When they apply, document thread safety, the threads that invoke callbacks, serialization, and
  reentrancy restrictions.
- Explain ABI initialization fields such as ``structSize``. Describe the behavior for newer or
  smaller structures.

.. _isaacsim-libraries-coding-standards-c-api-docs-tags:

Use Doxygen tags
================

Use only the tags that add information for the caller.

- Use ``@pre``, ``@post``, ``@note``, ``@warning``, ``@deprecated``, and ``@since`` only when they
  add information that the caller can use.
- Do not use C++-specific tags or concepts such as ``@class``, ``@tparam``, ``@throws``,
  exceptions, or namespaces. For C++ APIs, see
  :ref:`isaacsim-libraries-coding-standards-cpp-api-docs`.

.. _isaacsim-libraries-coding-standards-c-api-docs-example:

Example
=======

This example shows a complete comment for a function that copies bytes into a buffer that the
caller owns.

.. code-block:: c

   /**
    * @brief Copy bytes into a caller-owned buffer.
    *
    * The function does not retain either pointer and may be called concurrently.
    *
    * @param[in] source Source bytes. Must not be NULL when `size` is nonzero.
    * @param[out] destination Caller-owned output buffer with capacity of at least `size` bytes.
    * @param[in] size Number of bytes to copy.
    * @return The operation result.
    */
   IsaacSimExampleResult isaacsimExampleCopy(const void* source, void* destination, size_t size);
