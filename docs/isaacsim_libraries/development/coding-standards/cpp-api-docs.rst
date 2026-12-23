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

.. _isaacsim-libraries-coding-standards-cpp-api-docs:

=====================
C++ API documentation
=====================

Use this Doxygen style to document C++ code. For the other C++ rules, see
:ref:`isaacsim-libraries-coding-standards-cpp`.

.. _isaacsim-libraries-coding-standards-cpp-api-docs-practices:

Best practices
==============

Use these practices for every Doxygen comment.

1. Use complete sentences that end with periods.
2. Write short, descriptive text in ``@brief`` tags.
3. Give detailed explanations in ``@details`` when necessary. Describe the behavior and the
   contract. Do not describe implementation steps or history. See
   :ref:`isaacsim-libraries-coding-standards-cpp-api-docs-content`.
4. Document all parameters, even if their purpose seems obvious.
5. Document exceptions only when the API can throw them.
6. Include units for numerical parameters and return values where applicable.
7. Use ``@note`` for important additional information.
8. Use ``@warning`` for possible problems or dangerous use.
9. Keep documentation up to date with code changes.
10. Use consistent terminology throughout the documentation.

.. _isaacsim-libraries-coding-standards-cpp-api-docs-content:

Documentation content
=====================

A Doxygen comment describes the contract. It does not describe the implementation or its history.

1. **Intent and scope only.** Describe what the code does, its inputs and outputs, and the
   necessary information for callers. Include side effects, thrown exceptions, and edge cases that
   callers must know to use the code correctly.
2. **No internal implementation details.** Describe the internal implementation in inline comments
   in the body. Do not put this information in the Doxygen comment. Include behavior that the
   caller can observe and that affects the caller, for example "blocks until rendering completes"
   or "synchronizes the GPU".
3. **No history or rationale.** Never write "was previously", "refactored", "now uses", "instead
   of X", performance comparisons, or contrasts with alternatives. Use ``@deprecated`` and
   ``@since`` for version and deprecation information. Put everything else in the commit or merge
   request.
4. **Plain language.** Remove internal jargon. Write as if the code has always had this behavior.
   Describe the current behavior, not the change that produced it.

.. _isaacsim-libraries-coding-standards-cpp-api-docs-verify:

Verification against the code
=============================

A Doxygen comment that disagrees with the code is worse than no comment. No tool checks the facts,
so check each claim against the implementation and its callees when you write or change a comment.

1. **Thrown types.** Write ``@throws`` for each exception that reaches the caller, with the type
   that is actually thrown. A project exception such as ``PrimPathError`` is not a
   ``std::invalid_argument`` unless it derives from it. A ``catch`` clause for the documented type
   must catch the exception. If a function throws only when a flag such as ``throwIfInvalid`` is
   set, document the exceptions and name the flag.
2. **Return values.** Describe every return path, including each status or error code that the
   function can return. Do not document a failure value that the code never returns, for example a
   flag that is always ``true`` because failures throw. Give array shapes as the code produces them.
3. **Lifetime and ownership.** A promise such as "valid until the object is destroyed" must hold
   for every method of the object. If ``close()`` or a reload invalidates a pointer, say so.
4. **Blocking and side effects.** Say when a function blocks the calling thread, synchronizes the
   GPU, or changes state that the caller can see, for example a getter that applies a schema.
5. **Implementations.** An override or a backend that differs from its interface documents the
   difference. If the function is a stub, throws, or returns a "not supported" result, say so. Do
   not copy the interface comment.
6. **Bindings.** When a header comment and a Python binding docstring describe the same API, update
   both in the same change and keep them consistent. Overloads and deleted functions get their own
   comments; do not leave the comment of a neighboring function on them.
7. **References.** Name only types, functions, files, and settings that exist. Do not cite plans,
   design notes, review findings, or tickets.
8. **Changes.** When you change a signature, a return value, a thrown type, or a behavior, search
   for comments that describe it, including class comments and Python binding docstrings. Update
   them in the same change.

.. _isaacsim-libraries-coding-standards-cpp-api-docs-preservation:

Code preservation
=================

When you add documentation to existing code, change only the comments.

1. Do not change any code style.
2. Never modify or refactor the code.
3. Never add code.
4. Never remove existing code.
5. Do not fix code issues.
6. Describe the code as it is, not as it could or should be.
7. Keep all existing code structure, formatting, and logic unchanged.
8. Add only descriptive comments and documentation.

.. _isaacsim-libraries-coding-standards-cpp-api-docs-formatting:

Formatting
==========

Use these rules to format Doxygen comments.

1. Use proper grammar and punctuation.
2. Align the asterisks in multi-line comments.
3. Use empty lines to separate logical sections in detailed descriptions.
4. Keep the indentation consistent.
5. Break long lines at 120 characters.
6. Use Markdown formatting in detailed descriptions when it helps.

.. _isaacsim-libraries-coding-standards-cpp-api-docs-tags:

Special tags
============

Use these Doxygen tags.

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Tag
     - Purpose
   * - ``@brief``
     - Short description
   * - ``@details``
     - Detailed description
   * - ``@param``
     - Parameter description
   * - ``@tparam``
     - Template parameter description
   * - ``@return``
     - Return value description
   * - ``@throws``
     - Exception description
   * - ``@pre``
     - Precondition
   * - ``@post``
     - Postcondition
   * - ``@note``
     - Additional notes
   * - ``@warning``
     - Warnings
   * - ``@see``
     - References to other elements
   * - ``@since``
     - Version information
   * - ``@deprecated``
     - Deprecation notice

.. _isaacsim-libraries-coding-standards-cpp-api-docs-classes:

Class documentation
===================

Document a class with a complete header:

.. code-block:: cpp

   /**
    * @class ClassName
    * @brief Brief description of the class
    * @details
    * Detailed description of the class, its purpose, and any important notes.
    * Multiple paragraphs are allowed.
    *
    * @note Important notes about the class
    * @warning Any warnings about class usage
    */

.. _isaacsim-libraries-coding-standards-cpp-api-docs-functions:

Function documentation
======================

Document a function with its parameters, return values, and exceptions:

.. code-block:: cpp

   /**
    * @brief Brief description of what the function does
    * @details
    * Detailed description of the function's behavior
    *
    * @param[in] paramName Description of input parameter
    * @param[out] paramName Description of output parameter
    * @param[in,out] paramName Description of parameter that's both input and output
    *
    * @return Description of return value
    *
    * @throws ExceptionType Description of when/why exception is thrown
    *
    * @pre Preconditions that must be met
    * @post Postconditions that are guaranteed
    *
    * @note Any additional notes
    * @warning Any warnings about function usage
    */

.. _isaacsim-libraries-coding-standards-cpp-api-docs-members:

Member variable documentation
=============================

Use a short description to document a member variable:

.. code-block:: cpp

   /**
    * @brief Brief description of the member variable
    * @details Detailed description if necessary
    */

.. _isaacsim-libraries-coding-standards-cpp-api-docs-enums:

Enum documentation
==================

Document an enum with descriptions for both the enum and its values:

.. code-block:: cpp

   /**
    * @brief Brief description of the enum
    * @details Detailed description of the enum's purpose
    */
   enum class EnumName
   {
       /**
        * @brief Description of first enum value
        */
       eValueOne,

       /**
        * @brief Description of second enum value
        */
       eValueTwo
   };

.. _isaacsim-libraries-coding-standards-cpp-api-docs-templates:

Template parameter documentation
================================

Document template parameters:

.. code-block:: cpp

   /**
    * @brief Brief description of the template class/function
    *
    * @tparam T Description of template parameter T
    * @tparam N Description of template parameter N
    */

.. _isaacsim-libraries-coding-standards-cpp-api-docs-groups:

Groups and modules
==================

Use groups to organize related elements:

.. code-block:: cpp

   /**
    * @defgroup group_name Group Title
    * @{
    */

   // ... documented elements ...

   /**
    * @}
    */
