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

.. _isaacsim-common-exceptions-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/common/exceptions/Exceptions.hpp``. Link ``isaacsim::common-exceptions``:

.. code-block:: cpp

    #include <isaacsim/common/exceptions/Exceptions.hpp>

    using isaacsim::common::exceptions::PrimPathError;
    using isaacsim::common::exceptions::IsaacSimException;

    void validatePrimPath(const std::string& primPath)
    {
        if (!isValid(primPath))
        {
            throw PrimPathError(primPath);
        }
    }

Catch the base class to handle every Isaac Sim exception:

.. code-block:: cpp

    try
    {
        validatePrimPath("/World/does_not_exist");
    }
    catch (const IsaacSimException& error)
    {
        // Handles PrimPathError, PrimPathStringError, AttributeNameError, ValueTypeError, and any future Isaac Sim
        // exception.
    }

``IsaacSimException`` derives from ``std::exception``, so ``catch (const std::exception&)`` also
works. Each subclass exposes accessors for the structured data used to build its ``what()`` message:

.. code-block:: cpp

    using isaacsim::common::exceptions::ValueTypeError;

    try
    {
        throw ValueTypeError("scale", "float", "str");
    }
    catch (const ValueTypeError& error)
    {
        // error.getAttributeName() == "scale"
        // error.getExpectedType() == "float"
        // error.getActualType() == "str"
    }

``isaacsim::common::interfaces::StatusError``, declared in
``isaacsim/common/interfaces/StatusError.hpp``, derives from ``IsaacSimException`` and carries a
failed ``Status``. Code that returns ``Result`` values throws it at a boundary that reports
failures as exceptions. The exception keeps the status code and details:

.. code-block:: cpp

    #include <isaacsim/common/interfaces/StatusError.hpp>

    using isaacsim::common::interfaces::StatusError;

    if (!result.hasValue())
    {
        throw StatusError(result.getError());
    }

``CudaRuntimeError`` is a native-only exception. ``getCallerName()`` identifies the failed
operation and ``getErrorCode()`` returns its optional CUDA runtime or driver code. A missing
code represents failures such as unavailable CUDA support. Its message includes the supplied
error description and the code when present.

The declarations and Doxygen comments in ``Exceptions.hpp`` are the authoritative C++ reference.
