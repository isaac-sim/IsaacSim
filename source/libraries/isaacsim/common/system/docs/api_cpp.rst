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

.. _isaacsim-common-system-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/common/system/SharedLibrary.hpp``. Link ``isaacsim::common-system``.

.. code-block:: cpp

    #include <isaacsim/common/system/SharedLibrary.hpp>
    #include <iostream>

    using isaacsim::common::system::SharedLibrary;

.. _isaacsim-common-system-api-cpp-load:

Loading a library
=================

``SharedLibrary::open()`` loads a library by file name or path, and ``SharedLibrary::openFirst()``
tries a list of candidates in order. A failed load does not throw: ``isLoaded()`` returns ``false``
and ``getError()`` holds the platform loader's message. On destruction, ``SharedLibrary`` unloads
the library unless you called ``keepLoaded()``.

.. code-block:: cpp

    SharedLibrary driver = SharedLibrary::openFirst({ "libcuda.so.1", "libcuda.so" });
    if (driver.isLoaded())
    {
        // Throws std::runtime_error if the symbol is missing; getSymbol() returns nullptr instead.
        const auto initialize = driver.getFunction<int (*)(unsigned int)>("cuInit");
    }
    else
    {
        std::cerr << driver.getError() << '\n';
    }

``LoadOptions`` selects lazy or immediate symbol binding and local or global symbol scope on Linux
and macOS. On Windows, ``SearchPolicy::eSystemDirectory`` restricts the search to the system
directory. This prevents a load of a malicious copy of a driver-installed library such as
``nvcuda.dll``.

On Windows, the ``SearchPolicy::eLibraryDirectory`` policy resolves a library at an absolute path
and its dependencies. It searches the library directory and the directories registered with
``AddDllDirectory``. It does not search ``PATH``.

``SharedLibrary::findLoaded()`` returns another reference to an already loaded library. For example,
Python can preload the library from its own package. This method never loads a library:

.. code-block:: cpp

    SharedLibrary renderer = SharedLibrary::findLoaded("libovrtx-dynamic.so");
    if (!renderer.isLoaded())
    {
        renderer = SharedLibrary::open("libovrtx-dynamic.so");
    }

.. _isaacsim-common-system-api-cpp-locate:

Locating files beside a library
===============================

``getModulePath()`` returns the path of the executable or shared library that contains an address.
To find files beside the calling library, pass the address of a function in that library. On Windows
the result is absolute. On Linux and macOS, a shared library's result is the path the loader recorded:
it is relative when the library was loaded through a relative path, and then only valid against the
working directory at load time. Resolve it before anything changes the working directory, as the
namespace-scope initializer below does. For an address in the main executable, Linux reports
``argv[0]``, which need not be a usable path. ``getSharedLibraryFileName()`` returns the
platform-specific file name for a library:

.. code-block:: cpp

    namespace
    {
    void anchor()
    {
    }

    std::filesystem::path findLibraryDirectory()
    {
        // The error_code overload reports failure through error instead of throwing while the library loads.
        std::error_code error;
        return std::filesystem::absolute(
                   isaacsim::common::system::getModulePath(reinterpret_cast<const void*>(&anchor)), error)
            .parent_path();
    }

    // Initialized during the load, so a relative loader path resolves against the directory the loader used.
    const std::filesystem::path directory = findLibraryDirectory();
    } // namespace

    const std::filesystem::path plugin =
        directory / isaacsim::common::system::getSharedLibraryFileName("my-plugin");  // libmy-plugin.so on Linux
