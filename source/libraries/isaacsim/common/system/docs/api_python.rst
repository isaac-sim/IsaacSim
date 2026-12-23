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

.. _isaacsim-common-system-api-python:

==============================
Python guide and API reference
==============================

.. currentmodule:: isaacsim.common.system

If a native module links a library that another Python package ships, load that library before you
import the module. Use :func:`find_package_directory` to find the package without an import.
Use :func:`get_shared_library_file_name` to get the library name for the current platform.
On Windows, first register the library's dependency directories with :func:`add_dll_directories`.
Then use :func:`load_shared_library` to load the library with global symbols.
Directories and libraries stay registered and loaded for the rest of the process.

.. literalinclude:: snippets/load_library.py
   :language: python
   :start-after: # [start-load]
   :end-before: # [end-load]

.. autosummary::

    add_dll_directories
    find_package_directory
    get_shared_library_file_name
    load_shared_library
    output_directory

.. autofunction:: add_dll_directories
.. autofunction:: find_package_directory
.. autofunction:: get_shared_library_file_name
.. autofunction:: load_shared_library
.. autofunction:: output_directory
