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

.. _isaacsim-common-cuda-api-python:

==============================
Python guide and API reference
==============================

.. currentmodule:: isaacsim.common.cuda

The Python API queries the CUDA driver and finds CUDA Toolkit libraries. It does not require CUDA:
without a driver, :func:`is_available` returns ``False`` and the device queries report no devices.

.. literalinclude:: snippets/devices.py
   :language: python
   :start-after: # [start-find-device]
   :end-before: # [end-find-device]
   :dedent: 4

:func:`get_toolkit_library_candidates` adds the copies that NVIDIA Python wheels install, and the
library that the platform search finds, after the environment override:

.. literalinclude:: snippets/devices.py
   :language: python
   :start-after: # [start-toolkit-candidates]
   :end-before: # [end-toolkit-candidates]

.. autosummary::

    ToolkitLibrary
    find_device
    get_device_count
    get_toolkit_library_candidates
    is_available
    is_integrated_device

.. autoclass:: ToolkitLibrary
.. autofunction:: find_device
.. autofunction:: get_device_count
.. autofunction:: get_toolkit_library_candidates
.. autofunction:: is_available
.. autofunction:: is_integrated_device
