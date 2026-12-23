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

.. _isaacsim-common-system:
.. _isaacsim-common-system-overview:

======================
isaacsim.common.system
======================

Use ``isaacsim.common.system`` to load shared libraries at runtime, look up symbols, and
find the library that contains a given address. These operations work across platforms.

In Python, load the native libraries that installed packages provide before you import the
bindings that link to them. You can also use :func:`~isaacsim.common.system.output_directory` to
clear a dedicated directory before writing a new dataset. With ``overwrite=True``, all previous
contents except the owner marker are deleted before writing, even if the new run fails.

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
