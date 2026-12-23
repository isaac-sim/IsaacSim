# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Load native libraries that Python packages ship, before importing bindings that link them.

>>> from isaacsim.common.system import (
...     add_dll_directories,
...     find_package_directory,
...     get_shared_library_file_name,
...     load_shared_library,
... )

>>> runtime = find_package_directory("ovstage") / "bin"
>>> # Windows finds the libraries that ovstage links in these directories; elsewhere this does nothing.
>>> _ = add_dll_directories([runtime, runtime / "plugins", runtime / "plugins" / "libfabric"])
>>> load_shared_library(runtime / get_shared_library_file_name("ovstage"))  # doctest: +NO_CHECK
"""

from .output import output_directory
from .shared_library import (
    add_dll_directories,
    find_package_directory,
    get_shared_library_file_name,
    load_shared_library,
)

__all__ = [
    "add_dll_directories",
    "find_package_directory",
    "get_shared_library_file_name",
    "load_shared_library",
    "output_directory",
]
