# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Load a shared library that another Python package ships before importing a module that links it."""

import sys

# [start-load]
from isaacsim.common.system import (
    add_dll_directories,
    find_package_directory,
    get_shared_library_file_name,
    load_shared_library,
)

runtime = find_package_directory("ovstage") / "bin"
# ovstage links libraries in these directories; Linux finds them through its RPATH instead.
add_dll_directories([runtime, runtime / "plugins", runtime / "plugins" / "libfabric"])
load_shared_library(runtime / get_shared_library_file_name("ovstage"))
# [end-load]

# The package itself was located without importing it.
assert "ovstage" not in sys.modules
library = (runtime / get_shared_library_file_name("ovstage")).resolve()
if sys.platform.startswith("linux"):
    with open("/proc/self/maps", encoding="utf-8") as maps:
        assert str(library) in maps.read(), library
else:
    assert library.is_file()
