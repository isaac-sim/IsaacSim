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

include_guard(GLOBAL)

# Find the ovsensors package the sensors distributions build against.
set(ISAACSIM_OVSENSORS_ROOT "" CACHE PATH
    "Root of an ovsensors package (the directory holding lib/cmake/ovsensors). Empty looks for the ovsensors Python\
 package and the runtime dependency directories. Its OVX/DLPack/OVRTX header closure can be supplied with\
 OVSENSORS_OVX_INCLUDE_DIR.")

# The root of the ovsensors package that isaacsim_find_ovsensors found, whose lib/cmake/ovsensors is ovsensors_DIR.
function(_isaacsim_ovsensors_package_dir out_var)
    get_filename_component(_package_dir "${ovsensors_DIR}/../../.." ABSOLUTE)
    set(${out_var} "${_package_dir}" PARENT_SCOPE)
endfunction()

# Prepend the ovsensors runtime directory (the package's bin/) to the PATH of the test ``test_name`` on Windows, where
# the ovsensors DLLs are found through PATH. Elsewhere the modules' RPATH finds them, and this does nothing.
function(isaacsim_ovsensors_test_runtime_path test_name)
    if(WIN32)
        _isaacsim_ovsensors_package_dir(_package_dir)
        file(TO_NATIVE_PATH "${_package_dir}/bin" _runtime_directory)
        set_property(TEST ${test_name} APPEND PROPERTY
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${_runtime_directory}")
    endif()
endfunction()

# Find ovsensors for ``group_name``, or skip the calling directory when the package is incomplete. A macro, so that the
# return() leaves the group's CMakeLists.txt and the imported targets are visible there. Sets
# ISAACSIM_OVSENSORS_PACKAGE_DIR to the package's root, which holds its bin/ and lib/ directories.
macro(isaacsim_find_ovsensors group_name)
    set(_ovsensors_group "${group_name}")
    set(_ovsensors_hints)
    if(ISAACSIM_OVSENSORS_ROOT)
        list(APPEND _ovsensors_hints "${ISAACSIM_OVSENSORS_ROOT}/lib/cmake/ovsensors")
    elseif(DEFINED ENV{ISAACSIM_OVSENSORS_ROOT})
        list(APPEND _ovsensors_hints "$ENV{ISAACSIM_OVSENSORS_ROOT}/lib/cmake/ovsensors")
    endif()
    if(Python_EXECUTABLE)
        execute_process(
            COMMAND "${Python_EXECUTABLE}" -c
                "import importlib.util, pathlib; \
print(pathlib.Path(importlib.util.find_spec('ovsensors').origin).parent)"
            OUTPUT_VARIABLE _ovsensors_python_root OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
        if(_ovsensors_python_root)
            list(APPEND _ovsensors_hints "${_ovsensors_python_root}/lib/cmake/ovsensors")
        endif()
    endif()
    list(APPEND _ovsensors_hints
        "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}/ovsensors/lib/cmake/ovsensors"
        "${ISAACSIM_PYTHON_RUNTIME_DEPS_DIR}/ovsensors/lib/cmake/ovsensors")

    # The headers component only reports found when the whole OVX/DLPack/OVRTX header closure resolves, so a partial
    # package never reaches the compile step. Every module of the sensors groups needs ovsensors, so a group is skipped
    # as a whole.
    find_package(ovsensors CONFIG QUIET COMPONENTS headers PATHS ${_ovsensors_hints} NO_DEFAULT_PATH)
    if(NOT (ovsensors_FOUND AND TARGET ovsensors::ovsensors_headers))
        message(STATUS
            "Skipping ${_ovsensors_group}; set ISAACSIM_OVSENSORS_ROOT to a complete ovsensors package and, "
            "when needed, OVSENSORS_OVX_INCLUDE_DIR to its OVX header directory")
        return()
    endif()
    _isaacsim_ovsensors_package_dir(ISAACSIM_OVSENSORS_PACKAGE_DIR)
endmacro()
