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

# Stop when the binary audit of an installed group did not check one of the group's own binaries. CPP_BINARIES and
# PYTHON_BINARIES name paths relative to CPP_PREFIX and PYTHON_PREFIX; AUDITED names the absolute paths the audit
# checked. Leave out PYTHON_PREFIX and PYTHON_BINARIES when the group installs no Python package.
function(_isaacsim_check_install_audit_coverage)
    set(one_value_args PACKAGE_GROUP CPP_PREFIX PYTHON_PREFIX)
    set(multi_value_args CPP_BINARIES PYTHON_BINARIES AUDITED)
    cmake_parse_arguments(ARG "" "${one_value_args}" "${multi_value_args}" ${ARGN})
    if(ARG_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR
            "_isaacsim_check_install_audit_coverage received unknown arguments: ${ARG_UNPARSED_ARGUMENTS}"
        )
    endif()
    if("${ARG_PACKAGE_GROUP}" STREQUAL "" OR "${ARG_CPP_PREFIX}" STREQUAL "")
        message(FATAL_ERROR "_isaacsim_check_install_audit_coverage requires PACKAGE_GROUP and CPP_PREFIX")
    endif()
    if(DEFINED ARG_PYTHON_BINARIES AND "${ARG_PYTHON_PREFIX}" STREQUAL "")
        message(FATAL_ERROR "_isaacsim_check_install_audit_coverage requires PYTHON_PREFIX with PYTHON_BINARIES")
    endif()
    set(group_binaries ${ARG_CPP_BINARIES})
    list(TRANSFORM group_binaries PREPEND "${ARG_CPP_PREFIX}/")
    set(group_python_binaries ${ARG_PYTHON_BINARIES})
    list(TRANSFORM group_python_binaries PREPEND "${ARG_PYTHON_PREFIX}/")
    list(APPEND group_binaries ${group_python_binaries})
    foreach(group_binary IN LISTS group_binaries)
        if(NOT group_binary IN_LIST ARG_AUDITED)
            message(FATAL_ERROR
                "The RPATH and runtime audit of ${ARG_PACKAGE_GROUP} did not check ${group_binary}, which the group "
                "builds and installs. It audits: ${ARG_AUDITED}"
            )
        endif()
    endforeach()
endfunction()
