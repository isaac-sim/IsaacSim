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


cmake_minimum_required(VERSION 3.26...4.3)

foreach(required_argument DESTINATION IMPORT_NAME IMPORTS)
    if(NOT DEFINED ${required_argument} OR "${${required_argument}}" STREQUAL "")
        message(FATAL_ERROR "CleanPythonPackage requires ${required_argument}")
    endif()
endforeach()

# Keep only immediate directories that contain separately registered child packages.
set(child_directories)
string(LENGTH "${IMPORT_NAME}." prefix_length)
foreach(registered_import IN LISTS IMPORTS)
    string(FIND "${registered_import}" "${IMPORT_NAME}." prefix_position)
    if(prefix_position EQUAL 0)
        string(SUBSTRING "${registered_import}" ${prefix_length} -1 suffix)
        string(REPLACE "." ";" suffix_parts "${suffix}")
        list(GET suffix_parts 0 child_directory)
        list(APPEND child_directories "${child_directory}")
    endif()
endforeach()
file(GLOB staged_entries RELATIVE "${DESTINATION}" "${DESTINATION}/*")
foreach(entry IN LISTS staged_entries)
    if(NOT entry IN_LIST child_directories)
        file(REMOVE_RECURSE "${DESTINATION}/${entry}")
    endif()
endforeach()
