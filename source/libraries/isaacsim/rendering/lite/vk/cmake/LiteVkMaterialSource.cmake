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

# Embeds shader and material source text in generated C++.
# Shared source data only: no SDK, compiler, GPU or renderer dependency.
function(ovr_read_common_material_source output)
  set(_files
    "${lite_vk_source}/include/ovr/detail/material_record_layout.h"
    "${lite_vk_source}/src/shaders/texture_filter.glsl"
    "${lite_vk_source}/src/shaders/material_records.glsl")
  set(_source "")
  foreach(_file IN LISTS _files)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_file}")
    file(READ "${_file}" _contents)
    string(FIND "${_contents}" ")ovr_common\"" _terminator)
    if(NOT _terminator EQUAL -1)
      message(FATAL_ERROR "Common material source contains literal terminator: ${_file}")
    endif()
    string(APPEND _source "${_contents}\n")
  endforeach()
  set(${output} "${_source}" PARENT_SCOPE)
endfunction()

function(ovr_read_texture_filter_source output)
  set(_file "${lite_vk_source}/src/shaders/texture_filter.glsl")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_file}")
  file(READ "${_file}" _source)
  set(${output} "${_source}" PARENT_SCOPE)
endfunction()

function(ovr_read_material_arena_source output)
  set(_file "${lite_vk_source}/src/shaders/material_arena.glsl")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_file}")
  file(READ "${_file}" _source)
  string(FIND "${_source}" ")ovr_common\"" _terminator)
  if(NOT _terminator EQUAL -1)
    message(FATAL_ERROR "Material arena source contains literal terminator: ${_file}")
  endif()
  set(${output} "${_source}" PARENT_SCOPE)
endfunction()
# Text embedding for the generated sources. MSVC rejects a string literal segment longer than 16380 bytes (C2026), so
# embed text as adjacent raw literals, which the compiler concatenates. A piece ends after the last newline in its
# 8000-byte window, so lines stay whole; only a line longer than that is split at 8000 bytes, which could cut a
# multi-byte character. The whole text must stay below MSVC's 65535-byte limit for one literal (C1091).
function(ovr_raw_string_literal output delimiter text)
  string(FIND "${text}" ")${delimiter}\"" _terminator)
  if(NOT _terminator EQUAL -1)
    message(FATAL_ERROR "Embedded source contains its literal terminator )${delimiter}\"")
  endif()
  string(LENGTH "${text}" _length)
  if(_length GREATER 65000)
    message(FATAL_ERROR "Embedded source of ${_length} bytes exceeds MSVC's string literal limit; split the file")
  endif()
  if(_length EQUAL 0)
    set(${output} "R\"${delimiter}()${delimiter}\"" PARENT_SCOPE)
    return()
  endif()
  set(_literal "")
  while(_length GREATER 0)
    string(SUBSTRING "${text}" 0 8000 _piece)
    string(LENGTH "${_piece}" _piece_length)
    if(_piece_length LESS _length)
      string(FIND "${_piece}" "\n" _newline REVERSE)
      if(_newline GREATER -1)
        math(EXPR _piece_length "${_newline} + 1")
        string(SUBSTRING "${_piece}" 0 ${_piece_length} _piece)
      endif()
    endif()
    string(APPEND _literal "R\"${delimiter}(${_piece})${delimiter}\"\n")
    string(SUBSTRING "${text}" ${_piece_length} -1 text)
    math(EXPR _length "${_length} - ${_piece_length}")
  endwhile()
  set(${output} "${_literal}" PARENT_SCOPE)
endfunction()

# The text between the outer delimiters of ovr_raw_string_literal's pieces, for the source templates that wrap a
# variable in one raw literal, R"delimiter(@VARIABLE@)delimiter": the pieces between close and reopen it.
function(ovr_raw_string_body output delimiter text)
  if(text STREQUAL "")
    set(${output} "" PARENT_SCOPE)
    return()
  endif()
  ovr_raw_string_literal(_literal "${delimiter}" "${text}")
  string(LENGTH "R\"${delimiter}(" _open)
  string(LENGTH ")${delimiter}\"\n" _close)
  string(LENGTH "${_literal}" _length)
  math(EXPR _length "${_length} - ${_open} - ${_close}")
  string(SUBSTRING "${_literal}" ${_open} ${_length} _body)
  set(${output} "${_body}" PARENT_SCOPE)
endfunction()
