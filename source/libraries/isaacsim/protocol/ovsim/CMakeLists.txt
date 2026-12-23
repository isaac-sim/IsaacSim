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

isaacsim_add_group(
    NAME isaacsim_protocol_ovsim
    MODULES isaacsim.protocol.ovsim
)
foreach(dependency IN ITEMS common)
    isaacsim_add_group_dependency(GROUP isaacsim_protocol_ovsim DEPENDS_ON isaacsim_${dependency})
endforeach()

if(WIN32)
    set(_protobuf_dependency_root "${ISAACSIM_PUBLIC_DEPS_ROOT}/Library")
else()
    set(_protobuf_dependency_root "${ISAACSIM_PUBLIC_DEPS_ROOT}")
endif()

# Find zlib in the locked prefix <root>. The Protobuf and gRPC package configs discover zlib through CMake's find
# module; pointing the module at the package's own prefix keeps the linked and shipped runtimes from coming from
# different installations. A macro, so the variables that pin the module stay set for those package configs.
# isaacsim.transport.grpc, configured after this directory, uses it too.
macro(ovsim_find_zlib root)
    if(NOT ${ARGC} EQUAL 1 OR "${root}" STREQUAL "")
        message(FATAL_ERROR "ovsim_find_zlib takes one argument, the non-empty dependency prefix; got '${ARGV}'")
    endif()
    set(ZLIB_ROOT "${root}")
    if(LINUX)
        # The Pixi zlib runtime has no unversioned linker symlink, so FindZLIB would otherwise fall through to the
        # system.
        set(ZLIB_INCLUDE_DIR "${root}/include")
        set(ZLIB_LIBRARY "${root}/lib/libz.so.1")
    endif()
    find_package(ZLIB REQUIRED)
endmacro()
ovsim_find_zlib("${_protobuf_dependency_root}")
# isaacsim.transport.grpc finds gRPC, whose package config finds this Protobuf package again; global targets let it
# reuse them instead of defining them a second time.
find_package(Protobuf CONFIG REQUIRED GLOBAL
    PATHS "${_protobuf_dependency_root}/lib/cmake/protobuf"
    NO_DEFAULT_PATH)

# Declare the shared library <root>/<relative_path> of a locked dependency as the imported target <target>.
# isaacsim.transport.grpc declares its runtime libraries with this function too.
function(ovsim_add_runtime_target target root relative_path)
    if(NOT ARGC EQUAL 3 OR target STREQUAL "" OR root STREQUAL "" OR relative_path STREQUAL "")
        message(FATAL_ERROR
            "ovsim_add_runtime_target takes three non-empty arguments, the target, the dependency root and the "
            "library path under it; got '${ARGV}'"
        )
    endif()
    set(location "${root}/${relative_path}")
    if(NOT EXISTS "${location}")
        message(FATAL_ERROR "The locked runtime dependency is missing: ${location}")
    endif()
    file(REAL_PATH "${location}" location)
    add_library("${target}" SHARED IMPORTED)
    set_target_properties("${target}" PROPERTIES IMPORTED_LOCATION "${location}")
    if(NOT WIN32)
        cmake_path(GET relative_path FILENAME soname)
        set_property(TARGET "${target}" PROPERTY IMPORTED_SONAME "${soname}")
    endif()
endfunction()

# The protocol files are copied unchanged from omniverse-simulation-internal (ov-sim-data-api/src/grpc) at this
# revision, which Protocol.hpp also names. Refresh the files, their digests and the revision together.
set(_proto_revision e43178dfb6d6889f4dd702deb87aaf9b3461d7f3)
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/include/isaacsim/protocol/ovsim/Protocol.hpp" _proto_revision_lines
    REGEX "g_kProtocolRevision = \"${_proto_revision}\"")
if(NOT _proto_revision_lines)
    message(FATAL_ERROR "Protocol.hpp must name the pinned protocol revision ${_proto_revision}")
endif()
set(_proto_source_dir "${CMAKE_CURRENT_SOURCE_DIR}/protos")
# world_state_termination.proto is copied unchanged from the same repository and revision
# (omniverse-state-driven-sim/protocol/worldstate-provider-interfaces/proto). It defines the typed detail of a
# deliberately retired simulation, which rides on a call status. Refresh the file and its digest together.
set(_proto_relative_sources
    nvidia/omniverse/simulation/v1/simulation.proto
    nvidia/omniverse/simulation/worldstate/v1/worldstate.proto
    isaacsim/multinode/lifecycle/v1/world_state_termination.proto)
set(_proto_digests
    0bd0f19dd1b511c38073f78e63f6e6e7e2ad2e45f826afc1aa4cbc2043dd14b6
    796bee6e34ca8f86e210c0fd73588c04fc461d2ceb47e986e843dd4e594450ec
    5409d6ee3e5ffb4e0d5121b29ca1c580bd74ed9417c6a6cfefdc62e148074182)
# Re-run these checks whenever a pinned file changes, not only on a fresh configure.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/include/isaacsim/protocol/ovsim/Protocol.hpp")
foreach(_proto_relative_source _proto_digest IN ZIP_LISTS _proto_relative_sources _proto_digests)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_proto_source_dir}/${_proto_relative_source}")
    # The digests are of the canonical LF files; a checkout may convert line endings, as Windows checkouts do.
    file(READ "${_proto_source_dir}/${_proto_relative_source}" _proto_text)
    string(REPLACE "\r\n" "\n" _proto_text "${_proto_text}")
    string(SHA256 _proto_actual_digest "${_proto_text}")
    if(NOT _proto_actual_digest STREQUAL _proto_digest)
        message(FATAL_ERROR
            "${_proto_relative_source} differs from the pinned OV Sim protocol file; copy it unchanged from its "
            "source repository and update its digest"
        )
    endif()
endforeach()

set(_proto_generated_dir "${CMAKE_CURRENT_BINARY_DIR}/generated-proto")
# On Windows, generated messages export their symbols through this module's export macro.
if(WIN32)
    set(_proto_cpp_options "dllexport_decl=ISAACSIM_PROTOCOL_OVSIM_API:")
else()
    set(_proto_cpp_options "")
endif()
set(_proto_sources)
set(_generated_sources)
set(_generated_headers)
foreach(_proto_relative_source IN LISTS _proto_relative_sources)
    list(APPEND _proto_sources "${_proto_source_dir}/${_proto_relative_source}")
    string(REGEX REPLACE "\\.proto$" "" _proto_name "${_proto_relative_source}")
    list(APPEND _generated_sources "${_proto_generated_dir}/${_proto_name}.pb.cc")
    list(APPEND _generated_headers "${_proto_generated_dir}/${_proto_name}.pb.h")
endforeach()

# Generate the message sources while configuring, so a configured tree, which C++ linting uses, has their headers.
# Editing a protocol file reconfigures, and protoc runs on every configure; unchanged outputs keep their timestamps, so
# a reconfigure does not rebuild them. Reconfigure to restore deleted outputs.
# isaacsim.transport.grpc, configured after this directory, locates the gRPC plugin with this function too.
function(ovsim_tool_location target output)
    get_target_property(_configurations "${target}" IMPORTED_CONFIGURATIONS)
    if(NOT _configurations)
        set(_configurations "")
    endif()
    # Prefer a release build, then any configuration the package imports, then an unconfigured location.
    list(REMOVE_ITEM _configurations RELEASE)
    foreach(_configuration IN ITEMS RELEASE ${_configurations})
        get_target_property(_location "${target}" "IMPORTED_LOCATION_${_configuration}")
        if(_location)
            set("${output}" "${_location}" PARENT_SCOPE)
            return()
        endif()
    endforeach()
    get_target_property(_location "${target}" IMPORTED_LOCATION)
    if(NOT _location)
        message(FATAL_ERROR "Cannot locate the ${target} executable")
    endif()
    set("${output}" "${_location}" PARENT_SCOPE)
endfunction()
ovsim_tool_location(protobuf::protoc _protoc)
# A rebuilt protoc regenerates the sources, as a changed protocol file does.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_protoc}")

# Run protoc on the protocol files while configuring: protoc writes to a staging directory, and each of OUTPUTS, a path
# under OUTPUT_DIR, is copied from it only if it changed, so unchanged outputs keep their timestamps. OUT_OPTION is the
# output option without its directory, such as `--cpp_out=`; OPTIONS are further protoc options. WHAT names the
# outputs in the error message. isaacsim.transport.grpc generates its service stubs with this function too.
function(ovsim_generate)
    cmake_parse_arguments(PARSE_ARGV 0 arg "" "WHAT;PROTOC;PROTO_ROOT;OUTPUT_DIR;OUT_OPTION" "PROTOS;OPTIONS;OUTPUTS")
    if(arg_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR "ovsim_generate got unexpected arguments: ${arg_UNPARSED_ARGUMENTS}")
    endif()
    # Check every required argument before touching the staging directory: without OUTPUTS, protoc would run and its
    # outputs would be deleted with the staging directory, leaving stale sources in place.
    foreach(required IN ITEMS WHAT PROTOC PROTO_ROOT OUTPUT_DIR OUT_OPTION PROTOS OUTPUTS)
        if("${arg_${required}}" STREQUAL "")
            message(FATAL_ERROR "ovsim_generate needs a non-empty ${required} argument")
        endif()
    endforeach()
    set(staging_dir "${arg_OUTPUT_DIR}-staging")
    file(REMOVE_RECURSE "${staging_dir}")
    file(MAKE_DIRECTORY "${staging_dir}")
    execute_process(
        COMMAND "${arg_PROTOC}"
            "--proto_path=${arg_PROTO_ROOT}"
            "--proto_path=${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}"
            "${arg_OUT_OPTION}${staging_dir}"
            ${arg_OPTIONS}
            ${arg_PROTOS}
        RESULT_VARIABLE result
        ERROR_VARIABLE error
    )
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "Generating ${arg_WHAT} failed (${result}): ${error}")
    endif()
    foreach(generated IN LISTS arg_OUTPUTS)
        file(RELATIVE_PATH relative "${arg_OUTPUT_DIR}" "${generated}")
        get_filename_component(directory "${generated}" DIRECTORY)
        file(MAKE_DIRECTORY "${directory}")
        file(COPY_FILE "${staging_dir}/${relative}" "${generated}" ONLY_IF_DIFFERENT)
    endforeach()
    file(REMOVE_RECURSE "${staging_dir}")
endfunction()
ovsim_generate(
    WHAT "the OV Sim protocol messages"
    PROTOC "${_protoc}"
    PROTO_ROOT "${_proto_source_dir}"
    PROTOS ${_proto_sources}
    OUTPUT_DIR "${_proto_generated_dir}"
    OUT_OPTION "--cpp_out=${_proto_cpp_options}"
    OUTPUTS ${_generated_sources} ${_generated_headers}
)

isaacsim_add_module(
    NAME isaacsim.protocol.ovsim
    EXPORT_HEADER isaacsim/protocol/ovsim/Export.h
    EXPORT_MACRO ISAACSIM_PROTOCOL_OVSIM_API
    PUBLIC_CPP_HEADERS
        isaacsim/protocol/ovsim/Call.hpp
        isaacsim/protocol/ovsim/IWorldStateConnection.hpp
        isaacsim/protocol/ovsim/IWorldStateListener.hpp
        isaacsim/protocol/ovsim/Messages.hpp
        isaacsim/protocol/ovsim/Protocol.hpp
    SOURCES
        ${_generated_sources}
        src/Columns.cpp
        src/Interfaces.cpp
        src/Status.cpp
        src/ValueCodec.cpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
    PRIVATE_DEPENDENCIES
        protobuf::libprotobuf
        utf8_range::utf8_validity
)

# The generated messages, value codec and status helpers expose protobuf types, so only modules built in this tree use
# them. The installed SDK declares the protocol identity and the call, connection and listener interfaces, which name
# the generated messages only by forward declaration.
target_include_directories(isaacsim-protocol-ovsim
    PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/private"
    INTERFACE "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/private>"
)
target_include_directories(isaacsim-protocol-ovsim SYSTEM PUBLIC
    "$<BUILD_INTERFACE:${_proto_generated_dir}>"
)
target_link_libraries(isaacsim-protocol-ovsim INTERFACE
    "$<BUILD_INTERFACE:protobuf::libprotobuf>"
)
# isaacsim.transport.grpc generates the gRPC service stubs of these protocol files with this protoc.
set_target_properties(isaacsim-protocol-ovsim PROPERTIES
    ISAACSIM_OVSIM_PROTO_ROOT "${_proto_source_dir}"
    ISAACSIM_OVSIM_PROTO_SOURCES "${_proto_relative_sources}"
    ISAACSIM_OVSIM_PROTOC "${_protoc}"
)

# The generated protobuf classes are the ABI shared by the client, server and transport libraries, so their symbols
# must remain visible from this shared library, the only one that compiles their descriptors.
set_target_properties(isaacsim-protocol-ovsim PROPERTIES
    CXX_VISIBILITY_PRESET default
    VISIBILITY_INLINES_HIDDEN NO
    WINDOWS_EXPORT_ALL_SYMBOLS YES
)
if(WIN32)
    # Protobuf's generator can decorate messages with this module's export macro, but cannot emit the include for it.
    target_compile_options(isaacsim-protocol-ovsim
        PRIVATE "/FIisaacsim/protocol/ovsim/Export.h"
        INTERFACE "$<BUILD_INTERFACE:/FIisaacsim/protocol/ovsim/Export.h>"
    )
endif()

set(_protobuf_runtime_roots
    protobuf::libprotobuf
    utf8_range::utf8_validity
    utf8_range::utf8_range
)
# Protobuf loads zlib, which FindZLIB does not declare as a shared-library target.
if(WIN32)
    ovsim_add_runtime_target(isaacsim-protocol-ovsim-runtime-zlib "${_protobuf_dependency_root}" "bin/zlib.dll")
    list(APPEND _protobuf_runtime_roots isaacsim-protocol-ovsim-runtime-zlib)
elseif(LINUX)
    ovsim_add_runtime_target(isaacsim-protocol-ovsim-runtime-zlib "${_protobuf_dependency_root}" "lib/libz.so.1")
    list(APPEND _protobuf_runtime_roots isaacsim-protocol-ovsim-runtime-zlib)
endif()

# Protobuf is a shared-library family. Install the complete imported closure so Abseil does not leak from Pixi; the
# gRPC transport installs the rest of its own closure. zlib is also in the isaacsim_viewports closure, so both wheels
# install the same isaacsim/lib file; until one group owns it, uninstalling either wheel removes it.
isaacsim_collect_imported_runtime_targets(_protobuf_runtime_targets ${_protobuf_runtime_roots})
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.protocol.ovsim
    TARGETS ${_protobuf_runtime_targets}
)
# isaacsim.transport.grpc leaves these runtime files to this library.
set_target_properties(isaacsim-protocol-ovsim PROPERTIES
    ISAACSIM_OVSIM_RUNTIME_TARGETS "${_protobuf_runtime_targets}"
)

# utf8_range ships inside the Protobuf package under its own license and without a version.
function(isaacsim_add_ovsim_runtime_notices group)
    foreach(notice IN ITEMS
        abseil-cpp-20260526.0-LICENSE.txt
        libzlib-1.4-LICENSE.txt
        protobuf-7.35.1-LICENSE.txt
        utf8_range-LICENSE.txt
    )
        isaacsim_add_notice(
            GROUP "${group}"
            ${ARGN}
            FILE "${ISAACSIM_LIBRARIES_DIR}/licenses/${notice}"
        )
    endforeach()
endfunction()

isaacsim_add_ovsim_runtime_notices(isaacsim_protocol_ovsim RUNTIME PYTHON)

isaacsim_add_nanobind(
    MODULE isaacsim.protocol.ovsim
    SOURCES bindings/python/Bindings.cpp
)

isaacsim_add_python_tests(
    MODULE isaacsim.protocol.ovsim
    REQUIRES_BINDINGS
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.protocol.ovsim
    SOURCES
        tests/cpp/Columns.cpp
        tests/cpp/Status.cpp
        tests/cpp/ValueCodec.cpp
)
