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
    NAME isaacsim_transport_grpc
    MODULES isaacsim.transport.grpc
)
foreach(dependency IN ITEMS common protocol_ovsim)
    isaacsim_add_group_dependency(GROUP isaacsim_transport_grpc DEPENDS_ON isaacsim_${dependency})
endforeach()

if(WIN32)
    set(_grpc_dependency_root "${ISAACSIM_PUBLIC_DEPS_ROOT}/Library")
else()
    set(_grpc_dependency_root "${ISAACSIM_PUBLIC_DEPS_ROOT}")
endif()

# gRPC's package config discovers these through CMake find modules. Point the modules at the same locked prefix as
# gRPC so the linked and shipped runtimes cannot come from different installations. It finds the Protobuf package that
# isaacsim.protocol.ovsim already found.
set(OPENSSL_ROOT_DIR "${_grpc_dependency_root}")
ovsim_find_zlib("${_grpc_dependency_root}")
find_package(OpenSSL REQUIRED)
find_package(gRPC CONFIG REQUIRED
    PATHS "${_grpc_dependency_root}/lib/cmake/grpc"
    NO_DEFAULT_PATH)

# Generate only the gRPC service stubs of the OV Sim protocol files: isaacsim.protocol.ovsim compiles their messages,
# which must be registered by exactly one shared library.
get_target_property(_proto_source_dir isaacsim-protocol-ovsim ISAACSIM_OVSIM_PROTO_ROOT)
get_target_property(_proto_relative_sources isaacsim-protocol-ovsim ISAACSIM_OVSIM_PROTO_SOURCES)
get_target_property(_protoc isaacsim-protocol-ovsim ISAACSIM_OVSIM_PROTOC)
set(_proto_generated_dir "${CMAKE_CURRENT_BINARY_DIR}/generated-grpc")
set(_proto_sources)
set(_generated_sources)
set(_generated_headers)
foreach(_proto_relative_source IN LISTS _proto_relative_sources)
    list(APPEND _proto_sources "${_proto_source_dir}/${_proto_relative_source}")
    string(REGEX REPLACE "\\.proto$" "" _proto_name "${_proto_relative_source}")
    list(APPEND _generated_sources "${_proto_generated_dir}/${_proto_name}.grpc.pb.cc")
    list(APPEND _generated_headers "${_proto_generated_dir}/${_proto_name}.grpc.pb.h")
endforeach()

if(LINUX)
    # Conda's release-built Abseil shared library omits the debug-only absl::Mutex::Dtor symbol. Keep the generated
    # gRPC translation units on their dependency's release-compatible header path in Debug builds.
    set_source_files_properties(${_generated_sources} PROPERTIES
        COMPILE_DEFINITIONS "$<$<CONFIG:Debug>:NDEBUG>"
    )
endif()

# Generate the stubs while configuring, as isaacsim.protocol.ovsim generates the messages, so a configured tree has
# their headers. Unchanged outputs keep their timestamps, so a reconfigure does not rebuild them.
ovsim_tool_location(gRPC::grpc_cpp_plugin _grpc_cpp_plugin)
# A rebuilt plugin, or a changed protocol file, regenerates the stubs.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_grpc_cpp_plugin}" ${_proto_sources})
ovsim_generate(
    WHAT "the OV Sim gRPC service stubs"
    PROTOC "${_protoc}"
    PROTO_ROOT "${_proto_source_dir}"
    PROTOS ${_proto_sources}
    OUTPUT_DIR "${_proto_generated_dir}"
    OUT_OPTION "--grpc_out="
    OPTIONS "--plugin=protoc-gen-grpc=${_grpc_cpp_plugin}"
    OUTPUTS ${_generated_sources} ${_generated_headers}
)

isaacsim_add_module(
    NAME isaacsim.transport.grpc
    EXPORT_HEADER isaacsim/transport/grpc/Export.h
    EXPORT_MACRO ISAACSIM_TRANSPORT_GRPC_API
    PUBLIC_CPP_HEADERS
        isaacsim/transport/grpc/GrpcConnection.hpp
        isaacsim/transport/grpc/GrpcListener.hpp
    SOURCES
        ${_generated_sources}
        src/GrpcCall.cpp
        src/GrpcConnection.cpp
        src/GrpcListener.cpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
        isaacsim::protocol-ovsim
    PRIVATE_DEPENDENCIES
        gRPC::grpc++
        protobuf::libprotobuf
)

# The service stubs and the gRPC calls expose gRPC types, so only modules and tests built in this tree use them. The
# installed SDK declares the connection and the listener, which name no gRPC type.
target_include_directories(isaacsim-transport-grpc
    PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/private"
    INTERFACE "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/private>"
)
target_include_directories(isaacsim-transport-grpc SYSTEM PUBLIC
    "$<BUILD_INTERFACE:${_proto_generated_dir}>"
)
target_link_libraries(isaacsim-transport-grpc INTERFACE
    "$<BUILD_INTERFACE:gRPC::grpc++>"
)
# Keep the stubs visible, so tests built in this tree can call and serve them directly.
set_target_properties(isaacsim-transport-grpc PROPERTIES
    CXX_VISIBILITY_PRESET default
    VISIBILITY_INLINES_HIDDEN NO
    WINDOWS_EXPORT_ALL_SYMBOLS YES
)

set(_grpc_runtime_roots
    gRPC::grpc++
    gRPC::grpc
    gRPC::gpr
    gRPC::address_sorting
    c-ares::cares
    re2::re2
)
if(WIN32)
    ovsim_add_runtime_target(isaacsim-transport-grpc-runtime-ssl "${_grpc_dependency_root}" "bin/libssl-3-x64.dll")
    ovsim_add_runtime_target(
        isaacsim-transport-grpc-runtime-crypto "${_grpc_dependency_root}" "bin/libcrypto-3-x64.dll")
    list(APPEND _grpc_runtime_roots
        isaacsim-transport-grpc-runtime-ssl
        isaacsim-transport-grpc-runtime-crypto
    )
elseif(LINUX)
    ovsim_add_runtime_target(isaacsim-transport-grpc-runtime-ssl "${_grpc_dependency_root}" "lib/libssl.so.3")
    ovsim_add_runtime_target(isaacsim-transport-grpc-runtime-crypto "${_grpc_dependency_root}" "lib/libcrypto.so.3")
    list(APPEND _grpc_runtime_roots
        isaacsim-transport-grpc-runtime-ssl
        isaacsim-transport-grpc-runtime-crypto
    )
endif()

# The public gRPC package is a shared-library family. Install its imported closure, except the Protobuf, Abseil and
# zlib files that isaacsim.protocol.ovsim installs, so no file is in both wheels and nothing leaks from Pixi. The
# OpenSSL libraries are also in the isaacsim_viewports closure, so both wheels install the same isaacsim/lib files;
# until one group owns them, uninstalling either wheel removes them.
isaacsim_collect_imported_runtime_targets(_grpc_runtime_targets ${_grpc_runtime_roots})
get_target_property(_protocol_runtime_targets isaacsim-protocol-ovsim ISAACSIM_OVSIM_RUNTIME_TARGETS)
list(REMOVE_ITEM _grpc_runtime_targets ${_protocol_runtime_targets})
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.transport.grpc
    TARGETS ${_grpc_runtime_targets}
)

# Notices for the redistributed gRPC runtime. The c-ares notice carries no version because its locked version differs
# between platforms. gRPC loads Abseil libraries beyond those Protobuf loads, so this wheel carries the Abseil notice
# too.
set(_grpc_runtime_notices
    abseil-cpp-20260526.0-LICENSE.txt
    c-ares-LICENSE.txt
    grpc-1.83.0-LICENSE.txt
    openssl-3.5.10-LICENSE.txt
    re2-2025.11.05-LICENSE.txt
)
foreach(_notice IN LISTS _grpc_runtime_notices)
    isaacsim_add_notice(GROUP isaacsim_transport_grpc RUNTIME PYTHON
        FILE "${ISAACSIM_LIBRARIES_DIR}/licenses/${_notice}")
endforeach()

# Windows bindings carry their own copy of the Protocol OVSim DLLs.
if(WIN32 AND ISAACSIM_ENABLE_PYTHON_BINDINGS)
    isaacsim_add_ovsim_runtime_notices(isaacsim_transport_grpc PYTHON)
endif()

isaacsim_add_nanobind(
    MODULE isaacsim.transport.grpc
    SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.protocol.ovsim
)

isaacsim_add_python_tests(
    MODULE isaacsim.transport.grpc
    REQUIRES_BINDINGS
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.transport.grpc
    SOURCES
        tests/cpp/GrpcCall.cpp
        tests/cpp/GrpcConnection.cpp
        tests/cpp/GrpcListener.cpp
)
