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
    NAME isaacsim_physics_engines_physx
    MODULES isaacsim.physics_engines.physx
)
foreach(dependency IN ITEMS common physics usd physics_engines)
    isaacsim_add_group_dependency(GROUP isaacsim_physics_engines_physx DEPENDS_ON isaacsim_${dependency})
endforeach()

# ovphysx simulation backend module.
#
# Wraps the ovphysx C++ SDK behind isaacsim.physics.manager. Native SDK artifacts
# use the USD distribution's shared OVStage runtime; Python wheels use the matching ovphysx and ovstage wheels
# as their single runtime owners instead of copying those payloads into Isaac Sim.
# ovstage comes either from the SDK (older packages bundled it) or from an app-supplied
# ovstage wheel, selected with ISAACSIM_OVSTAGE_ROOT.

set(ISAACSIM_OVPHYSX_ROOT "" CACHE PATH
    "ovphysx SDK root. Empty uses the Pixi-locked SDK archive.")
set(ISAACSIM_OVSTAGE_ROOT "" CACHE PATH
    "Root of an app-supplied ovstage package (the `ovstage` directory of an\
 installed ovstage wheel). Empty uses the ovstage bundled in the ovphysx SDK, or\
 the Pixi-locked ovstage wheel when the SDK ships none.")

set(_ovphysx_dep "${ISAACSIM_PUBLIC_DEPS_ROOT}/ovphysx")

if(ISAACSIM_OVPHYSX_ROOT)
    set(_ovphysx_dep "${ISAACSIM_OVPHYSX_ROOT}")
elseif(DEFINED ENV{ISAACSIM_OVPHYSX_ROOT})
    set(_ovphysx_dep "$ENV{ISAACSIM_OVPHYSX_ROOT}")
endif()

set(_ovstage_root "${ISAACSIM_OVSTAGE_ROOT}")
if(NOT _ovstage_root AND DEFINED ENV{ISAACSIM_OVSTAGE_ROOT})
    set(_ovstage_root "$ENV{ISAACSIM_OVSTAGE_ROOT}")
endif()
# An SDK that no longer bundles OVStage falls back to the one the repository already
# fetches as a Pixi-locked wheel, which isaacsim.usd.ovstage also builds
# against -- so both reach the same library rather than two copies in one process.
if(WIN32)
    set(_sdk_ovstage_library "${_ovphysx_dep}/bin/ovstage.dll")
else()
    set(_sdk_ovstage_library "${_ovphysx_dep}/lib/libovstage.so")
endif()
if(NOT _ovstage_root AND NOT EXISTS "${_sdk_ovstage_library}")
    set(_ovstage_root "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}/ovstage")
endif()

# Both roots are supplied by the caller, so on Windows they can arrive in native
# form. A backslash path reaches install(DIRECTORY) verbatim and is re-parsed as
# CMake code in the generated cmake_install.cmake, where "C:\Users\..." fails with
# "Invalid character escape '\U'". Only -D of a PATH cache entry gets normalized
# for free; the environment fallbacks above do not.
file(TO_CMAKE_PATH "${_ovphysx_dep}" _ovphysx_dep)
if(_ovstage_root)
    file(TO_CMAKE_PATH "${_ovstage_root}" _ovstage_root)
endif()

# isaacsim.usd.ovstage has already imported ovstage::ovstage and its implementation library, and set ovstage_DIR, so
# the find_dependency(ovstage) in ovphysxConfig.cmake reaches the same package. SDKs that still bundle ovstage export
# ovphysx::ovstage themselves; newer ones export an alias to ovstage::ovstage, so the same target name works either way.
if(_ovstage_root)
    set(_ovstage_target ovstage::ovstage)
    # libovstage/ovstage.dll must keep its bin/ siblings: it RUNPATHs $ORIGIN/plugins,
    # and ovstage_create_instance loads omni.fabric.plugin from that same tree.
    set(_ovstage_runtime_dir "${_ovstage_root}/bin")
    # On Linux an SDK that bundled ovstage kept the library and its plugin tree under
    # lib/; an app-supplied package keeps both together in its own bin/.
    set(_ovstage_plugins_dir "${_ovstage_root}/bin/plugins")
    # libovphysx.so RPATHs $ORIGIN for its libovstage.so sibling, which an app-supplied
    # package no longer is; stubgen has to be able to find it at import time.
    set(ISAACSIM_BINDING_EXTRA_LIBRARY_PATH "${_ovstage_root}/bin")
else()
    set(_ovstage_target ovphysx::ovstage)
    set(_ovstage_runtime_dir "${_ovphysx_dep}/bin")
    set(_ovstage_plugins_dir "${_ovphysx_dep}/lib/plugins")
endif()

if(NOT TARGET ovphysx::ovphysx)
    find_package(ovphysx REQUIRED
        PATHS "${_ovphysx_dep}/lib/cmake/ovphysx"
        NO_DEFAULT_PATH)
endif()

# The SDK's imported target adds absolute SDK directories to every consumer's
# RUNPATH. Installed Isaac Sim libraries carry the required runtime beside
# themselves, so retain other interface options but remove those build-local paths.
if(LINUX)
    get_target_property(_ovphysx_interface_link_options
        ovphysx::ovphysx INTERFACE_LINK_OPTIONS)
    if(_ovphysx_interface_link_options)
        list(FILTER _ovphysx_interface_link_options EXCLUDE REGEX "^-Wl,-rpath,")
        set_property(TARGET ovphysx::ovphysx PROPERTY
            INTERFACE_LINK_OPTIONS "${_ovphysx_interface_link_options}")
    endif()
endif()

set(_ovphysx_private_dependencies
    isaacsim::common-array
    isaacsim::common-cuda
    isaacsim::common-interfaces
    isaacsim::common-logging
    isaacsim::common-ovstage
    isaacsim::common-system
    isaacsim::physics-manager
    isaacsim::physics_engines-runtime
    isaacsim::usd-ovstage
    ovphysx::ovphysx
    ${_ovstage_target})
set(_ovphysx_runtime_dependencies ovphysx::ovphysx)
set(_ovphysx_ovstage_owner_arguments)
if(_ovstage_root)
    # USD registered this same imported target first. Refuse a conflicting
    # implementation root rather than silently sharing incompatible plugins.
    get_target_property(_shared_ovstage_library ovstage::ovstage IMPORTED_LOCATION)
    get_filename_component(_shared_ovstage_directory "${_shared_ovstage_library}" DIRECTORY)
    file(REAL_PATH "${_shared_ovstage_directory}" _shared_ovstage_directory)
    file(REAL_PATH "${_ovstage_runtime_dir}" _selected_ovstage_directory)
    if(NOT _shared_ovstage_directory STREQUAL _selected_ovstage_directory)
        message(FATAL_ERROR "OVPhysX and USD must select the same OVStage runtime to share its native SDK payload")
    endif()
    set(_ovphysx_ovstage_owner_arguments NATIVE_OWNER isaacsim_usd)
else()
    # Preserve the isolated runtime layout for older SDKs that bundle OVStage.
    list(APPEND _ovphysx_runtime_dependencies ${_ovstage_target})
endif()
set(_ovphysx_system_includes
    "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}"
    "${_ovphysx_dep}/include"
    "${_ovphysx_dep}/include/ovphysx"
    "${_ovphysx_dep}/include/physx")

isaacsim_add_module(
    NAME isaacsim.physics_engines.physx
    EXPORT_HEADER isaacsim/physics_engines/physx/Export.h
    EXPORT_MACRO ISAACSIM_PHYSICS_ENGINES_PHYSX_API
    PUBLIC_CPP_HEADERS
        isaacsim/physics_engines/physx/Backend.hpp
    SOURCES
        src/OvPhysxPlugin.cpp
        src/OvPhysxTasks.hpp
        src/OvPhysxContactReports.cpp
        src/OvPhysxContactReports.hpp
        src/OvPhysxAdapter.cpp
        src/OvPhysxAdapter.hpp
        src/OvPhysxOutputWrites.hpp
        src/OvPhysxStageQueries.hpp
        src/tensors/OvPhysxEntityViews.cpp
        src/tensors/OvPhysxEntityViews.hpp
        src/tensors/OvPhysxSession.cpp
        src/tensors/OvPhysxSession.hpp
        src/tensors/OvPhysxEntityFactories.cpp
        src/tensors/OvPhysxEntityFactories.hpp
        src/tensors/OvPhysxEntityTypeResolver.cpp
        src/tensors/OvPhysxEntityTypeResolver.hpp
        src/tensors/OvPhysxResultHelpers.hpp
        src/tensors/OvPhysxTensorHelpers.hpp
    PRIVATE_DEPENDENCIES
        ${_ovphysx_private_dependencies}
)

if(MSVC AND CMAKE_MSVC_RUNTIME_LIBRARY STREQUAL "MultiThreadedDLL")
    # PhysX requires exactly one of _DEBUG and NDEBUG. The release CRT omits _DEBUG even in Debug builds.
    set_property(SOURCE src/OvPhysxAdapter.cpp src/tensors/OvPhysxSession.cpp
        APPEND PROPERTY COMPILE_DEFINITIONS "$<$<CONFIG:Debug>:NDEBUG>"
    )
endif()

isaacsim_add_instrumentation(MODULE isaacsim.physics_engines.physx RUNTIME_OWNER isaacsim_common)

set(_ovphysx_target isaacsim-physics_engines-physx)
if(_ovstage_root)
    isaacsim_install_runtime_dependencies(MODULE isaacsim.physics_engines.physx
        TARGETS ${_ovstage_target} isaacsim-ovstage-implementation
        NATIVE_ONLY ${_ovphysx_ovstage_owner_arguments})
    if(LINUX)
        # The prebuilt libovphysx needs libovstage indirectly. DT_RPATH lets
        # this module's relocatable $ORIGIN resolve that dependency in the
        # shared lib directory; DT_RUNPATH only applies to direct dependencies.
        target_link_options(${_ovphysx_target} PRIVATE "LINKER:--disable-new-dtags")
    endif()
endif()

# OVPhysX consumes independently packaged schemas. Keep them beside the backend in the build tree as well as in
# installed native and Python layouts, and register them before physics population initializes the shared OVStage
# schema registry.
isaacsim_add_bundled_schema_directories(isaacsim.physics_engines.physx OVSTAGE_SCHEMAS)

# Stage queries find IsaacRobotAPI on prims that physics population reads only when OVStage has the robot schema.
isaacsim_add_runtime_directory(
    MODULE isaacsim.physics_engines.physx
    SOURCE "${ISAACSIM_ROBOT_SCHEMA_DIR}"
    DESTINATION third-party-schemas/robot_schema
    WINDOWS_BESIDE_MODULE
    DEPENDS
        ${ISAACSIM_ROBOT_SCHEMA_TARGET}
        "${ISAACSIM_ROBOT_SCHEMA_DIR}/generatedSchema.usda"
        "${ISAACSIM_ROBOT_SCHEMA_DIR}/plugInfo.json"
)

# USD headers emit #warning directives (backward_warning.h); -Wno-cpp keeps them
# from tripping the module's warnings.
if(NOT WIN32)
    target_compile_options(${_ovphysx_target} PRIVATE -Wno-cpp)
endif()
target_include_directories(${_ovphysx_target} SYSTEM PRIVATE ${_ovphysx_system_includes})

# Preserve the SDK's two-root loader layout. Windows keeps linked DLLs beside the Isaac module in
# bin, with the engine plugins at ../plugins. Other platforms keep the equivalent two roots below
# lib/ovphysx because their loader paths can encode the nested location.
get_target_property(_ovphysx_group ${_ovphysx_target} ISAACSIM_GROUP_NAME)
isaacsim_get_group_component("${_ovphysx_group}" runtime _ovphysx_runtime_component)
# The native install carries the SDK; Python packages depend on the ovphysx distribution, which carries its notices.
isaacsim_add_notice(GROUP ${_ovphysx_group} RUNTIME FILE "${_ovphysx_dep}/LICENSE.txt" NAME ovphysx-LICENSE.txt)
isaacsim_add_notice(GROUP ${_ovphysx_group} RUNTIME FILE "${_ovphysx_dep}/ovphysx-LICENSES.zip")
# An SDK that bundles OVStage installs it here; otherwise isaacsim_usd owns OVStage and its notices.
if(NOT _ovphysx_ovstage_owner_arguments)
    isaacsim_add_notice(GROUP ${_ovphysx_group} RUNTIME FILE "${_ovphysx_dep}/ovstage-THIRD-PARTY-NOTICES.txt")
    isaacsim_add_bundled_omniclient_notices(GROUP ${_ovphysx_group} PLUGINS "${_ovstage_plugins_dir}")
endif()
# An ovphysx SDK may provide a config.toml beside its libraries.
# Preserve it when present without making it part of the package contract.
set(_ovphysx_config_file "")
foreach(_ovphysx_config_candidate IN ITEMS
    "${_ovphysx_dep}/bin/config.toml"
    "${_ovphysx_dep}/lib/config.toml")
    if(EXISTS "${_ovphysx_config_candidate}")
        set(_ovphysx_config_file "${_ovphysx_config_candidate}")
        break()
    endif()
endforeach()
if(WIN32)
    isaacsim_install_runtime_dependencies(MODULE isaacsim.physics_engines.physx
        TARGETS ${_ovphysx_runtime_dependencies}
        NATIVE_ONLY)
    isaacsim_add_runtime_directory(MODULE isaacsim.physics_engines.physx
        SOURCE "${_ovstage_plugins_dir}"
        DESTINATION plugins
        WINDOWS_BESIDE_MODULE
        NATIVE_ONLY ${_ovphysx_ovstage_owner_arguments})
    if(EXISTS "${_ovstage_runtime_dir}/ovstage_usd_schemas")
        isaacsim_add_runtime_directory(MODULE isaacsim.physics_engines.physx
            SOURCE "${_ovstage_runtime_dir}/ovstage_usd_schemas"
            DESTINATION ovstage_usd_schemas
            WINDOWS_BESIDE_MODULE
            NATIVE_ONLY ${_ovphysx_ovstage_owner_arguments})
    endif()
    # Keep the linked runtime DLLs beside the Isaac module so the Windows loader can resolve them
    # before application code has an opportunity to register additional search directories.
    set(_ovphysx_windows_runtime_files "${_ovphysx_dep}/bin/ovphysx_internal.dll")
    if(_ovphysx_config_file)
        list(APPEND _ovphysx_windows_runtime_files "${_ovphysx_config_file}")
    endif()
    install(FILES ${_ovphysx_windows_runtime_files}
        DESTINATION "${CMAKE_INSTALL_BINDIR}"
        COMPONENT "${_ovphysx_runtime_component}")
    install(DIRECTORY "${_ovphysx_dep}/plugins/"
        DESTINATION plugins
        COMPONENT "${_ovphysx_runtime_component}")
else()
    set_property(TARGET ${_ovphysx_target} APPEND PROPERTY
        INSTALL_RPATH "${ISAACSIM_LOADER_ORIGIN}/ovphysx/bin")
    isaacsim_install_runtime_dependencies(MODULE isaacsim.physics_engines.physx
        TARGETS ${_ovphysx_runtime_dependencies}
        DESTINATION "ovphysx/bin"
        NATIVE_ONLY)
    isaacsim_add_runtime_directory(MODULE isaacsim.physics_engines.physx
        SOURCE "${_ovstage_plugins_dir}"
        DESTINATION "ovphysx/bin/plugins"
        NATIVE_ONLY ${_ovphysx_ovstage_owner_arguments})
    # ovstage resolves its USD schema tree beside the library it was loaded from, so it
    # follows the library rather than staying in the Python package. Only an
    # app-supplied ovstage ships one; an SDK that bundled ovstage carried its schemas
    # inside the plugin tree above.
    if(EXISTS "${_ovstage_runtime_dir}/ovstage_usd_schemas")
        isaacsim_add_runtime_directory(MODULE isaacsim.physics_engines.physx
            SOURCE "${_ovstage_runtime_dir}/ovstage_usd_schemas"
            DESTINATION "ovphysx/bin/ovstage_usd_schemas"
            NATIVE_ONLY ${_ovphysx_ovstage_owner_arguments})
    endif()
    file(GLOB _ovphysx_api_libraries CONFIGURE_DEPENDS
        "${_ovphysx_dep}/lib/libovphysx.so*")
    file(GLOB _ovphysx_internal_libraries CONFIGURE_DEPENDS
        "${_ovphysx_dep}/lib/libovphysx_internal.so*")
    set(_ovphysx_install_files
        ${_ovphysx_api_libraries}
        ${_ovphysx_internal_libraries})
    if(_ovphysx_config_file)
        list(APPEND _ovphysx_install_files "${_ovphysx_config_file}")
    endif()
    install(FILES ${_ovphysx_install_files}
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/ovphysx/bin"
        COMPONENT "${_ovphysx_runtime_component}")
    install(DIRECTORY "${_ovphysx_dep}/plugins/"
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/ovphysx/plugins"
        COMPONENT "${_ovphysx_runtime_component}")
endif()

isaacsim_add_nanobind(
    MODULE isaacsim.physics_engines.physx
    SOURCES bindings/python/BindingsOvPhysxPython.cpp
)
# Stubgen imports the binding through the public package, whose import activates the
# backend and calls `isaacsim.physics_engines.runtime.setup()`, which imports the USD adapter.
# Stage both packages first so clean parallel builds can import them.
if(ISAACSIM_ENABLE_PYTHON_BINDINGS)
    add_dependencies(generate-${_ovphysx_target}-python-stub
        stage-isaacsim-physics_engines-runtime-python-package
        stage-isaacsim-usd-ovstage-python-package)
endif()
isaacsim_add_python_tests(
    MODULE isaacsim.physics_engines.physx
    REQUIRES_BINDINGS
    TEST_SUPPORT isaacsim.physics.manager
    TEST_DEPENDENCIES
        stage-isaacsim-client-prims-python
        stage-isaacsim-common-interfaces-python
        stage-isaacsim-context-local-python
        stage-isaacsim-context-physics-python
        stage-isaacsim-context-remote-python
        stage-isaacsim-context-usd-python
        stage-isaacsim-physics_engines-newton-python-package
        stage-isaacsim-server-simulation-python
        stage-isaacsim-transport-grpc-python
    RESOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../physics/manager/resources/tests"
)
set(_ovphysx_python_test tests-python-isaacsim-physics_engines-physx)
if(TEST ${_ovphysx_python_test})
    set_property(TEST ${_ovphysx_python_test} PROPERTY RESOURCE_LOCK physics_backend)
    set_property(TEST ${_ovphysx_python_test} PROPERTY COST 1000)
endif()

# C++ tests: ovphysx SDK smoke + ovstage attach + tensor-helpers. They link the
# ovphysx SDK directly (the module lib's ovphysx dep is PRIVATE, non-transitive) and
# need the SDK headers, the private tensor-helpers header, and the USD/ovstage runtime.
set(_ovphysx_test_dependencies
    isaacsim::common-logging
    isaacsim::physics-manager
    isaacsim::physics_engines-runtime
    ovphysx::ovphysx
    ${_ovstage_target})
if(NOT WIN32)
    # libov (monolithic USD, pulled in transitively) has NEEDED Python symbols;
    # link libpython so the test executable resolves them (as the umbrella did).
    list(APPEND _ovphysx_test_dependencies
        "${ISAACSIM_PUBLIC_DEPS_ROOT}/lib/libpython${ISAACSIM_PYTHON_VERSION}.so")
endif()

isaacsim_add_cpp_tests(
    MODULE isaacsim.physics_engines.physx
    SOURCES
        tests/cpp/TestOvPhysxAdapterLifetime.cpp
        tests/cpp/TestOvPhysxCheckedStep.cpp
        tests/cpp/TestOvPhysxDofBundlePatterns.cpp
        tests/cpp/TestOvPhysxEntityTypeResolver.cpp
        tests/cpp/TestOvPhysxSmoke.cpp
        tests/cpp/TestOvPhysxOvstage.cpp
        tests/cpp/TestOvPhysxParticipant.cpp
        tests/cpp/TestOvPhysxPopulation.cpp
        tests/cpp/TestOvPhysxPublication.cpp
        tests/cpp/TestOvPhysxRigidContactDevice.cpp
        tests/cpp/TestOvPhysxRemote.cpp
        tests/cpp/TestOvPhysxSubscribers.cpp
        tests/cpp/TestOvPhysxTensorHelpers.cpp
        tests/cpp/TestOvPhysxRunInput.cpp
    DEPENDENCIES
        ${_ovphysx_test_dependencies}
        ${ISAACSIM_INSTRUMENTATION_TARGET}
        isaacsim::simulation
        isaacsim::context-local
        isaacsim::context-remote
        isaacsim::server-simulation
        isaacsim::transport-grpc
        isaacsim::client-prims
        isaacsim::context-physics
        isaacsim::usd-ovstage
        Threads::Threads
    RESOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../physics/manager/resources/tests"
)
set(_ovphysx_test_target tests-isaacsim-physics_engines-physx)
if(TARGET ${_ovphysx_test_target} AND NOT WIN32)
    target_compile_options(${_ovphysx_test_target} PRIVATE -Wno-cpp)
    target_link_libraries(${_ovphysx_test_target} PRIVATE ${CMAKE_DL_LIBS})
endif()
if(TARGET ${_ovphysx_test_target})
    target_include_directories(${_ovphysx_test_target} SYSTEM PRIVATE ${_ovphysx_system_includes})
    # The entity-type resolver is internal to the module library, so its tests compile it directly.
    target_sources(${_ovphysx_test_target} PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src/tensors/OvPhysxEntityTypeResolver.cpp")
    # TestOvPhysxTensorHelpers.cpp and TestOvPhysxDofBundlePatterns.cpp include the module's private
    # OvPhysxTensorHelpers.hpp and OvPhysxDofBundlePatterns.hpp.
    target_include_directories(${_ovphysx_test_target} PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/tensors")
    set_property(TEST ${_ovphysx_test_target} PROPERTY RESOURCE_LOCK physics_backend)
endif()
# TestOvPhysxOvstage.cpp loads CartPole.usda from the manager-owned shared test resources.
# The ovstage attach test loads the monolithic USD at runtime; the SDK libs self-locate
# their own plugins via RPATH, so add only the USD + ovphysx runtime dirs to the test.
if(TARGET ${_ovphysx_test_target} AND WIN32)
    ovphysx_copy_runtime_dlls(${_ovphysx_test_target})
    add_custom_command(TARGET ${_ovphysx_test_target} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:${_ovstage_target}>"
            "$<TARGET_FILE_DIR:${_ovphysx_test_target}>"
        COMMAND ${CMAKE_COMMAND} -E remove_directory
            "$<TARGET_FILE_DIR:${_ovphysx_test_target}>/plugins"
        COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${_ovstage_runtime_dir}/plugins"
            "$<TARGET_FILE_DIR:${_ovphysx_test_target}>/plugins"
        COMMAND ${CMAKE_COMMAND} -E remove_directory
            "$<TARGET_FILE_DIR:${_ovphysx_test_target}>/../plugins"
        COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${_ovphysx_dep}/plugins"
            "$<TARGET_FILE_DIR:${_ovphysx_test_target}>/../plugins"
        COMMENT "ovphysx: stage distinct Windows ovstage and ovphysx plugin roots"
    )
    if(_ovstage_root)
        # The test links ovstage.lib, so the exe imports ovstage.dll by basename.
        # ovphysx_copy_runtime_dlls() deliberately skips ovstage.dll and an
        # app-supplied one is not in the SDK, so stage it beside the exe exactly as
        # the bindings do.
        add_custom_command(TARGET ${_ovphysx_test_target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${_ovstage_runtime_dir}/ovstage.dll"
                "$<TARGET_FILE_DIR:${_ovphysx_test_target}>"
            COMMENT "ovphysx: stage the app-supplied ovstage runtime beside the tests"
        )
    endif()
    if(EXISTS "${_ovstage_runtime_dir}/ovstage_usd_schemas")
        add_custom_command(TARGET ${_ovphysx_test_target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_directory
                "${_ovstage_runtime_dir}/ovstage_usd_schemas"
                "$<TARGET_FILE_DIR:${_ovphysx_test_target}>/ovstage_usd_schemas"
            COMMENT "ovphysx: stage the ovstage USD schema tree beside the tests"
        )
    endif()
    set_property(TEST ${_ovphysx_test_target} APPEND PROPERTY
        ENVIRONMENT_MODIFICATION
            "PATH=path_list_prepend:$<TARGET_FILE_DIR:${_ovphysx_test_target}>/plugins"
            # An app-supplied ovstage nests its runtime closure one level deeper
            # than the SDK's flat tree; omni_usd_resolver.dll imports omniclient.dll
            # from a sibling directory, so both need to be searchable.
            "PATH=path_list_prepend:$<TARGET_FILE_DIR:${_ovphysx_test_target}>/plugins/omni.client.lib"
            "PATH=path_list_prepend:$<TARGET_FILE_DIR:${_ovphysx_test_target}>/plugins/omni.usd_resolver"
            "PATH=path_list_prepend:$<TARGET_FILE_DIR:${_ovphysx_test_target}>/../plugins")
elseif(TARGET ${_ovphysx_test_target})
    set(_ovstage_rpath "")
    if(_ovstage_root)
        set(_ovstage_rpath ";${_ovstage_root}/bin")
    endif()
    set_property(TARGET ${_ovphysx_test_target} APPEND PROPERTY BUILD_RPATH
        "${_ovphysx_dep}/lib;${_ovphysx_dep}/plugins${_ovstage_rpath}")
    # libov uses DT_RUNPATH (non-transitive), so it can't see the test's rpath when it pulls
    # libpython; give ctest a global LD_LIBRARY_PATH covering the OvPhysX and Python
    # runtime directories so every transitive load resolves.
    set(_ovstage_ldpath "")
    if(_ovstage_root)
        set(_ovstage_ldpath ":${_ovstage_root}/bin")
    endif()
    set(_ovphysx_test_ld_library_path
        "${_ovphysx_dep}/lib:${_ovphysx_dep}/plugins:${ISAACSIM_PUBLIC_DEPS_ROOT}/lib${_ovstage_ldpath}")
    set_tests_properties(${_ovphysx_test_target} PROPERTIES
        ENVIRONMENT
            "LD_LIBRARY_PATH=${_ovphysx_test_ld_library_path}"
    )
endif()

# Native test hosts do not run the Python OpenUSD preload used by the binding build.
if(TARGET tests-isaacsim-physics_engines-physx AND TARGET isaacsim::usd-openusd-standalone)
    target_link_libraries(tests-isaacsim-physics_engines-physx PRIVATE isaacsim::usd-openusd-standalone)
endif()
