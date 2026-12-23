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

include("${CMAKE_CURRENT_LIST_DIR}/IsaacSimPackagingFilters.cmake")

# Register a codeless USD schema package whose generated resources are owned by
# the CMake build tree. PYTHON_IMPORTS are both the source-relative package
# roots and the public import roots recorded in the package manifest.
function(isaacsim_add_usd_schema_module)
    set(one_value_args NAME OUTPUT_RESOURCE_DIRECTORIES OUTPUT_STAGE_TARGET)
    set(multi_value_args PYTHON_IMPORTS SCHEMAS PUBLIC_CPP_HEADERS PLUGIN_DEPENDENCIES)
    cmake_parse_arguments(ARG "NATIVE_RESOURCES" "${one_value_args}" "${multi_value_args}" ${ARGN})
    if(ARG_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR
            "isaacsim_add_usd_schema_module received unknown arguments: ${ARG_UNPARSED_ARGUMENTS}"
        )
    endif()
    if(NOT ARG_NAME OR NOT ARG_PYTHON_IMPORTS OR NOT ARG_SCHEMAS)
        message(FATAL_ERROR
            "isaacsim_add_usd_schema_module requires NAME, PYTHON_IMPORTS, and SCHEMAS"
        )
    endif()

    _isaacsim_get_current_group(group_name)
    _isaacsim_register_group_module("${ARG_NAME}" "${group_name}")
    _isaacsim_enforce_module_boundary("${CMAKE_CURRENT_SOURCE_DIR}")
    if(ARG_PUBLIC_CPP_HEADERS)
        _isaacsim_validate_public_headers("${ARG_NAME}" PUBLIC_CPP_HEADERS ${ARG_PUBLIC_CPP_HEADERS})
        _isaacsim_install_public_headers("${group_name}" ${ARG_PUBLIC_CPP_HEADERS})
    elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/include")
        message(FATAL_ERROR "${ARG_NAME} must declare its include/ inventory with PUBLIC_CPP_HEADERS")
    endif()
    _isaacsim_record_module_public_api("${ARG_NAME}"
        PUBLIC_CPP_HEADERS ${ARG_PUBLIC_CPP_HEADERS}
    )
    string(MAKE_C_IDENTIFIER "${ARG_NAME}" module_key)
    set_property(GLOBAL APPEND PROPERTY
        "ISAACSIM_MODULE_${module_key}_PYTHON_IMPORTS" ${ARG_PYTHON_IMPORTS}
    )

    set(import_paths)
    foreach(import_name IN LISTS ARG_PYTHON_IMPORTS)
        if(NOT import_name MATCHES "^[a-z][a-zA-Z0-9_]*(\\.[a-zA-Z][a-zA-Z0-9_]*)+$")
            message(FATAL_ERROR "${ARG_NAME} has invalid Python import root: ${import_name}")
        endif()
        string(REPLACE "." "/" import_path "${import_name}")
        set(import_source_dir "${CMAKE_CURRENT_SOURCE_DIR}/${import_path}")
        if(NOT EXISTS "${import_source_dir}/__init__.py")
            message(FATAL_ERROR "${ARG_NAME} import ${import_name} must provide ${import_path}/__init__.py")
        endif()
        if(NOT EXISTS "${import_source_dir}/py.typed")
            message(FATAL_ERROR "${ARG_NAME} import ${import_name} must provide ${import_path}/py.typed")
        endif()
        list(APPEND import_paths "${import_path}")
    endforeach()

    set(schema_sources)
    foreach(schema IN LISTS ARG_SCHEMAS)
        _isaacsim_validate_relative_path("${ARG_NAME} schema" "${schema}")
        set(schema_source "${CMAKE_CURRENT_SOURCE_DIR}/${schema}")
        if(NOT EXISTS "${schema_source}")
            message(FATAL_ERROR "${ARG_NAME} schema does not exist: ${schema}")
        endif()
        cmake_path(GET schema PARENT_PATH schema_directory)
        set(schema_has_import_root FALSE)
        foreach(import_path IN LISTS import_paths)
            string(FIND "${schema_directory}/" "${import_path}/" import_path_position)
            if(import_path_position EQUAL 0)
                set(schema_has_import_root TRUE)
                break()
            endif()
        endforeach()
        if(NOT schema_has_import_root)
            message(FATAL_ERROR
                "${ARG_NAME} schema ${schema} must be below one of its PYTHON_IMPORTS"
            )
        endif()
        if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${schema_directory}/plugInfo.json")
            message(FATAL_ERROR "${ARG_NAME} schema ${schema} must have a sibling plugInfo.json")
        endif()
        list(APPEND schema_sources "${schema_source}")
    endforeach()

    if(NOT ISAACSIM_ENABLE_PYTHON AND NOT ARG_NATIVE_RESOURCES)
        return()
    endif()
    if(ARG_NATIVE_RESOURCES)
        if(NOT ISAACSIM_ENABLE_PYTHON)
            # The generator imports OpenUSD native modules even in C++-only builds, through the pinned interpreter.
            if(NOT ISAACSIM_PYTHON_SCHEMA_BUILD_DEPS_DIR)
                set(ISAACSIM_PYTHON_SCHEMA_BUILD_DEPS_DIR "$ENV{ISAACSIM_PIXI_SCHEMA_BUILD_DEPS}"
                    CACHE PATH "Pixi USD schema generator Python dependency root" FORCE)
            endif()
        endif()
        if(NOT IS_DIRECTORY "${ISAACSIM_PYTHON_SCHEMA_BUILD_DEPS_DIR}")
            message(FATAL_ERROR "Native schema generation requires the schema-build Pixi environment")
        endif()
    endif()

    isaacsim_get_module_names(
        "${ARG_NAME}" module_target module_alias module_path module_output_dir
    )
    isaacsim_get_python_stage_dir(python_stage_dir)
    set(package_sources)
    foreach(import_name IN LISTS ARG_PYTHON_IMPORTS)
        string(REPLACE "." "/" import_path "${import_name}")
        set(import_source_dir "${CMAKE_CURRENT_SOURCE_DIR}/${import_path}")
        file(GLOB_RECURSE import_sources CONFIGURE_DEPENDS LIST_DIRECTORIES FALSE "${import_source_dir}/*")
        list(FILTER import_sources EXCLUDE REGEX "${ISAACSIM_PACKAGING_EXCLUDE_REGEX}")
        list(APPEND package_sources ${import_sources})
    endforeach()

    isaacsim_get_group_component("${group_name}" python python_component)
    set(schema_variants usd2608)
    set(usd2608_root "${ISAACSIM_TARGET_DEPS_DIR}/openusd")
    set(usd2608_version "0.26.8")

    foreach(schema_variant IN LISTS schema_variants)
        set(usd_root "${${schema_variant}_root}")
        set(usd_version "${${schema_variant}_version}")
        set(package_output_dir "${module_output_dir}/python-package-${schema_variant}")
        set(copy_commands)
        set(stage_commands)
        foreach(import_name IN LISTS ARG_PYTHON_IMPORTS)
            string(REPLACE "." "/" import_path "${import_name}")
            set(import_source_dir "${CMAKE_CURRENT_SOURCE_DIR}/${import_path}")
            list(APPEND copy_commands
                COMMAND ${CMAKE_COMMAND}
                    "-DSOURCE=${import_source_dir}"
                    "-DDESTINATION=${package_output_dir}/${import_path}"
                    -DEXCLUDE_GENERATED_SCHEMAS=ON
                    -P "${_ISAACSIM_CMAKE_HELPER_DIR}/CopyRuntimeDirectory.cmake"
            )
            if(ISAACSIM_ENABLE_PYTHON AND schema_variant STREQUAL "usd2608")
                list(APPEND stage_commands
                    COMMAND ${CMAKE_COMMAND}
                        "-DSOURCE=${package_output_dir}/${import_path}"
                        "-DDESTINATION=${python_stage_dir}/${import_path}"
                        -P "${_ISAACSIM_CMAKE_HELPER_DIR}/StageEditableDirectory.cmake"
                )
            endif()
        endforeach()

        set(schema_commands)
        set(schema_outputs)
        set(schema_python_command ${Python_EXECUTABLE} -s)
        set(schema_library_arguments)
        foreach(plugin IN LISTS ARG_PLUGIN_DEPENDENCIES)
            list(APPEND schema_library_arguments "--schema-plugin=${plugin}")
        endforeach()
        if(schema_variant STREQUAL "usd2608")
            foreach(dependency_root "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}" "${ISAACSIM_TARGET_DEPS_DIR}/materialx")
                list(APPEND schema_library_arguments
                    "--library-dir=${dependency_root}/bin"
                    "--library-dir=${dependency_root}/lib"
                )
            endforeach()
            if(LINUX)
                set(schema_python_command ${CMAKE_COMMAND} -E env
                    --modify "LD_LIBRARY_PATH=path_list_prepend:${usd_root}/lib"
                    --modify "LD_LIBRARY_PATH=path_list_prepend:${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/lib"
                    --modify "LD_LIBRARY_PATH=path_list_prepend:${ISAACSIM_TARGET_DEPS_DIR}/materialx/lib"
                    ${Python_EXECUTABLE} -s
                )
            endif()
        endif()
        foreach(schema IN LISTS ARG_SCHEMAS)
            set(schema_source "${CMAKE_CURRENT_SOURCE_DIR}/${schema}")
            cmake_path(GET schema PARENT_PATH schema_directory)
            set(schema_output_dir "${package_output_dir}/${schema_directory}")
            list(APPEND schema_commands
                COMMAND ${schema_python_command}
                    "${_ISAACSIM_CMAKE_HELPER_DIR}/run_usd_gen_schema.py"
                    "--build-deps=${ISAACSIM_PYTHON_SCHEMA_BUILD_DEPS_DIR}"
                    "--usd-root=${usd_root}"
                    "--expected-usd-version=${usd_version}"
                    "--schema=${schema_source}"
                    "--output=${schema_output_dir}"
                    ${schema_library_arguments}
            )
            list(APPEND schema_outputs
                "${schema_output_dir}/generatedSchema.usda"
                "${schema_output_dir}/plugInfo.json"
            )
        endforeach()

        # Dependencies are codeless upstream plugin resources, packaged without runtime binaries.
        set(plugin_commands)
        set(plugin_files)
        list(GET import_paths 0 primary_import_path)
        foreach(plugin IN LISTS ARG_PLUGIN_DEPENDENCIES)
            cmake_path(GET plugin FILENAME plugin_name)
            foreach(resource plugInfo.json generatedSchema.usda)
                if(NOT EXISTS "${plugin}/${resource}")
                    message(FATAL_ERROR "${ARG_NAME} schema dependency is missing ${plugin}/${resource}")
                endif()
                list(APPEND plugin_files "${plugin}/${resource}")
                list(APPEND plugin_commands
                    COMMAND ${CMAKE_COMMAND} -E make_directory
                        "${package_output_dir}/${primary_import_path}/dependencies/${plugin_name}"
                    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${plugin}/${resource}"
                        "${package_output_dir}/${primary_import_path}/dependencies/${plugin_name}/${resource}"
                )
            endforeach()
        endforeach()
        if(ARG_NATIVE_RESOURCES)
            # Runtime consumers can configure their staging rules before generation runs.
            foreach(schema IN LISTS ARG_SCHEMAS)
                cmake_path(GET schema PARENT_PATH schema_directory)
                file(MAKE_DIRECTORY "${package_output_dir}/${schema_directory}")
            endforeach()
        endif()

        set(stage_stamp "${module_output_dir}/python-package-${schema_variant}-stage.stamp")
        add_custom_command(
            OUTPUT "${stage_stamp}" ${schema_outputs}
            COMMAND ${CMAKE_COMMAND} -E remove_directory "${package_output_dir}"
            COMMAND ${CMAKE_COMMAND} -E make_directory "${package_output_dir}"
            ${copy_commands}
            ${schema_commands}
            ${plugin_commands}
            ${stage_commands}
            COMMAND ${CMAKE_COMMAND} -E touch "${stage_stamp}"
            DEPENDS
                ${package_sources}
                ${schema_sources}
                ${plugin_files}
                "${_ISAACSIM_CMAKE_HELPER_DIR}/CopyRuntimeDirectory.cmake"
                "${_ISAACSIM_CMAKE_HELPER_DIR}/IsaacSimPackagingFilters.cmake"
                "${_ISAACSIM_CMAKE_HELPER_DIR}/run_usd_gen_schema.py"
                "${_ISAACSIM_CMAKE_HELPER_DIR}/StageEditableDirectory.cmake"
                "${usd_root}/lib/python/pxr/Usd/usdGenSchema.py"
            VERBATIM
        )
        if(schema_variant STREQUAL "usd2608")
            set(stage_target "stage-${module_target}-python-package")
        else()
            set(stage_target "stage-${module_target}-python-package-${schema_variant}")
        endif()
        add_custom_target(${stage_target} ALL DEPENDS "${stage_stamp}")
        set_target_properties(${stage_target} PROPERTIES
            ISAACSIM_PYTHON_STAGE_STAMP "${stage_stamp}"
            ISAACSIM_GROUP_NAME "${group_name}"
        )
        add_dependencies("${group_name}-python-build" ${stage_target})

        if(schema_variant STREQUAL "usd2608")
            if(ARG_OUTPUT_RESOURCE_DIRECTORIES)
                set(resource_directories)
                foreach(schema IN LISTS ARG_SCHEMAS)
                    cmake_path(GET schema PARENT_PATH schema_directory)
                    list(APPEND resource_directories "${package_output_dir}/${schema_directory}")
                endforeach()
                set(${ARG_OUTPUT_RESOURCE_DIRECTORIES} "${resource_directories}" PARENT_SCOPE)
            endif()
            if(ARG_OUTPUT_STAGE_TARGET)
                set(${ARG_OUTPUT_STAGE_TARGET} "${stage_target}" PARENT_SCOPE)
            endif()
        endif()

        if(ARG_NATIVE_RESOURCES AND schema_variant STREQUAL "usd2608")
            isaacsim_get_group_component("${group_name}" runtime runtime_component)
            install(DIRECTORY "${package_output_dir}/${primary_import_path}/"
                DESTINATION "${CMAKE_INSTALL_DATADIR}/isaacsim/schemas/${group_name}"
                COMPONENT "${runtime_component}"
                FILES_MATCHING PATTERN "plugInfo.json" PATTERN "generatedSchema.usda"
            )
        endif()
        if(NOT ISAACSIM_ENABLE_PYTHON)
            continue()
        endif()
        set(variant_component "${python_component}-${schema_variant}")
        set_property(GLOBAL APPEND PROPERTY
            "ISAACSIM_GROUP_${group_name}_PYTHON_VARIANT_COMPONENTS" "${variant_component}"
        )
        install(DIRECTORY "${package_output_dir}/"
            DESTINATION "${ISAACSIM_PYTHON_INSTALL_DIR}"
            COMPONENT "${variant_component}"
            ${ISAACSIM_PACKAGING_EXCLUDE_ARGS}
        )
        install(FILES
            "${CMAKE_BINARY_DIR}/packages/${group_name}/package.json"
            "${ISAACSIM_LIBRARIES_VERSION_FILE}"
            DESTINATION "${CMAKE_INSTALL_DATADIR}/isaacsim/packages/${group_name}"
            COMPONENT "${variant_component}"
        )
        if(schema_variant STREQUAL "usd2608")
            install(DIRECTORY "${package_output_dir}/"
                DESTINATION "${ISAACSIM_PYTHON_INSTALL_DIR}"
                COMPONENT "${python_component}"
                ${ISAACSIM_PACKAGING_EXCLUDE_ARGS}
            )
        endif()
    endforeach()

    if(NOT ISAACSIM_ENABLE_PYTHON)
        return()
    endif()
    set_property(GLOBAL APPEND PROPERTY ISAACSIM_PYTHON_MODULE_NAMES "${ARG_NAME}")
    _isaacsim_register_schema_python_imports("${ARG_NAME}" "${group_name}" ${ARG_PYTHON_IMPORTS})
endfunction()
