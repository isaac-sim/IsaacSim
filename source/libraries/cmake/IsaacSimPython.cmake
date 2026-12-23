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

function(_isaacsim_validate_python_import_name python_import_name)
    if(NOT python_import_name MATCHES "^isaacsim(\\.[a-z][a-z0-9_]*)+$")
        message(FATAL_ERROR
            "Invalid Python import name '${python_import_name}'. Expected isaacsim.<lowercase_segment>[...]."
        )
    endif()
endfunction()

# A registered package can contain other registered packages only when restaging it preserves them: it must be a
# standard (not preserved-layout) Python module of the same distribution as each child, and none of its own staged
# entries can share a child's name. Schema imports, preserved layouts, and other distributions replace the whole
# staged directory.
function(_isaacsim_validate_python_import_nesting)
    get_property(python_imports GLOBAL PROPERTY ISAACSIM_PYTHON_IMPORTS)
    # Sorting places each package's descendants directly after it, because "." sorts before every name character.
    list(SORT python_imports)
    list(LENGTH python_imports python_import_count)
    set(parent_index 0)
    foreach(parent_import IN LISTS python_imports)
        math(EXPR child_index "${parent_index} + 1")
        set(parent_index ${child_index})
        string(LENGTH "${parent_import}." prefix_length)
        # Only standard modules record these, because only their restaging keeps registered child directories.
        get_property(parent_group GLOBAL PROPERTY "ISAACSIM_PYTHON_IMPORT_${parent_import}_PARENT_GROUP")
        get_property(parent_entries GLOBAL PROPERTY "ISAACSIM_PYTHON_IMPORT_${parent_import}_STAGED_NAMES")
        while(child_index LESS python_import_count)
            list(GET python_imports ${child_index} child_import)
            string(FIND "${child_import}" "${parent_import}." child_position)
            if(NOT child_position EQUAL 0)
                break()
            endif()
            get_property(child_group GLOBAL PROPERTY "ISAACSIM_PYTHON_IMPORT_${child_import}_GROUP")
            if(NOT parent_group OR NOT parent_group STREQUAL child_group)
                message(FATAL_ERROR
                    "Python import ${child_import} is nested in registered package ${parent_import}; a parent package "
                    "must be a standard Python module in the same distribution as each child"
                )
            endif()
            string(SUBSTRING "${child_import}" ${prefix_length} -1 child_suffix)
            string(REPLACE "." ";" child_parts "${child_suffix}")
            list(GET child_parts 0 child_directory)
            if(child_directory IN_LIST parent_entries)
                message(FATAL_ERROR
                    "Python package ${parent_import} stages ${child_directory}, which collides with registered "
                    "package ${child_import}"
                )
            endif()
            # Importing a child also executes its parent's facade. Finish staging that facade and its impl before
            # any child consumer (including binding stub generation) can import the shared package tree.
            get_property(parent_stage GLOBAL PROPERTY "ISAACSIM_PYTHON_IMPORT_${parent_import}_STAGE_TARGET")
            get_property(child_stage GLOBAL PROPERTY "ISAACSIM_PYTHON_IMPORT_${child_import}_STAGE_TARGET")
            if(parent_stage AND child_stage)
                add_dependencies(${child_stage} ${parent_stage})
            endif()
            math(EXPR child_index "${child_index} + 1")
        endwhile()
    endforeach()
endfunction()

function(_isaacsim_defer_python_import_nesting_validation)
    get_property(validation_deferred GLOBAL PROPERTY _ISAACSIM_PYTHON_IMPORT_NESTING_DEFERRED)
    # Script mode has no directory to defer to; it only runs the helpers' unit checks.
    if(NOT validation_deferred AND NOT CMAKE_SCRIPT_MODE_FILE)
        set_property(GLOBAL PROPERTY _ISAACSIM_PYTHON_IMPORT_NESTING_DEFERRED TRUE)
        cmake_language(DEFER DIRECTORY "${CMAKE_SOURCE_DIR}" CALL _isaacsim_validate_python_import_nesting)
    endif()
endfunction()

function(_isaacsim_register_python_import module_name python_import_name group_name requires_bindings)
    _isaacsim_validate_python_import_name("${python_import_name}")
    get_property(python_imports GLOBAL PROPERTY ISAACSIM_PYTHON_IMPORTS)
    if(python_import_name IN_LIST python_imports)
        get_property(python_import_owners GLOBAL PROPERTY ISAACSIM_PYTHON_IMPORT_OWNERS)
        list(FIND python_imports "${python_import_name}" python_import_index)
        list(GET python_import_owners ${python_import_index} python_import_owner)
        message(FATAL_ERROR
            "Python import ${python_import_name} is already provided by ${python_import_owner}; "
            "${module_name} cannot provide it too"
        )
    endif()
    set_property(GLOBAL APPEND PROPERTY ISAACSIM_PYTHON_IMPORTS "${python_import_name}")
    set_property(GLOBAL APPEND PROPERTY ISAACSIM_PYTHON_IMPORT_OWNERS "${module_name}")
    set_property(GLOBAL PROPERTY
        "ISAACSIM_PYTHON_IMPORT_${python_import_name}_REQUIRES_BINDINGS" "${requires_bindings}"
    )
    set_property(GLOBAL PROPERTY "ISAACSIM_PYTHON_IMPORT_${python_import_name}_GROUP" "${group_name}")
    _isaacsim_defer_python_import_nesting_validation()
    set_property(GLOBAL APPEND PROPERTY "ISAACSIM_GROUP_${group_name}_PYTHON_IMPORTS" "${python_import_name}")
    if(TARGET "${group_name}-python-build")
        # Generator expressions read the completed registry after all child modules have been configured.
        set_property(TARGET "${group_name}-python-build" APPEND PROPERTY
            ISAACSIM_PYTHON_IMPORTS "${python_import_name}"
        )
    endif()
    string(MAKE_C_IDENTIFIER "${module_name}" module_key)
    set_property(GLOBAL APPEND PROPERTY "ISAACSIM_MODULE_${module_key}_PYTHON_IMPORTS" "${python_import_name}")
endfunction()

# Schema packages replace their staged directories, so they record no staging group and can neither contain nor sit
# below another registered package.
function(_isaacsim_register_schema_python_imports module_name group_name)
    get_property(python_imports GLOBAL PROPERTY ISAACSIM_PYTHON_IMPORTS)
    foreach(python_import_name IN LISTS ARGN)
        if(python_import_name IN_LIST python_imports)
            message(FATAL_ERROR
                "Python import ${python_import_name} is already registered; ${module_name} cannot provide it too"
            )
        endif()
        list(APPEND python_imports "${python_import_name}")
        set_property(GLOBAL APPEND PROPERTY ISAACSIM_PYTHON_IMPORT_OWNERS "${module_name}")
    endforeach()
    set_property(GLOBAL APPEND PROPERTY ISAACSIM_PYTHON_IMPORTS ${ARGN})
    set_property(GLOBAL APPEND PROPERTY "ISAACSIM_GROUP_${group_name}_PYTHON_IMPORTS" ${ARGN})
    _isaacsim_defer_python_import_nesting_validation()
endfunction()

function(_isaacsim_add_python_module module_name python_import_name preserve_package_layout requires_bindings)
    _isaacsim_prepare_module("${module_name}"
        module_target module_alias module_path module_output_dir group_name
    )
    _isaacsim_validate_python_import_name("${python_import_name}")
    string(REPLACE "." "/" python_import_path "${python_import_name}")
    set(module_python_source_dir "${CMAKE_CURRENT_SOURCE_DIR}/python")
    if(EXISTS "${module_python_source_dir}/tests")
        message(FATAL_ERROR "${module_name} Python tests must be placed under tests/python, not python/tests")
    endif()
    set(required_python_files __init__.py py.typed)
    if(NOT preserve_package_layout)
        list(APPEND required_python_files impl/__init__.py)
    endif()
    foreach(required_file IN LISTS required_python_files)
        if(NOT EXISTS "${module_python_source_dir}/${required_file}")
            message(FATAL_ERROR "${module_name} must provide python/${required_file}")
        endif()
    endforeach()
    if(NOT preserve_package_layout)
        file(STRINGS "${module_python_source_dir}/__init__.py" public_init_statements
            REGEX "^[ \t]*[^# \t].*$"
        )
        set(required_public_init_statements
            "from .impl import *"
            "from .impl import __all__ as __all__"
        )
        set(lazy_public_init_statements
            "from .impl import __all__ as __all__"
            "from .impl import __dir__ as __dir__"
            "from .impl import __getattr__ as __getattr__"
        )
        set(typed_lazy_public_init_statements
            "from typing import TYPE_CHECKING"
            ${lazy_public_init_statements}
            "if TYPE_CHECKING:"
            "    from .impl.api import *"
        )
        if(NOT public_init_statements STREQUAL required_public_init_statements
           AND NOT public_init_statements STREQUAL lazy_public_init_statements
           AND NOT public_init_statements STREQUAL typed_lazy_public_init_statements)
            message(FATAL_ERROR
                "${module_name} python/__init__.py may contain only license comments, blank lines, and these "
                "statements: "
                "${required_public_init_statements}; or the lazy forwarding facade: ${lazy_public_init_statements}; "
                "or the typed lazy forwarding facade: ${typed_lazy_public_init_statements}"
            )
        endif()
        file(READ "${module_python_source_dir}/impl/__init__.py" implementation_init)
        if(NOT implementation_init MATCHES "(^|\n)__all__[ \t]*=")
            message(FATAL_ERROR "${module_name} python/impl/__init__.py must define __all__")
        endif()
    endif()
    if(NOT ISAACSIM_ENABLE_PYTHON)
        return()
    endif()

    get_property(python_modules GLOBAL PROPERTY ISAACSIM_PYTHON_MODULE_NAMES)
    if(module_name IN_LIST python_modules)
        message(FATAL_ERROR "Python module ${module_name} is already registered")
    endif()
    _isaacsim_register_python_import(
        "${module_name}" "${python_import_name}" "${group_name}" "${requires_bindings}"
    )

    set(stage_target "stage-${module_target}-python-package")
    isaacsim_get_python_stage_dir(python_stage_dir)
    # Record the real source identity of copied facades and compatibility imports for coverage reporting. A
    # multi-config generator stages each configuration separately, so it writes one mapping per configuration.
    set(coverage_paths_file "${CMAKE_BINARY_DIR}/coverage-paths/${module_name}.txt")
    if(CMAKE_CONFIGURATION_TYPES)
        set(coverage_paths_file "${CMAKE_BINARY_DIR}/coverage-paths/${module_name}-$<CONFIG>.txt")
    endif()
    file(GENERATE OUTPUT "${coverage_paths_file}"
        CONTENT "${module_python_source_dir}\n${python_stage_dir}/${python_import_path}\n"
    )
    if(preserve_package_layout)
        file(GLOB_RECURSE python_sources CONFIGURE_DEPENDS LIST_DIRECTORIES FALSE
            "${module_python_source_dir}/*"
        )
        list(FILTER python_sources EXCLUDE REGEX "${ISAACSIM_PACKAGING_EXCLUDE_REGEX}")
    else()
        file(GLOB non_implementation_sources CONFIGURE_DEPENDS LIST_DIRECTORIES FALSE
            "${module_python_source_dir}/*.py"
            "${module_python_source_dir}/*.pyi"
        )
        file(GLOB subpackage_initializers CONFIGURE_DEPENDS LIST_DIRECTORIES FALSE
            "${module_python_source_dir}/*/__init__.py"
        )
        set(subpackage_sources)
        set(stage_subpackage_commands)
        # Names this package stages itself; binding helpers also stage bindings/ and plugins/ into it.
        set(staged_names bindings plugins)
        foreach(source_file IN LISTS non_implementation_sources)
            cmake_path(GET source_file STEM staged_module)
            list(APPEND staged_names "${staged_module}")
        endforeach()
        foreach(subpackage_initializer IN LISTS subpackage_initializers)
            cmake_path(GET subpackage_initializer PARENT_PATH subpackage_source_dir)
            cmake_path(GET subpackage_source_dir FILENAME subpackage_name)
            list(APPEND staged_names "${subpackage_name}")
            file(GLOB_RECURSE subpackage_files CONFIGURE_DEPENDS LIST_DIRECTORIES FALSE
                "${subpackage_source_dir}/*"
            )
            list(APPEND subpackage_sources ${subpackage_files})
            list(APPEND stage_subpackage_commands
                COMMAND ${CMAKE_COMMAND}
                    "-DSOURCE=${subpackage_source_dir}"
                    "-DDESTINATION=${python_stage_dir}/${python_import_path}/${subpackage_name}"
                    -P "${_ISAACSIM_CMAKE_HELPER_DIR}/StageEditableDirectory.cmake"
            )
        endforeach()
        list(FILTER subpackage_sources EXCLUDE REGEX "${ISAACSIM_PACKAGING_EXCLUDE_REGEX}")
        # Only this staging path preserves registered children; see _isaacsim_validate_python_import_nesting.
        set_property(GLOBAL PROPERTY "ISAACSIM_PYTHON_IMPORT_${python_import_name}_PARENT_GROUP" "${group_name}")
        set_property(GLOBAL PROPERTY "ISAACSIM_PYTHON_IMPORT_${python_import_name}_STAGED_NAMES" ${staged_names})
    endif()
    set(stage_stamp "${module_output_dir}/python-package-stage.stamp")
    if(preserve_package_layout)
        add_custom_command(
            OUTPUT "${stage_stamp}"
            COMMAND ${CMAKE_COMMAND} -E make_directory "${module_output_dir}"
            COMMAND ${CMAKE_COMMAND} -E remove_directory "${python_stage_dir}/${python_import_path}"
            COMMAND ${CMAKE_COMMAND}
                "-DSOURCE=${module_python_source_dir}"
                "-DDESTINATION=${python_stage_dir}/${python_import_path}"
                -P "${_ISAACSIM_CMAKE_HELPER_DIR}/StageEditableDirectory.cmake"
            COMMAND ${CMAKE_COMMAND} -E touch "${stage_stamp}"
            DEPENDS
                ${python_sources}
                "${_ISAACSIM_CMAKE_HELPER_DIR}/StageEditableDirectory.cmake"
                "${_ISAACSIM_CMAKE_HELPER_DIR}/IsaacSimPackagingFilters.cmake"
            VERBATIM
        )
    else()
        add_custom_command(
            OUTPUT "${stage_stamp}"
            COMMAND ${CMAKE_COMMAND} -E make_directory "${module_output_dir}"
            # Registered child modules share this directory and must survive restaging the parent facade.
            COMMAND ${CMAKE_COMMAND}
                "-DDESTINATION=${python_stage_dir}/${python_import_path}"
                "-DIMPORT_NAME=${python_import_name}"
                "-DIMPORTS=$<TARGET_PROPERTY:${group_name}-python-build,ISAACSIM_PYTHON_IMPORTS>"
                -P "${_ISAACSIM_CMAKE_HELPER_DIR}/CleanPythonPackage.cmake"
            COMMAND ${CMAKE_COMMAND} -E make_directory "${python_stage_dir}/${python_import_path}"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                ${non_implementation_sources} "${python_stage_dir}/${python_import_path}"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${module_python_source_dir}/py.typed" "${python_stage_dir}/${python_import_path}/py.typed"
            ${stage_subpackage_commands}
            COMMAND ${CMAKE_COMMAND} -E touch "${stage_stamp}"
            DEPENDS
                ${non_implementation_sources}
                "${module_python_source_dir}/py.typed"
                ${subpackage_sources}
                "${_ISAACSIM_CMAKE_HELPER_DIR}/CleanPythonPackage.cmake"
                "${_ISAACSIM_CMAKE_HELPER_DIR}/StageEditableDirectory.cmake"
                "${_ISAACSIM_CMAKE_HELPER_DIR}/IsaacSimPackagingFilters.cmake"
            VERBATIM
        )
    endif()
    add_custom_target(${stage_target} ALL DEPENDS "${stage_stamp}")
    set_target_properties(${stage_target} PROPERTIES
        ISAACSIM_PYTHON_STAGE_STAMP "${stage_stamp}"
        ISAACSIM_GROUP_NAME "${group_name}"
    )
    set_property(GLOBAL PROPERTY "ISAACSIM_PYTHON_IMPORT_${python_import_name}_STAGE_TARGET" "${stage_target}")
    add_dependencies("${group_name}-python-build" ${stage_target})

    isaacsim_get_group_component("${group_name}" python python_component)
    install(DIRECTORY "${module_python_source_dir}/"
        DESTINATION "${ISAACSIM_PYTHON_INSTALL_DIR}/${python_import_path}"
        COMPONENT "${python_component}"
        ${ISAACSIM_PACKAGING_EXCLUDE_ARGS}
    )

    set_property(GLOBAL APPEND PROPERTY ISAACSIM_PYTHON_MODULE_NAMES "${module_name}")
endfunction()

function(isaacsim_add_python_module)
    cmake_parse_arguments(ARG "PRESERVE_PACKAGE_LAYOUT;REQUIRES_BINDINGS" "NAME" "" ${ARGN})

    if(ARG_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR "isaacsim_add_python_module received unknown arguments: ${ARG_UNPARSED_ARGUMENTS}")
    endif()
    if(NOT ARG_NAME)
        message(FATAL_ERROR "isaacsim_add_python_module requires NAME")
    endif()

    _isaacsim_add_python_module(
        "${ARG_NAME}" "${ARG_NAME}" "${ARG_PRESERVE_PACKAGE_LAYOUT}" "${ARG_REQUIRES_BINDINGS}"
    )
endfunction()

function(isaacsim_add_compat_python_module)
    cmake_parse_arguments(ARG "REQUIRES_BINDINGS" "NAME;IMPORT_NAME" "" ${ARGN})

    if(ARG_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR
            "isaacsim_add_compat_python_module received unknown arguments: ${ARG_UNPARSED_ARGUMENTS}"
        )
    endif()
    foreach(required_arg NAME IMPORT_NAME)
        if(NOT ARG_${required_arg})
            message(FATAL_ERROR "isaacsim_add_compat_python_module requires ${required_arg}")
        endif()
    endforeach()
    if(ARG_NAME STREQUAL ARG_IMPORT_NAME)
        message(FATAL_ERROR
            "isaacsim_add_compat_python_module requires different NAME and IMPORT_NAME values; "
            "use isaacsim_add_python_module for ${ARG_NAME}"
        )
    endif()

    _isaacsim_add_python_module("${ARG_NAME}" "${ARG_IMPORT_NAME}" FALSE "${ARG_REQUIRES_BINDINGS}")
endfunction()
