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

include("${CMAKE_CURRENT_LIST_DIR}/../IsaacSimPython.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/../IsaacSimTesting.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/TestUtilities.cmake")

# Facade validation runs before Python staging, so no native module setup is needed here.
function(_isaacsim_prepare_module)
endfunction()

function(validate_facade public_init)
    set(CMAKE_CURRENT_SOURCE_DIR "${CMAKE_CURRENT_BINARY_DIR}/python-facades/case-${TEST_CASE}")
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/python/impl")
    file(WRITE "${CMAKE_CURRENT_SOURCE_DIR}/python/__init__.py" "${public_init}")
    file(WRITE "${CMAKE_CURRENT_SOURCE_DIR}/python/impl/__init__.py" "__all__ = []\n")
    file(WRITE "${CMAKE_CURRENT_SOURCE_DIR}/python/py.typed" "")
    set(ISAACSIM_ENABLE_PYTHON OFF)
    _isaacsim_add_python_module("isaacsim.test.facade" "isaacsim.test.facade" FALSE FALSE)
endfunction()

set(lazy_facade "from .impl import __all__ as __all__
from .impl import __dir__ as __dir__
from .impl import __getattr__ as __getattr__
")
set(typed_lazy_facade "from typing import TYPE_CHECKING
${lazy_facade}
if TYPE_CHECKING:
    from .impl.api import *
")

if(TEST_CASE)
    if(TEST_CASE STREQUAL duplicate)
        _isaacsim_register_python_import("isaacsim.compat.first" "isaacsim.core.legacy" "isaacsim_compat" FALSE)
        _isaacsim_register_python_import("isaacsim.compat.second" "isaacsim.core.legacy" "isaacsim_compat" FALSE)
    elseif(TEST_CASE STREQUAL schema_duplicate)
        _isaacsim_register_python_import("isaacsim.compat.first" "isaacsim.core.legacy" "isaacsim_compat" FALSE)
        _isaacsim_register_schema_python_imports("isaacsim.schemas" "isaacsim_schemas" "isaacsim.core.legacy")
    elseif(TEST_CASE STREQUAL schema_repeated)
        _isaacsim_register_schema_python_imports("isaacsim.schemas" "isaacsim_schemas" "isaacsim.dup" "isaacsim.dup")
    elseif(TEST_CASE STREQUAL schema_then_python)
        # The owner list stays aligned with the import list, so the error names the schema module.
        _isaacsim_register_python_import("isaacsim.compat.first" "isaacsim.core.first" "isaacsim_compat" FALSE)
        _isaacsim_register_schema_python_imports("isaacsim.schemas" "isaacsim_schemas" "isaacsim.core.legacy")
        _isaacsim_register_python_import("isaacsim.compat.second" "isaacsim.core.legacy" "isaacsim_compat" FALSE)
    elseif(TEST_CASE STREQUAL invalid)
        _isaacsim_register_python_import("isaacsim.compat.invalid" "unscoped.legacy" "isaacsim_compat" FALSE)
    elseif(TEST_CASE STREQUAL runtime_facade)
        validate_facade("${typed_lazy_facade}\nprint('Unexpected runtime code')\n")
    elseif(TEST_CASE STREQUAL unguarded_facade)
        validate_facade("${lazy_facade}\nfrom .impl.api import *\n")
    else()
        message(FATAL_ERROR "Unknown test case: ${TEST_CASE}")
    endif()
    message(FATAL_ERROR "Negative test unexpectedly succeeded: ${TEST_CASE}")
endif()

_isaacsim_register_python_import(
    "isaacsim.compat.legacy"
    "isaacsim.core.legacy"
    "isaacsim_compat"
    FALSE
)
_isaacsim_register_python_import(
    "isaacsim.compat.binding_dependent"
    "isaacsim.core.binding_dependent"
    "isaacsim_compat"
    TRUE
)
get_property(python_imports GLOBAL PROPERTY ISAACSIM_PYTHON_IMPORTS)
get_property(python_import_owners GLOBAL PROPERTY ISAACSIM_PYTHON_IMPORT_OWNERS)
get_property(group_python_imports GLOBAL PROPERTY ISAACSIM_GROUP_isaacsim_compat_PYTHON_IMPORTS)
get_property(binding_requirement GLOBAL PROPERTY
    "ISAACSIM_PYTHON_IMPORT_isaacsim.core.binding_dependent_REQUIRES_BINDINGS"
)
if(NOT python_imports STREQUAL "isaacsim.core.legacy;isaacsim.core.binding_dependent"
   OR NOT python_import_owners STREQUAL "isaacsim.compat.legacy;isaacsim.compat.binding_dependent"
   OR NOT group_python_imports STREQUAL "isaacsim.core.legacy;isaacsim.core.binding_dependent"
   OR NOT binding_requirement)
    message(FATAL_ERROR
        "Python import registration produced ${python_imports}, ${python_import_owners}, "
        "${group_python_imports}, binding requirement ${binding_requirement}"
    )
endif()

set(ISAACSIM_ENABLE_PYTHON_BINDINGS OFF)
_isaacsim_get_install_contract_python_imports("isaacsim_compat" contract_python_imports)
if(NOT contract_python_imports STREQUAL "isaacsim.core.legacy")
    message(FATAL_ERROR
        "Binding-disabled install contract imports should contain only isaacsim.core.legacy, got "
        "${contract_python_imports}"
    )
endif()

set(ISAACSIM_ENABLE_PYTHON_BINDINGS ON)
_isaacsim_get_install_contract_python_imports("isaacsim_compat" contract_python_imports)
if(NOT contract_python_imports STREQUAL "isaacsim.core.legacy;isaacsim.core.binding_dependent")
    message(FATAL_ERROR
        "Binding-enabled install contract imports should contain every registered import, got "
        "${contract_python_imports}"
    )
endif()

isaacsim_test_expect_case_failure(duplicate "already provided")
isaacsim_test_expect_case_failure(schema_duplicate "already registered")
isaacsim_test_expect_case_failure(schema_repeated "isaacsim\\.dup is already registered")
isaacsim_test_expect_case_failure(schema_then_python "provided by isaacsim\\.schemas;")
isaacsim_test_expect_case_failure(invalid "Invalid Python import name")
validate_facade("from .impl import *\nfrom .impl import __all__ as __all__\n")
validate_facade("${lazy_facade}")
validate_facade("${typed_lazy_facade}")
isaacsim_test_expect_case_failure(runtime_facade "may contain only license comments")
isaacsim_test_expect_case_failure(unguarded_facade "may contain only license comments")

# A parent facade and separately registered child packages share a stage without owning each other's files.
set(fixture_root "${CMAKE_CURRENT_BINARY_DIR}/python-package-staging")
set(fixture_source "${fixture_root}/source")
set(fixture_build "${fixture_root}/build")
file(REMOVE_RECURSE "${fixture_root}")
set(python_helpers "${CMAKE_CURRENT_LIST_DIR}/..")
# NESTING_CASE selects a layout that restaging the parent cannot preserve; configuring it must fail.
file(CONFIGURE OUTPUT "${fixture_source}/CMakeLists.txt" CONTENT [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(python_package_staging NONE)
include("@python_helpers@/IsaacSimPython.cmake")
set(_ISAACSIM_CMAKE_HELPER_DIR "@python_helpers@")
set(ISAACSIM_ENABLE_PYTHON ON)
set(ISAACSIM_PYTHON_INSTALL_DIR python)
function(_isaacsim_prepare_module name target alias path output group)
    string(REPLACE "." "-" module_target "${name}")
    set(${target} "${module_target}" PARENT_SCOPE)
    set(${output} "${CMAKE_BINARY_DIR}/modules/${name}" PARENT_SCOPE)
    if(NESTING_CASE STREQUAL "other_group" AND name STREQUAL "isaacsim.parent.child")
        set(${group} other PARENT_SCOPE)
    else()
        set(${group} fixture PARENT_SCOPE)
    endif()
    set(${version} "1.0" PARENT_SCOPE)
endfunction()
function(isaacsim_get_python_stage_dir output)
    set(${output} "${CMAKE_BINARY_DIR}/python" PARENT_SCOPE)
endfunction()
function(isaacsim_get_group_component group surface output)
    set(${output} "${group}-${surface}" PARENT_SCOPE)
endfunction()
add_custom_target(fixture-python-build)
add_custom_target(other-python-build)
if(NESTING_CASE STREQUAL "preserve_parent")
    set(PARENT_LAYOUT PRESERVE_PACKAGE_LAYOUT)
endif()
# Register the child first to exercise the deferred ordering after all packages are known.
add_subdirectory(child)
add_subdirectory(parent)
add_subdirectory(sibling)
add_subdirectory(grandchild)
add_custom_target(check-child-import
    COMMAND "${CMAKE_COMMAND}" -E compare_files
        "${CMAKE_CURRENT_SOURCE_DIR}/parent/python/impl/__init__.py"
        "${CMAKE_BINARY_DIR}/python/isaacsim/parent/impl/__init__.py"
    DEPENDS stage-isaacsim-parent-child-python-package
)
add_custom_target(check-grandchild-import
    COMMAND "${CMAKE_COMMAND}" -E compare_files
        "${CMAKE_CURRENT_SOURCE_DIR}/parent/python/impl/__init__.py"
        "${CMAKE_BINARY_DIR}/python/isaacsim/parent/impl/__init__.py"
    DEPENDS stage-isaacsim-parent-deep-leaf-python-package
)
if(NESTING_CASE STREQUAL "schema_child")
    _isaacsim_register_schema_python_imports(isaacsim.schemas fixture isaacsim.parent.schema)
elseif(NESTING_CASE STREQUAL "schema_parent")
    _isaacsim_register_schema_python_imports(isaacsim.schemas fixture isaacsim.schemaroot)
    add_subdirectory(schema_leaf)
endif()
]=] @ONLY)
function(write_fixture_package directory module_name)
    file(MAKE_DIRECTORY "${fixture_source}/${directory}/python/impl")
    file(WRITE "${fixture_source}/${directory}/CMakeLists.txt"
        "isaacsim_add_python_module(NAME ${module_name} ${ARGN})\n")
    file(WRITE "${fixture_source}/${directory}/python/__init__.py"
        "from .impl import *\nfrom .impl import __all__ as __all__\n")
    file(WRITE "${fixture_source}/${directory}/python/impl/__init__.py" "__all__ = []\n")
    file(WRITE "${fixture_source}/${directory}/python/py.typed" "")
endfunction()
write_fixture_package(parent isaacsim.parent "\${PARENT_LAYOUT}")
write_fixture_package(child isaacsim.parent.child)
# A sibling that shares the parent's name prefix and a grandchild without a registered intermediate package.
write_fixture_package(sibling isaacsim.parentx)
write_fixture_package(grandchild isaacsim.parent.deep.leaf)
write_fixture_package(schema_leaf isaacsim.schemaroot.leaf)
file(WRITE "${fixture_source}/parent/python/old.py" "old = True\n")
file(MAKE_DIRECTORY "${fixture_source}/parent/python/old_package")
file(WRITE "${fixture_source}/parent/python/old_package/__init__.py" "")

foreach(nesting_case IN ITEMS other_group preserve_parent schema_child schema_parent subpackage_collision
                              module_collision)
    if(nesting_case STREQUAL "subpackage_collision")
        file(MAKE_DIRECTORY "${fixture_source}/parent/python/child")
        file(WRITE "${fixture_source}/parent/python/child/__init__.py" "")
    elseif(nesting_case STREQUAL "module_collision")
        file(WRITE "${fixture_source}/parent/python/child.py" "")
    endif()
    if(nesting_case MATCHES "_collision$")
        set(expected_message "isaacsim\\.parent stages child, which collides")
    elseif(nesting_case STREQUAL "schema_parent")
        set(expected_message "nested in registered package isaacsim\\.schemaroot;")
    else()
        set(expected_message "nested in registered package isaacsim\\.parent;")
    endif()
    isaacsim_test_expect_failure("Nesting case ${nesting_case}" "${expected_message}"
        COMMAND "${CMAKE_COMMAND}" -S "${fixture_source}" -B "${fixture_root}/invalid-${nesting_case}" -G Ninja
            "-DNESTING_CASE=${nesting_case}"
    )
    file(REMOVE_RECURSE "${fixture_source}/parent/python/child" "${fixture_source}/parent/python/child.py")
endforeach()

# Use the libraries' Ninja generator: it re-checks CONFIGURE_DEPENDS globs before building, so deleting a source and
# rebuilding regenerates the stage commands, as in a developer build.
execute_process(
    COMMAND "${CMAKE_COMMAND}" -S "${fixture_source}" -B "${fixture_build}" -G Ninja
    COMMAND_ERROR_IS_FATAL ANY
)
execute_process(
    COMMAND "${CMAKE_COMMAND}" --build "${fixture_build}" --target check-child-import check-grandchild-import
        --parallel 2
    COMMAND_ERROR_IS_FATAL ANY
)
execute_process(
    COMMAND "${CMAKE_COMMAND}" --build "${fixture_build}" --target fixture-python-build --parallel 2
    COMMAND_ERROR_IS_FATAL ANY
)
set(parent_stage "${fixture_build}/python/isaacsim/parent")
foreach(entry __init__.py py.typed impl/__init__.py old.py old_package/__init__.py child/__init__.py child/py.typed
              deep/leaf/__init__.py)
    if(NOT EXISTS "${parent_stage}/${entry}")
        message(FATAL_ERROR "Initial parent/child package staging omitted ${entry}")
    endif()
endforeach()
# Clear stale modules/bindings as well as removed source files, while the child's stamp stays up to date.
file(MAKE_DIRECTORY "${parent_stage}/removed_child" "${parent_stage}/bindings")
file(WRITE "${parent_stage}/removed_child/__init__.py" "")
file(WRITE "${parent_stage}/bindings/obsolete.so" "")
file(REMOVE "${fixture_source}/parent/python/old.py")
file(REMOVE_RECURSE "${fixture_source}/parent/python/old_package")
execute_process(
    COMMAND "${CMAKE_COMMAND}" --build "${fixture_build}" --target check-child-import check-grandchild-import
        --parallel 2
    COMMAND_ERROR_IS_FATAL ANY
)
foreach(entry __init__.py py.typed impl/__init__.py child/__init__.py child/py.typed child/impl/__init__.py
              deep/leaf/__init__.py)
    if(NOT EXISTS "${parent_stage}/${entry}")
        message(FATAL_ERROR "Restaging the parent removed ${entry}")
    endif()
endforeach()
if(NOT EXISTS "${fixture_build}/python/isaacsim/parentx/__init__.py")
    message(FATAL_ERROR "Restaging the parent removed the isaacsim.parentx sibling")
endif()
if(EXISTS "${parent_stage}/old.py" OR EXISTS "${parent_stage}/old_package"
   OR EXISTS "${parent_stage}/removed_child" OR EXISTS "${parent_stage}/bindings")
    message(FATAL_ERROR "Restaging retained removed source files, modules or bindings")
endif()
file(REMOVE_RECURSE "${fixture_root}" "${CMAKE_CURRENT_BINARY_DIR}/python-facades")
