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

function(_isaacsim_json_quote output value)
    string(REPLACE "\\" "\\\\" escaped "${value}")
    string(REPLACE "\"" "\\\"" escaped "${escaped}")
    string(REPLACE "\r" "\\r" escaped "${escaped}")
    string(REPLACE "\n" "\\n" escaped "${escaped}")
    string(REPLACE "\t" "\\t" escaped "${escaped}")
    set(${output} "\"${escaped}\"" PARENT_SCOPE)
endfunction()

function(_isaacsim_json_array output)
    set(result "[")
    set(separator "")
    foreach(value IN LISTS ARGN)
        _isaacsim_json_quote(quoted_value "${value}")
        string(APPEND result "${separator}${quoted_value}")
        set(separator ", ")
    endforeach()
    string(APPEND result "]")
    set(${output} "${result}" PARENT_SCOPE)
endfunction()

function(_isaacsim_documentation_relative_path output path)
    if(NOT path)
        set(${output} "" PARENT_SCOPE)
        return()
    endif()
    file(RELATIVE_PATH relative_path "${ISAACSIM_REPO_ROOT}" "${path}")
    string(REPLACE "\\" "/" relative_path "${relative_path}")
    set(${output} "${relative_path}" PARENT_SCOPE)
endfunction()

# Return every item the given targets can link, directly or transitively, from their LINK_LIBRARIES and
# INTERFACE_LINK_LIBRARIES, expanded as _isaacsim_expand_link_items() expands them. Aliases are listed under both names,
# `-l<name>` items are kept, a library path is listed by its file name, and other linker flags and directory markers
# are skipped.
function(_isaacsim_linked_targets output)
    _isaacsim_expand_link_items(pending ${ARGN})
    set(linked)
    while(pending)
        list(POP_FRONT pending item)
        if(NOT TARGET "${item}")
            if(item MATCHES "^(-|::@)" AND NOT item MATCHES "^-l.")
                continue()
            endif()
            if(IS_ABSOLUTE "${item}")
                get_filename_component(item "${item}" NAME)
            endif()
        endif()
        if(item IN_LIST linked)
            continue()
        endif()
        list(APPEND linked "${item}")
        if(NOT TARGET "${item}")
            continue()
        endif()
        get_target_property(aliased_target "${item}" ALIASED_TARGET)
        if(aliased_target)
            list(APPEND pending "${aliased_target}")
            continue()
        endif()
        foreach(property IN ITEMS LINK_LIBRARIES INTERFACE_LINK_LIBRARIES)
            get_target_property(libraries "${item}" ${property})
            if(libraries)
                _isaacsim_expand_link_items(libraries ${libraries})
                list(APPEND pending ${libraries})
            endif()
        endforeach()
    endwhile()
    list(SORT linked)
    set(${output} "${linked}" PARENT_SCOPE)
endfunction()

function(_isaacsim_generate_documentation_catalog)
    get_property(group_names GLOBAL PROPERTY ISAACSIM_GROUP_NAMES)
    list(REMOVE_DUPLICATES group_names)
    list(SORT group_names)
    get_property(complete_group_names GLOBAL PROPERTY ISAACSIM_COMPLETE_GROUP_NAMES)

    set(distributions_json "[")
    set(distribution_separator "")
    foreach(group_name IN LISTS group_names)
        get_property(group_dependencies GLOBAL PROPERTY "ISAACSIM_GROUP_${group_name}_DEPENDENCIES")
        list(REMOVE_DUPLICATES group_dependencies)
        list(SORT group_dependencies)
        _isaacsim_json_array(dependencies_json ${group_dependencies})

        get_property(group_docs_dir GLOBAL PROPERTY "ISAACSIM_GROUP_${group_name}_DOCS_DIR")
        _isaacsim_documentation_relative_path(group_docs_root "${group_docs_dir}")
        _isaacsim_json_quote(group_name_json "${group_name}")
        _isaacsim_json_quote(group_docs_json "${group_docs_root}")
        if(group_name IN_LIST complete_group_names)
            set(group_complete_json true)
        else()
            set(group_complete_json false)
        endif()

        get_property(module_names GLOBAL PROPERTY "ISAACSIM_GROUP_${group_name}_MODULES")
        list(REMOVE_DUPLICATES module_names)
        list(SORT module_names)
        set(modules_json "[")
        set(module_separator "")
        set(group_link_roots)
        foreach(module_name IN LISTS module_names)
            string(MAKE_C_IDENTIFIER "${module_name}" module_key)
            isaacsim_get_module_names("${module_name}" module_target module_alias module_path module_output_dir)
            foreach(link_root IN ITEMS "${module_target}" "${module_target}-python")
                if(TARGET "${link_root}")
                    list(APPEND group_link_roots "${link_root}")
                endif()
            endforeach()
            get_property(module_root GLOBAL PROPERTY "ISAACSIM_MODULE_${module_key}_ROOT")
            get_property(module_docs_dir GLOBAL PROPERTY "ISAACSIM_MODULE_${module_key}_DOCS_DIR")
            get_property(c_headers GLOBAL PROPERTY "ISAACSIM_MODULE_${module_key}_PUBLIC_C_HEADERS")
            get_property(cpp_headers GLOBAL PROPERTY "ISAACSIM_MODULE_${module_key}_PUBLIC_CPP_HEADERS")
            get_property(python_imports GLOBAL PROPERTY "ISAACSIM_MODULE_${module_key}_PYTHON_IMPORTS")
            get_property(export_macro GLOBAL PROPERTY "ISAACSIM_MODULE_${module_key}_EXPORT_MACRO")
            _isaacsim_json_quote(export_macro_json "${export_macro}")
            list(REMOVE_DUPLICATES c_headers)
            list(REMOVE_DUPLICATES cpp_headers)
            list(REMOVE_DUPLICATES python_imports)
            list(SORT c_headers)
            list(SORT cpp_headers)
            list(SORT python_imports)

            set(public_c_headers)
            foreach(header IN LISTS c_headers)
                _isaacsim_documentation_relative_path(header_path "${module_root}/include/${header}")
                list(APPEND public_c_headers "${header_path}")
            endforeach()
            set(public_cpp_headers)
            foreach(header IN LISTS cpp_headers)
                _isaacsim_documentation_relative_path(header_path "${module_root}/include/${header}")
                list(APPEND public_cpp_headers "${header_path}")
            endforeach()
            _isaacsim_json_array(c_headers_json ${public_c_headers})
            _isaacsim_json_array(cpp_headers_json ${public_cpp_headers})
            _isaacsim_json_array(python_imports_json ${python_imports})

            set(api_languages)
            if(public_c_headers)
                list(APPEND api_languages c)
            endif()
            if(public_cpp_headers)
                list(APPEND api_languages cpp)
            endif()
            if(python_imports)
                list(APPEND api_languages python)
            endif()
            _isaacsim_json_array(api_languages_json ${api_languages})
            _isaacsim_documentation_relative_path(module_source_root "${module_root}")
            _isaacsim_documentation_relative_path(module_docs_root "${module_docs_dir}")
            _isaacsim_json_quote(module_name_json "${module_name}")
            _isaacsim_json_quote(module_source_json "${module_source_root}")
            _isaacsim_json_quote(module_docs_json "${module_docs_root}")
            string(APPEND modules_json
                "${module_separator}{\"name\": ${module_name_json}, \"source_root\": ${module_source_json}, "
                "\"documentation_root\": ${module_docs_json}, "
                "\"export_macro\": ${export_macro_json}, "
                "\"public_headers\": {\"c\": ${c_headers_json}, \"cpp\": ${cpp_headers_json}}, "
                "\"python_imports\": ${python_imports_json}, \"api_languages\": ${api_languages_json}}"
            )
            set(module_separator ",")
        endforeach()
        string(APPEND modules_json "]")
        _isaacsim_linked_targets(linked_targets ${group_link_roots})
        _isaacsim_json_array(linked_targets_json ${linked_targets})
        string(APPEND distributions_json
            "${distribution_separator}{\"name\": ${group_name_json}, \"complete\": ${group_complete_json}, "
            "\"dependencies\": ${dependencies_json}, \"linked_targets\": ${linked_targets_json}, "
            "\"documentation_root\": ${group_docs_json}, \"modules\": ${modules_json}}"
        )
        set(distribution_separator ",")
    endforeach()
    string(APPEND distributions_json "]")

    get_filename_component(catalog_directory "${ISAACSIM_DOCUMENTATION_CATALOG}" DIRECTORY)
    file(MAKE_DIRECTORY "${catalog_directory}")
    _isaacsim_json_quote(version_json "${ISAACSIM_LIBRARIES_VERSION}")
    file(WRITE "${ISAACSIM_DOCUMENTATION_CATALOG}"
        "{\n  \"schema_version\": 1,\n  \"release_version\": ${version_json},\n"
        "  \"distributions\": ${distributions_json}\n}\n"
    )
    message(STATUS "Generated library documentation catalog: ${ISAACSIM_DOCUMENTATION_CATALOG}")
endfunction()
