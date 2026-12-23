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

# Check that the install contract stops when its binary audit did not check one of the group's own binaries, under
# either prefix, and passes when the audit checked them all.

cmake_minimum_required(VERSION 3.26...4.3)

set(test_root "${CMAKE_CURRENT_BINARY_DIR}/install-contract-audit-test")
file(REMOVE_RECURSE "${test_root}")
file(MAKE_DIRECTORY "${test_root}")
set(helper "${CMAKE_CURRENT_LIST_DIR}/../InstallContractAudit.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/TestUtilities.cmake")

# Run one coverage check in its own process, as a failed check stops the process that runs it.
function(run_coverage_check name expected_error)
    set(script "${test_root}/${name}.cmake")
    string(JOIN " " check_arguments ${ARGN})
    file(WRITE "${script}"
        "cmake_minimum_required(VERSION 3.26...4.3)\n"
        "include(\"${helper}\")\n"
        "_isaacsim_check_install_audit_coverage(${check_arguments})\n"
    )
    if(expected_error)
        isaacsim_test_expect_failure("${name}" "${expected_error}" COMMAND "${CMAKE_COMMAND}" -P "${script}")
        return()
    endif()
    execute_process(COMMAND "${CMAKE_COMMAND}" -P "${script}"
        RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE error)
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "${name}: expected the check to pass: ${output}${error}")
    endif()
endfunction()

# The group and C++ prefix of every check, except the one that leaves out the prefix.
set(group PACKAGE_GROUP example CPP_PREFIX /cpp)
run_coverage_check(all-audited "" ${group}
    CPP_BINARIES lib/libmodule.so lib/libruntime.so
    PYTHON_PREFIX /python PYTHON_BINARIES isaacsim/example/bindings/_bindings.so
    AUDITED /cpp/lib/libmodule.so /cpp/lib/libruntime.so /python/isaacsim/example/bindings/_bindings.so
)
run_coverage_check(nothing-expected "" ${group} AUDITED /cpp/lib/libother.so)
run_coverage_check(nothing-audited "did not check /cpp/lib/libmodule\\.so" ${group} CPP_BINARIES lib/libmodule.so)
run_coverage_check(cpp-binary-missed "did not check /cpp/lib/libruntime\\.so" ${group}
    CPP_BINARIES lib/libmodule.so lib/libruntime.so
    AUDITED /cpp/lib/libmodule.so /python/lib/libruntime.so
)
# A binding audited at the same relative path under the C++ prefix was not audited where the Python package has it.
run_coverage_check(python-binary-missed "did not check /python/isaacsim/example/bindings/_bindings\\.so" ${group}
    CPP_BINARIES lib/libmodule.so
    PYTHON_PREFIX /python PYTHON_BINARIES isaacsim/example/bindings/_bindings.so
    AUDITED /cpp/lib/libmodule.so /cpp/isaacsim/example/bindings/_bindings.so
)
# A group without a Python package expects no Python binaries.
run_coverage_check(python-disabled "" ${group} CPP_BINARIES lib/libmodule.so AUDITED /cpp/lib/libmodule.so)
run_coverage_check(python-prefix-missing "requires PYTHON_PREFIX with PYTHON_BINARIES" ${group}
    PYTHON_BINARIES isaacsim/example/bindings/_bindings.so
)
run_coverage_check(unknown-argument "received unknown arguments: BOGUS" ${group} BOGUS AUDITED /cpp/lib/libmodule.so)
run_coverage_check(cpp-prefix-missing "requires PACKAGE_GROUP and CPP_PREFIX"
    PACKAGE_GROUP example CPP_BINARIES lib/libmodule.so
)
file(REMOVE_RECURSE "${test_root}")
