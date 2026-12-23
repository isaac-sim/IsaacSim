// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "isaacsim/common/cuda/CudaRuntime.hpp"
#include "isaacsim/common/cuda/ToolkitLibrary.hpp"

#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <filesystem>
#include <string>
#include <vector>

namespace nb = nanobind;
using namespace nb::literals;
using namespace isaacsim::common::cuda;

namespace
{

CudaRuntime& getRuntime()
{
    return CudaRuntime::getInstance(/*throwIfInvalid=*/false);
}

} // namespace

NB_MODULE(_bindings, module)
{
    module.doc() = "CUDA driver availability, device queries, and CUDA Toolkit library resolution.";

    nb::enum_<ToolkitLibrary>(module, "ToolkitLibrary", "CUDA Toolkit libraries that components load at runtime.")
        .value("RUNTIME", ToolkitLibrary::eRuntime, "The CUDA runtime, overridden by ``ISAACSIM_CUDART_LIBRARY``.")
        .value("NVJPEG", ToolkitLibrary::eNvJpeg, "The nvJPEG codec, overridden by ``ISAACSIM_NVJPEG_LIBRARY``.");

    module.def(
        "is_available", [] { return getRuntime().isLoaded(); }, nb::call_guard<nb::gil_scoped_release>(),
        R"doc(Return whether the CUDA driver loaded and initialized.

Returns:
    ``True`` if the CUDA driver is usable, ``False`` otherwise.

Example:

.. code-block:: python

    >>> from isaacsim.common.cuda import is_available

    >>> is_available()  # doctest: +NO_CHECK
    True
)doc");
    module.def(
        "get_device_count", [] { return getRuntime().getDeviceCount(); }, nb::call_guard<nb::gil_scoped_release>(),
        R"doc(Return the number of CUDA devices.

Returns:
    The device count, or 0 when the CUDA driver is unavailable or the query fails.

Example:

.. code-block:: python

    >>> from isaacsim.common.cuda import get_device_count

    >>> get_device_count()  # doctest: +NO_CHECK
    1
)doc");
    module.def(
        "find_device", [](const std::string& pciBusId) { return getRuntime().findDevice(pciBusId); }, "pci_bus_id"_a,
        nb::call_guard<nb::gil_scoped_release>(),
        R"doc(Return the device ordinal at a PCI bus identifier.

Args:
    pci_bus_id: Identifier in ``[domain]:[bus]:[device].[function]`` form, as NVML reports it.

Returns:
    The device ordinal, or ``None`` when the CUDA driver is unavailable or no device matches.

Example:

.. code-block:: python

    >>> from isaacsim.common.cuda import find_device

    >>> find_device("00000000:01:00.0")  # doctest: +NO_CHECK
    0
)doc");
    module.def(
        "is_integrated_device", [](int device) { return getRuntime().isIntegratedDevice(device); }, "device"_a,
        nb::call_guard<nb::gil_scoped_release>(),
        R"doc(Return whether a device is integrated with, and shares, host memory.

Args:
    device: Device ordinal.

Returns:
    Whether the device is integrated, or ``None`` when the CUDA driver is unavailable or the query fails,
    for example for an ordinal with no device.

Example:

.. code-block:: python

    >>> from isaacsim.common.cuda import is_integrated_device

    >>> is_integrated_device(0)  # doctest: +NO_CHECK
    False
)doc");
    module.def(
        "_get_toolkit_library_candidates",
        [](ToolkitLibrary library, const std::vector<std::string>& discovered)
        {
            std::vector<std::filesystem::path> paths;
            paths.reserve(discovered.size());
            for (const auto& path : discovered)
            {
                paths.push_back(std::filesystem::u8path(path));
            }
            std::vector<std::string> candidates;
            for (const auto& candidate : getToolkitLibraryCandidates(library, paths))
            {
                candidates.push_back(candidate.u8string());
            }
            return candidates;
        },
        "library"_a, "discovered"_a,
        "Return the override, ``discovered``, and the platform file names for a CUDA Toolkit library.");
}
