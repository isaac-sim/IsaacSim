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

// Thin nanobind control surface for the ovphysx backend. The data hot path stays
// in C++ (the tensor EntityView subclasses registered by activate()); this module
// only exposes lifecycle + a few USD-free queries.

#include "isaacsim/physics_engines/physx/Backend.hpp"

#include <nanobind/nanobind.h>

namespace nb = nanobind;

NB_MODULE(_bindings, m)
{
    namespace ov = isaacsim::physics_engines::physx;

    m.doc() = "Control the OvPhysX simulation backend.";

    m.def("activate", &ov::activate, R"doc(Create and register the OvPhysX simulation backend.

Registers the bundled USD schemas process-wide, creates the backend, registers it with the physics manager, and
registers its tensor entity factories. Calling this function while the backend is active has no effect. Errors are
logged instead of raised.

Schema registration cannot be undone. Call this function before anything in the process reads USD schema
definitions: USD ignores schema plug-ins registered after its first read, and activation fails if ovstage has already
read them. If another USD consumer read the schemas first, that cannot be detected, and activation can still report
success while the bundled schemas never resolve.

Returns:
    True if activation completed or the backend was already active, False if activation failed.
)doc");
    m.def("shutdown", &ov::shutdown, R"doc(Unregister and release the OvPhysX simulation backend.

The engine is destroyed when the last physics call that uses it returns and the last Physics
participant that used it is destroyed. Calling this function while the backend is inactive has no effect.
)doc");
    m.def(
        "set_suppress_readback", [](bool enable) { ov::setSuppressReadback(enable); }, nb::arg("enable"),
        R"doc(Enable or disable PhysX Direct GPU operation without host readback.

The setting is process-wide. A scene reads it when it is created, and tensor views follow the value recorded when the
stage is attached, so set it before attaching the stage.

Args:
    enable: True to suppress readback and enable the PhysX Direct GPU API, False to allow readback.
)doc");
    m.def("get_suppress_readback", &ov::isSuppressReadbackEnabled,
          R"doc(Get the readback-suppression value last set through this backend.

A scene keeps the value it read when it was created, so this does not describe an attached scene.

Returns:
    The value last passed to set_suppress_readback, or False if it has never been set.
)doc");
    m.def(
        "set_tensor_device_ordinal", [](int ordinal) { ov::setTensorDeviceOrdinal(ordinal); }, nb::arg("ordinal"),
        R"doc(Set the device holding backend tensors.

Entity views read this value on each access, so it can be set after the views exist. It does not place
every field there: a view that the engine creates returns fields without a DirectGPU read path in host
memory, and the views of isaacsim.physics.manager copy those fields to this device.

Args:
    ordinal: CUDA device ordinal, or -1 for host memory.
)doc");
    m.def("get_tensor_device_ordinal", &ov::getTensorDeviceOrdinal, R"doc(Return the device holding backend tensors.

Returns:
    The ordinal passed to ``set_tensor_device_ordinal``, or -1 for host memory when none was set.
)doc");
}
