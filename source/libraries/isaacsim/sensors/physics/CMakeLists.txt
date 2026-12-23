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

include(IsaacSimOvsensors)
isaacsim_find_ovsensors(isaacsim_sensors_physics)

isaacsim_add_group(
    NAME isaacsim_sensors_physics
    MODULES
        isaacsim.sensors.physics.sensor
        isaacsim.sensors.physics.providers
)

# The sensors read rigid bodies through the client APIs, so the group needs neither the physics nor the USD SDK. It
# hands its provider to a sensor participant through isaacsim.sensors.interfaces.
foreach(_sensors_dependency IN ITEMS
    isaacsim_common
    isaacsim_client
    isaacsim_sensors_models
    isaacsim_sensors_interfaces
)
    isaacsim_add_group_dependency(
        GROUP isaacsim_sensors_physics
        DEPENDS_ON ${_sensors_dependency}
    )
endforeach()

# The provider first: the sensor module links it, and its Python binding installs the libraries it needs.
add_subdirectory(providers)
add_subdirectory(sensor)
