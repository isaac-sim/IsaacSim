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
    NAME isaacsim_viewports
    MODULES
        isaacsim.viewports
        isaacsim.viewports.video
        isaacsim.viewports.presentation
        isaacsim.viewports.authoring
        isaacsim.viewports.manager
        isaacsim.viewports.visualizers
        isaacsim.viewports.adapters
)

isaacsim_add_group_dependency(GROUP isaacsim_viewports DEPENDS_ON isaacsim_common)
# isaacsim.viewports.adapters: RenderProductSource writes navigated camera poses with isaacsim.client.prims.Xform.
isaacsim_add_group_dependency(GROUP isaacsim_viewports DEPENDS_ON isaacsim_client)
# isaacsim.viewports.adapters: SensorOutputSource reads camera sensor frames with isaacsim.sensors.outputs.
isaacsim_add_group_dependency(GROUP isaacsim_viewports DEPENDS_ON isaacsim_sensors_outputs)

isaacsim_add_python_module(NAME isaacsim.viewports REQUIRES_BINDINGS)

add_subdirectory(manager)
add_subdirectory(authoring)
add_subdirectory(presentation)
add_subdirectory(video)
add_subdirectory(visualizers)
add_subdirectory(adapters)

# Notices for redistributed codecs, transport, and their native dependencies.
set(viewport_native_notices
    libdatachannel-0.23.2-LICENSE.txt
    libjpeg-turbo-3.2.0-LICENSE.txt
    libjuice-b509b6c1f90e-LICENSE.txt
    libpng-1.6.59-LICENSE.txt
    libsrtp2-2.8.1-LICENSE.txt
    libvpx-1.17.0-LICENSE.txt
    libzlib-1.4-LICENSE.txt
    nlohmann_json-3.12.0-LICENSE.txt
    nv-codec-headers-13.0.19.0-LICENSE.txt
    openssl-3.5.10-LICENSE.txt
    picohash-libjuice-b509b6c1f90e-LICENSE.txt
    plog-1.1.10-LICENSE.txt
    usrsctp-fec583d54493-LICENSE.txt
)
foreach(notice IN LISTS viewport_native_notices)
    isaacsim_add_notice(GROUP isaacsim_viewports RUNTIME PYTHON
        FILE "${ISAACSIM_LIBRARIES_DIR}/licenses/${notice}")
endforeach()
