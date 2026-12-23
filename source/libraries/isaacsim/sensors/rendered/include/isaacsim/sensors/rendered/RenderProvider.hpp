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

/**
 * @file
 * @brief Declares makeRenderProvider(), which creates the provider that renders sensors, such as cameras, lidars and
 * radars, for a sensor participant.
 */

#pragma once

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/sensors/interfaces/SensorProvider.hpp>
#include <isaacsim/sensors/rendered/Export.h>

#include <string>

namespace isaacsim
{
namespace sensors
{
namespace rendered
{

/**
 * @brief Creates a provider that renders sensors with a renderer library, ready to hand to a sensor participant.
 *
 * @details The provider is the ovsensors OVRTX provider (`ovsensors_provider_ovrtx`), which renders through any library
 * that implements the OVRTX C ABI: OVRTX, OpenGL and Vulkan. Run it under its renderer's ID, such as
 * isaacsim::rendering::full::rtx::g_kRendererId: a product's `isaac:sensor:provider` token selects the provider that
 * renders it. A product without a token is not served.
 *
 * The renderer decides which RenderVars it produces: a RenderVar it does not produce, such as a normals image on a
 * rasterizer, publishes invalid frames, and the participant reports once per sensor that the output is missing.
 *
 * Each RenderVar of a product publishes the output its `sourceName` names, and the participant discovers the
 * products on the stage. Its sensors observe the physics bodies
 * (SensorProvider::observesPhysicsBodies).
 *
 * The library stays loaded for the rest of the process, as a renderer participant's does: a renderer registers handlers
 * that run when the process exits. On Linux, a library that implements the OVRTX C ABI at another major or minor
 * version than the provider requires is released instead: ovsensors refuses it before it creates a renderer. The
 * renderer is created with its default configuration: settings of a renderer configuration, such as OpenGL's shading
 * options, do not reach it.
 *
 * @param[in] library Absolute path of a library that implements the OVRTX C ABI.
 * @return The provider in its handle, which destroys it unless the caller hands it to a participant; or
 * StatusCode::eInvalidArgument for a relative path, a path with a NUL character, a library that cannot be loaded, or a
 * path that ovsensors refuses as INVALID_ARGUMENT; or StatusCode::eInternalError for any other ovsensors failure, such
 * as over a library that implements another OVRTX version or a renderer that fails to start. The message of a failed
 * creation names the ovsensors status. For INTERNAL, it adds what the library reports: that it does not implement the
 * OVRTX C ABI, or the OVRTX version it implements and its renderer's last error, if any. The message names that error
 * as the creation's cause only when the creation changed it.
 */
ISAACSIM_SENSORS_RENDERED_API common::interfaces::Result<sensors::interfaces::SensorProviderHandle> makeRenderProvider(
    const std::string& library);

} // namespace rendered
} // namespace sensors
} // namespace isaacsim
