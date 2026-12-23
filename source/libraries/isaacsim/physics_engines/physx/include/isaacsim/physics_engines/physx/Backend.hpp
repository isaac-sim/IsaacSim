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
 * @brief Declares lifecycle and configuration functions for the ovphysx simulation backend.
 */

#pragma once

#include "isaacsim/physics_engines/physx/Export.h"

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{

/**
 * @brief Activates the process-wide ovphysx simulation backend.
 *
 * Registers the bundled USD schema plug-in paths with the process-wide USD schema registry, creates an ovphysx
 * adapter, registers it with the physics manager, and registers the tensor simulation-view factory. Calling this
 * function while the backend is active has no effect and succeeds. Errors are logged and reported through the return
 * value; no exception reaches the caller.
 *
 * @return `true` if activation completed or the backend was already active; `false` if activation did not complete,
 *         for example because the schema resources are missing or schema registration failed.
 *
 * @note Schema registration is process-wide and cannot be undone. Call this function before anything in the process
 *       reads USD schema definitions: USD ignores schema plug-ins registered after its first read, and activation
 *       fails if ovstage has already read them. If another USD consumer read the schemas first, that cannot be
 *       detected: activation can still report success while the bundled schemas never resolve.
 *
 * @warning A failure after manager or tensor registration begins may leave partially registered process-wide state.
 *          A `false` return therefore does not guarantee that every activation side effect was rolled back.
 */
ISAACSIM_PHYSICS_ENGINES_PHYSX_API bool activate();

/**
 * @brief Shuts down the process-wide ovphysx simulation backend.
 *
 * Unregisters the tensor simulation-view factory and physics adapter, then releases the adapter. The engine is
 * destroyed when its last owner releases it: a physics manager call or scene query in progress keeps it until it
 * returns, and a Physics participant that used it keeps it until the participant is destroyed, also after it closes.
 * Until then a call through function tables taken before (registration::getSimulationEntries()) still reaches it.
 * After it, such a call finds nothing attached and no hits. A close() through those tables that overlaps the
 * destruction on another thread can return before the engine has detached the stage, so free a stage only after every
 * call through those tables has returned. Calling this function while the backend is inactive has no effect.
 *
 * @note At interpreter exit, the process that imported the Python module calls this function. A C++ host that calls
 *       activate() must call it before the process exits: OvPhysX ends the process from its own exit handler, before
 *       static destructors run, so without it the engine is never released.
 */
ISAACSIM_PHYSICS_ENGINES_PHYSX_API void shutdown();

/**
 * @brief Sets whether PhysX readback is suppressed for subsequently created scenes.
 *
 * Updates the process-wide `/physics/suppressReadback` setting, which controls the PhysX Direct GPU API. The ovphysx
 * backend reads the setting when it creates or recreates a scene, and records the value when a stage is attached to
 * decide whether tensor views use the Direct GPU paths, so callers must set the value before attaching the stage.
 *
 * @param[in] enable `true` to suppress readback and enable the PhysX Direct GPU API; `false` to allow readback.
 */
ISAACSIM_PHYSICS_ENGINES_PHYSX_API void setSuppressReadback(bool enable);

/**
 * @brief Gets the last readback-suppression value set through this backend.
 *
 * Existing scenes keep the value they read when they were created. This function reports the last setting
 * passed to @ref setSuppressReadback, or `false` if it was never set.
 *
 * @return The value last passed to @ref setSuppressReadback, or `false` if the setter has not been called.
 */
ISAACSIM_PHYSICS_ENGINES_PHYSX_API bool isSuppressReadbackEnabled();

/**
 * @brief Declares the device used by this backend's CUDA tensor views.
 *
 * ovphysx exposes no query for the device its scene selected, so the caller that configured the tensor device
 * states it here. Entity views report this value, and they read it on each access, so a caller that only learns
 * the device once stepping has begun may set it after its views exist. The declared device is not a guarantee that
 * every field returned by a view resides there; fields without a DirectGPU read path default to host memory.
 *
 * @param[in] ordinal CUDA device ordinal, or `-1` for host memory.
 */
ISAACSIM_PHYSICS_ENGINES_PHYSX_API void setTensorDeviceOrdinal(int ordinal);

/**
 * @brief Gets the declared tensor-device ordinal.
 *
 * @return The ordinal passed to @ref setTensorDeviceOrdinal, or `-1` when none was declared.
 */
ISAACSIM_PHYSICS_ENGINES_PHYSX_API int getTensorDeviceOrdinal();

} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
