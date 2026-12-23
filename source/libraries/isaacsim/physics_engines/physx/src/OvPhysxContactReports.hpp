// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/physics/registration/simulator/ContactEvent.hpp>
#include <ovphysx/ovphysx_types.h>
#include <ovstage/ovstage_api/ovstage_api_types.h>

#include <cstdint>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{
namespace details
{

/** @brief Contact events, contact points, and friction anchors read for one completed step. */
struct ContactReport
{
    isaacsim::physics::registration::ContactEventHeaderVector headers; ///< One header per contact event.
    isaacsim::physics::registration::ContactDataVector points; ///< Contact points referenced by the headers.
    isaacsim::physics::registration::FrictionAnchorsDataVector anchors; ///< Friction anchors referenced by the headers.
};

/**
 * @brief Reads the completed step's contact report from ovphysx into owned vectors.
 * @param[in] handle ovphysx instance handle.
 * @param[in] stage Attached Stage used to resolve prim paths; nullptr yields an empty report.
 * @param[in] stageId Stage id written into each contact event header.
 * @return The contact report; empty when @p stage is nullptr.
 * @throws std::runtime_error If the Stage has no path dictionary, the contact-report attribute names cannot be
 *         interned in it, an ovphysx query or read fails, or ovphysx returns malformed contact-report data.
 */
ContactReport readContactReport(ovphysx_instance_handle_t handle, ovstage_instance_t* stage, int64_t stageId);

} // namespace details
} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
