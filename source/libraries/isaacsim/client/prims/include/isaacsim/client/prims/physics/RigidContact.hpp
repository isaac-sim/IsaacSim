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

#pragma once

#include <isaacsim/client/prims/Export.h>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace physics
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

/**
 * @struct RawContactData
 * @brief Contact records of the bodies of a RigidContact, as the physics engine reports them.
 * @details The record arrays hold one row per contact record and are shared by all bodies; @c counts and
 * @c startIndices give the records of body @c i as the rows @c [startIndices[i], startIndices[i] + counts[i]). The
 * engine keeps at most @c capacity records, which is its default capacity: records past it are dropped, and @c counts
 * and @c startIndices describe only the records that were kept, so a range never leaves the arrays. A read that fills
 * the arrays may therefore have dropped contacts.
 *
 * Every engine reports the records in one convention: a force is not negative, a normal is along the force that the
 * other body exerts on this one (so @c force * @c normal is the normal force on the body, which summed over a body's
 * records is its net contact force when there is no friction), and a
 * separation is negative for a penetration. Forces are not scaled by the physics step. @c counts and @c startIndices
 * are int32 and @c otherActorIds is int64 on PhysX, and uint32 and uint64 on Newton. An other-actor identifier is
 * engine-defined: it is not stable across engines, and there is no lookup from it to a path.
 */
struct ISAACSIM_CLIENT_PRIMS_API RawContactData
{
    array::Array forces; ///< Contact forces, shape @c (C, 1).
    array::Array points; ///< Contact points in world coordinates, shape @c (C, 3).
    array::Array normals; ///< Contact normals in world coordinates, shape @c (C, 3).
    array::Array separations; ///< Signed separations of the contacts, shape @c (C, 1).
    array::Array counts; ///< Number of records of each body, shape @c (N,).
    array::Array startIndices; ///< First record of each body, shape @c (N,).
    array::Array otherActorIds; ///< Identifier of the actor each record touches, shape @c (C,).
    int64_t capacity = 0; ///< Number of record rows the engine retains, @c C.

    /**
     * @brief Whether the records fill the capacity, so contacts may have been dropped.
     * @details It is a hint, not an exact count: a body set that fits exactly also reads true, and the engine's own
     * required-record count is not exposed. It reads @c counts on the host, which waits for the device when the data
     * is on one, so call it when the answer is needed and not on every read.
     *
     * @return True if the counts add up to at least the capacity.
     */
    bool isSaturated() const;
};

// TODO: Pass a custom record capacity (`max-contact-data-count`) and contact filters (`filter-patterns`) to
// the physics engine. The engine factories already accept both as view-creation options, but `IData::read` carries no
// options and `PhysicsContext` creates its views without them (and caches them by engine, entity and paths), so this
// class reads the engine's default view. Decide where the options travel (a read option, a context option, or the
// contact sensor's own view configured from its USD schema) when the contact sensor is added.

/**
 * @class RigidContact
 * @brief Net contact forces and contact records of one or more rigid bodies.
 * @details The wrapper reads contact data through its context.
 *
 * The engine decides which bodies report contacts: on PhysX each body needs the @c PhysxContactReportAPI schema, which
 * @c apply adds, and Newton takes any rigid body. The engine creates the contact view with its default configuration,
 * so the record capacity is the engine's default and no contact filters apply; a contact sensor that needs others
 * configures its own view.
 *
 * Like the other physics wrappers, the class can be created over any context and at any time: the constructor only
 * resolves the paths, so a wrapper made before the simulation exists, or over a stage, is valid, and @c apply can set
 * up the bodies there. Contact reads require the context to supply the bodies' contact data.
 *
 * Paths may contain regular expressions; the constructor resolves them against the context. A read at every simulation
 * step allocates new arrays, because the engine's own buffers are copied before the next read can overwrite them.
 */
class ISAACSIM_CLIENT_PRIMS_API RigidContact : public isaacsim::client::prims::Xform
{
public:
    /**
     * @brief Construct a RigidContact wrapper over existing prims, without modifying them.
     * @details The physics engine is not asked, so the wrapper can be created before a simulation exists.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if a path does not correspond to an existing prim.
     */
    RigidContact(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~RigidContact() override = default;

    /** @brief Physics wrappers set up existing prims with @c apply instead; define prims through @c
     * isaacsim::client::prims. */
    static void define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths) = delete;

    /**
     * @brief Apply the @c PhysxContactReportAPI schema to existing prims and wrap them.
     * @details PhysX reports contacts only for bodies with that schema; Newton ignores it.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths   Single path string or list of path strings. May include regular
     *                    expressions that are expanded against the context.
     * @return Wrapper over the prims.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if a path does not correspond to an existing prim.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot apply the schema.
     */
    static RigidContact apply(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details A prim matches when it is @c Xformable and has the @c PhysxContactReportAPI schema applied.
     *          @c apply applies that schema, so a @c false flag means the prim does not report contacts on PhysX yet,
     *          not that it cannot be wrapped. Newton reports the contacts of any rigid body.
     *          The paths are resolved against the context before being checked.
     *          Since this method is static, the returned array is always allocated on the CPU.
     * @param[in] context Simulation context the prims are checked in.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per resolved prim.
     * @throws std::runtime_error if the given paths do not correspond to existing prims.
     */
    static array::Array areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Get the net contact force on each wrapped body.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return World-frame net contact forces, shape @c (N, 3), in new storage.
     * @throws std::runtime_error if the context does not report the bodies' contacts.
     * @throws isaacsim::common::interfaces::StatusError if the context otherwise fails to read contact data.
     */
    array::Array getNetContactForces(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the contact records of all wrapped bodies.
     * @details The records are shared by all bodies, so there is no index selection; use @c RawContactData::counts and
     * @c RawContactData::startIndices to find those of one body. A remote context, such as
     * isaacsim::context::remote::RemoteContext, does not serve them, as the protocol cannot carry them. During a run
     * the read fails with StatusCode::eNotSupported where the host reads them from its engine, and with
     * StatusCode::ePreconditionFailed and the `simulation_running` detail where physics runs in another process than
     * the host's; otherwise it fails as contacts the context does not report. Read them through a local context in the
     * process that runs physics.
     * @return The contact records, in new storage.
     * @throws std::runtime_error if the context does not report the bodies' contacts, or the
     *         context returns an unexpected number of arrays.
     * @throws isaacsim::common::interfaces::StatusError if the context otherwise fails to read contact data.
     */
    RawContactData getRawContactData() const;

private:
    /**
     * @brief Run a read, reporting a context that does not serve contacts as a runtime error.
     * @param[in] name Attribute the read asks for.
     * @param[in] read Callable that reads from the context.
     */
    template <class Read>
    auto _read(const char* name, Read&& read) const -> decltype(read());
};

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
