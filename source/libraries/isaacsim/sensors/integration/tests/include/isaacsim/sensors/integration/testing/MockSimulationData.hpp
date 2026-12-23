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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/models/RigidBodyState.hpp>
#include <isaacsim/sensors/models/RigidBodyStates.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <new>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace integration
{
namespace testing
{
using isaacsim::sensors::interfaces::Sample;
using isaacsim::sensors::interfaces::SampleTensor;
using isaacsim::sensors::interfaces::Sensor;
using isaacsim::sensors::interfaces::SensorModel;
using isaacsim::sensors::interfaces::SensorSpec;

using isaacsim::sensors::models::RigidBodyState;

/** @brief One read that a MockSimulationData served. */
struct RecordedRead
{
    std::string attribute; ///< Name of the attribute that was read.
    std::vector<std::string> paths; ///< Paths that the read covered.
};

/**
 * @brief A read-only simulation data context over scripted rigid-body state.
 * @details A test can change a body between steps through state(), make reads fail, and inspect the reads served.
 */
class MockSimulationData final : public common::interfaces::IContext, public common::interfaces::IData
{
public:
    using Status = common::interfaces::Status;
    using StatusCode = common::interfaces::StatusCode;

    /**
     * @brief Declares the rigid body that a sensor prim is mounted on.
     *
     * @param[in] sensorPrimPath Path of the sensor prim. Its parent prim is the rigid body.
     * @param[in] state State that the engine reports for the body.
     * @return The path of the rigid body.
     */
    std::string addBody(const std::string& sensorPrimPath, const RigidBodyState& state = {})
    {
        std::string body = bodyPathOf(sensorPrimPath);
        bodies[body] = state;
        return body;
    }

    /**
     * @brief Gets the state that the engine reports for the body of a sensor prim.
     *
     * @param[in] sensorPrimPath Path of the sensor prim.
     * @return A reference to the state. A test can change it.
     * @throws std::out_of_range if no body was declared for the sensor prim.
     */
    RigidBodyState& state(const std::string& sensorPrimPath)
    {
        return bodies.at(bodyPathOf(sensorPrimPath));
    }

    /**
     * @brief Makes reads that include the body of a sensor prim fail, or work again.
     *
     * @param[in] sensorPrimPath Path of the sensor prim.
     * @param[in] failing True to make reads fail. False to make them work.
     */
    void setFailing(const std::string& sensorPrimPath, bool failing = true)
    {
        const std::string body = bodyPathOf(sensorPrimPath);
        if (failing)
        {
            failingBodies.insert(body);
        }
        else
        {
            failingBodies.erase(body);
        }
    }

    /**
     * @brief Authors an integer attribute on a prim.
     * @details A prim attribute that is not authored reads as missing, as it does on OVStage.
     *
     * @param[in] path Path of the prim.
     * @param[in] attribute Name of the attribute.
     * @param[in] value Value of the attribute.
     */
    void setAttribute(const std::string& path, const std::string& attribute, int value)
    {
        authored.insert_or_assign(
            std::make_pair(path, attribute), common::array::Array(std::vector<std::int32_t>{ value }));
    }

    /**
     * @brief Authors a numeric attribute on a prim, for example `xform:local:translation`.
     *
     * @param[in] path Path of the prim.
     * @param[in] attribute Name of the attribute.
     * @param[in] values Values of the attribute.
     */
    void setAttribute(const std::string& path, const std::string& attribute, std::vector<double> values)
    {
        authored.insert_or_assign(std::make_pair(path, attribute), common::array::Array(std::move(values)));
    }

    /**
     * @brief Sets the parent that the context reports for a prim, in place of the one that its path names.
     *
     * @param[in] sensorPrimPath Path of the prim.
     * @param[in] parentPath Path of the parent to report.
     */
    void setParent(const std::string& sensorPrimPath, const std::string& parentPath)
    {
        parentOverrides.insert_or_assign(sensorPrimPath, parentPath);
    }

    /**
     * @brief Sets the API schemas that the context reports a prim applies, as `usd-schemas`.
     *
     * @param[in] primPath Path of the prim.
     * @param[in] schemas The applied schemas.
     */
    void setAppliedSchemas(const std::string& primPath, std::vector<std::string> schemas)
    {
        appliedSchemas.insert_or_assign(primPath, std::move(schemas));
    }

    /**
     * @brief Sets the API schema names that the context reports a prim authors, registered or not, as
     * `usd-metadata:apiSchemas`.
     *
     * @param[in] primPath Path of the prim.
     * @param[in] schemas The authored schema names.
     */
    void setAuthoredSchemas(const std::string& primPath, std::vector<std::string> schemas)
    {
        authoredSchemas.insert_or_assign(primPath, std::move(schemas));
    }

    /**
     * @brief Gets the parent prim path of a sensor prim path.
     *
     * @param[in] sensorPrimPath Path of the sensor prim.
     * @return The path of the parent prim.
     */
    static std::string bodyPathOf(const std::string& sensorPrimPath)
    {
        return sensorPrimPath.substr(0, sensorPrimPath.find_last_of('/'));
    }

    /**
     * @brief Serves a read of an attribute.
     * @details The call records the read. An attribute that setAttribute() authored on a single path returns the
     * authored value. The attribute "usd-prim-type" returns an empty type for every path, and "usd-parent" returns
     * the parent of each path. The attributes "usd-schemas" and "usd-metadata:apiSchemas" return the applied and
     * authored schemas respectively. Declared bodies supply packed poses (xyz + xyzw), packed linear and angular
     * accelerations, and separate three-component linear and angular velocity columns.
     *
     * @param[in] query Query that selects the paths.
     * @param[in] attribute Name of the attribute.
     * @param[in] timestamp Ignored.
     * @return The values, or a failed status. The status is an absence (eInvalidArgument with the absence detail) for
     * an unknown attribute or a missing body. It is
     * ePreconditionFailed if no engine is running. It is eInternalError for a body that setFailing() marked.
     * @throws std::bad_alloc if throwBadAlloc is true and a state read reaches the data.
     */
    common::interfaces::Result<common::interfaces::Values> read(
        const common::interfaces::Query& query,
        std::string_view attribute,
        std::optional<common::interfaces::Timestamp> timestamp) const override
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            ++m_dataCalls;
        }
        return _serve(query, attribute, timestamp);
    }

private:
    // Serves read(), and each column of readBatch(), without counting a data call.
    common::interfaces::Result<common::interfaces::Values> _serve(const common::interfaces::Query& query,
                                                                  std::string_view attribute,
                                                                  std::optional<common::interfaces::Timestamp>) const
    {
        auto selected = common::interfaces::details::QueryAccess::requirePathList(query);
        if (!selected)
        {
            return common::interfaces::Unexpected(selected.getError());
        }
        const std::vector<std::string>& paths = selected.getValue();
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_reads.push_back({ std::string(attribute), paths });
        }
        if (paths.size() == 1)
        {
            const auto found = authored.find({ paths.front(), std::string(attribute) });
            if (found != authored.end())
            {
                return common::interfaces::Values(found->second);
            }
        }
        if (attribute == "usd-parent")
        {
            // The mock holds no stage, so it answers as a stage does: by the path of each prim, unless a test set it.
            common::interfaces::Values::StringList parents;
            for (const std::string& path : paths)
            {
                const auto set = parentOverrides.find(path);
                const std::string parent = set != parentOverrides.end() ? set->second : _parentOfPath(path);
                if (parent.empty())
                {
                    return _fail(StatusCode::eNotFound, "no prim at '" + path + "'");
                }
                parents.push_back(parent);
            }
            return common::interfaces::Values(std::move(parents));
        }
        if (attribute == "usd-schemas" && !schemasFailure.empty())
        {
            return _fail(StatusCode::eInternalError, schemasFailure);
        }
        if (attribute == "usd-schemas" || attribute == "usd-metadata:apiSchemas")
        {
            // One list per prim, as a stage reports it. A known prim without registered schemas lists none, and one
            // that authors no schema has no metadata attribute; a prim the mock does not know is absent.
            const bool registered = attribute == "usd-schemas";
            const auto& lists = registered ? appliedSchemas : authoredSchemas;
            common::interfaces::Values::NestedStringList schemas;
            for (const std::string& path : paths)
            {
                const auto set = lists.find(path);
                if (set != lists.end())
                {
                    schemas.push_back(set->second);
                    continue;
                }
                if (!_knows(path))
                {
                    return common::interfaces::Unexpected(common::interfaces::details::makeAbsent(
                        path, common::interfaces::details::Absence::ePrim, "no prim at '" + path + "'"));
                }
                if (!registered)
                {
                    return _absent({ path }, "the prim authors no schema");
                }
                schemas.emplace_back();
            }
            return common::interfaces::Values(std::move(schemas));
        }
        if (attribute == "usd-prim-type")
        {
            // Every path is a prim of an unspecified type; the wrapped paths must all exist.
            return common::interfaces::Values(common::interfaces::Values::StringList(paths.size()));
        }
        const std::string_view name = attribute;
        if (name != "rigid-body:transforms" && name != "physics:velocity" && name != "physics:angularVelocity" &&
            name != "accelerations")
        {
            return _absent(paths, "unknown attribute");
        }
        if (!engineRunning)
        {
            return _fail(StatusCode::ePreconditionFailed, "no physics engine is running");
        }
        for (const std::string& path : paths)
        {
            if (bodies.find(path) == bodies.end())
            {
                return _absent({ path }, "no rigid body at " + path);
            }
        }
        if (name == "accelerations" && !reportAccelerations)
        {
            return _absent(paths, "the engine does not report accelerations");
        }
        if (throwBadAlloc)
        {
            throw std::bad_alloc();
        }
        for (const std::string& path : paths)
        {
            if (failingBodies.count(path) != 0)
            {
                return _fail(StatusCode::eInternalError,
                             failureMessage.empty() ? "body " + path + " unreadable" : failureMessage);
            }
        }
        std::vector<double> rows;
        for (const std::string& path : paths)
        {
            const RigidBodyState& body = bodies.at(path);
            if (name == "rigid-body:transforms")
            {
                rows.insert(rows.end(), { 0.0, 0.0, 0.0 });
                {
                    const std::vector<double> values = body.orientation.flatten().get<std::vector<double>>();
                    rows.insert(rows.end(), values.begin(), values.end());
                }
            }
            else if (name == "accelerations")
            {
                {
                    const std::vector<double> values = body.linearAcceleration.flatten().get<std::vector<double>>();
                    rows.insert(rows.end(), values.begin(), values.end());
                }
                rows.insert(rows.end(), { 0.0, 0.0, 0.0 });
            }
            else
            {
                constexpr double radiansToDegrees = 57.29577951308232;
                const auto values =
                    (name == "physics:velocity" ? body.linearVelocity : body.angularVelocity * radiansToDegrees)
                        .flatten()
                        .get<std::vector<double>>();
                rows.insert(rows.end(), values.begin(), values.end());
            }
        }
        if (name == "rigid-body:transforms")
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            ++m_transformReads;
            m_lastTransformPaths = paths.size();
        }
        const auto count = static_cast<int64_t>(paths.size());
        if (name == "accelerations" && splitAccelerations)
        {
            return common::interfaces::Values(
                common::array::Array(std::move(rows)).reshape(common::array::Shape({ count, 2, 3 })));
        }
        const int64_t width = name == "rigid-body:transforms" ? 7 : (name == "accelerations" ? 6 : 3);
        return common::interfaces::Values(
            common::array::Array(std::move(rows)).reshape(common::array::Shape({ count, width })));
    }

public:
    /** @brief Return the requested columns of the scripted state in order, as one data call. */
    common::interfaces::Result<std::vector<common::interfaces::Values>> readBatch(
        const common::interfaces::Query& query,
        const std::vector<std::string>& attributes,
        std::optional<common::interfaces::Timestamp> time = std::nullopt) const override
    {
        const bool derived = derivesPoses && attributes.size() > 1 &&
                             std::find(attributes.begin(), attributes.end(), "rigid-body:transforms") != attributes.end();
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            // A host that derives poses refuses the table, and a remote context then reads each column on its own.
            m_dataCalls += derived ? 1 + attributes.size() : 1;
        }
        if (!batchFailure.empty())
        {
            return _fail(StatusCode::eInternalError, batchFailure);
        }
        std::vector<common::interfaces::Values> columns;
        for (const auto& name : attributes)
        {
            auto value = _serve(query, name, time);
            if (!value)
            {
                return common::interfaces::Unexpected(value.getError());
            }
            columns.push_back(std::move(value).getValue());
        }
        return columns;
    }

    /**
     * @brief Refuses a write.
     *
     * @return A failed status with StatusCode::eNotSupported.
     */
    common::interfaces::Result<void> write(const common::interfaces::Query&,
                                           std::string_view,
                                           common::interfaces::Values,
                                           std::optional<common::interfaces::Timestamp>) override
    {
        return _fail(StatusCode::eNotSupported, "the mock context is read-only");
    }

    /**
     * @brief Gets the reads served so far.
     *
     * @return The reads, in the order they were served.
     */
    std::vector<RecordedRead> reads() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_reads;
    }

    /**
     * @brief Gets the number of reads served.
     *
     * @return The number of reads of any attribute.
     */
    std::size_t readCount() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_reads.size();
    }

    /**
     * @brief Gets the number of data calls served, each of which a remote context makes as one call to its host.
     *
     * @return The number of read() and readBatch() calls. A batch counts once, whatever its number of attributes,
     * except as derivesPoses describes.
     */
    std::size_t dataCalls() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_dataCalls;
    }

    /**
     * @brief Gets the number of pose reads served.
     *
     * @return The number of served "rigid-body:transforms" reads. A read that covers several bodies counts once.
     */
    std::size_t transformReads() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_transformReads;
    }

    /**
     * @brief Gets the size of the last pose read.
     *
     * @return The number of bodies that the last "rigid-body:transforms" read covered.
     */
    std::size_t lastTransformPaths() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_lastTransformPaths;
    }

    std::map<std::string, RigidBodyState> bodies; ///< The engine's world: each rigid body's path and state.
    std::set<std::string> failingBodies; ///< Bodies whose state reads fail.
    std::map<std::string, std::string> parentOverrides; ///< Parents that setParent() set, by prim path.
    std::map<std::string, std::vector<std::string>> appliedSchemas; ///< Schemas that setAppliedSchemas() set, by path.
    std::map<std::string, std::vector<std::string>> authoredSchemas; ///< Names that setAuthoredSchemas() set, by path.
    std::string schemasFailure; ///< If set, a `usd-schemas` read fails with this message.
    std::map<std::pair<std::string, std::string>, common::array::Array> authored; ///< Authored prim attributes.
    std::string failureMessage; ///< Message of a failing read. If empty, a default message is used.
    bool throwBadAlloc = false; ///< Make state reads throw std::bad_alloc.
    bool engineRunning = true; ///< While false, no body is simulated by an engine.
    bool reportAccelerations = true; ///< While false, the engine reports no accelerations.
    /// While true, dataCalls() counts a batch that holds "rigid-body:transforms" among other attributes as a remote
    /// context makes it when its host derives poses from published transforms: a refused table, then one call per
    /// column.
    bool derivesPoses = false;
    std::string batchFailure; ///< If set, readBatch() fails with eInternalError and this message; read() still serves.
    bool splitAccelerations = false; ///< Serve accelerations as `(N, 2, 3)`, the linear and angular rows, not `(N, 6)`.

private:
    // The parent that a stage reports for a path, or an empty string if the path is not the path of a prim.
    static std::string _parentOfPath(const std::string& path)
    {
        if (path.size() < 2 || path.front() != '/' || path.back() == '/')
        {
            return {};
        }
        const std::size_t slash = path.find_last_of('/');
        return slash == 0 ? "/" : path.substr(0, slash);
    }

    static common::interfaces::Unexpected _fail(StatusCode code, std::string message)
    {
        return common::interfaces::Unexpected(Status{ code, std::move(message), {} });
    }

    /** @brief Whether a prim exists for the mock: one whose schemas a test set, or a sensor prim on a declared body. */
    bool _knows(const std::string& path) const
    {
        return appliedSchemas.count(path) != 0 || authoredSchemas.count(path) != 0 || bodies.count(bodyPathOf(path)) != 0;
    }

    /** @brief The failure of a path-list read whose first listed prim lacks the value. */
    static common::interfaces::Unexpected _absent(const std::vector<std::string>& paths, std::string message)
    {
        return common::interfaces::Unexpected(common::interfaces::details::makeAbsent(
            paths.empty() ? std::string() : paths.front(), common::interfaces::details::Absence::eAttribute,
            std::move(message)));
    }

    mutable std::mutex m_mutex;
    mutable std::vector<RecordedRead> m_reads;
    mutable std::size_t m_transformReads = 0;
    mutable std::size_t m_dataCalls = 0;
    mutable std::size_t m_lastTransformPaths = 0;
};

} // namespace testing
} // namespace integration
} // namespace sensors
} // namespace isaacsim
