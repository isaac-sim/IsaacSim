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

#include "isaacsim/sensors/physics/sensor/contact/ContactSensor.hpp"

#include "../EngineRead.hpp"
#include "../Validation.hpp"
#include "isaacsim/sensors/interfaces/Sensor.hpp"

#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/physics/RigidBody.hpp>
#include <isaacsim/client/prims/physics/RigidContact.hpp>
#include <isaacsim/client/prims/render/RenderProduct.hpp>
#include <isaacsim/client/prims/render/RenderVar.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/math/Rotation.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/sensors/models/contact/ContactModel.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace sensor
{
using interfaces::Sample;
using interfaces::SampleTensor;
using interfaces::Sensor;
using interfaces::SensorSpec;

using common::array::Array;

namespace
{

const common::logging::Logger g_kLogger("isaacsim.sensors.physics.sensor");

using models::ContactChannel;
using models::ContactReading;
using models::ContactRecords;
using models::ContactThreshold;
using models::ContactVector;

Sample makeSample(const ContactReading& reading)
{
    Sample sample;
    sample.tensors.push_back(SampleTensor{ g_kContactForceMagnitudeName, Array(std::vector<double>{ reading.force }) });
    sample.tensors.push_back(
        SampleTensor{ g_kContactInContactName, Array(std::vector<double>{ reading.inContact ? 1.0 : 0.0 }) });
    return sample;
}

// The numbers of one attribute of the sensor prim at sensorPath, or none if the stage does not hold it: OVStage returns
// only authored or populated values, and the schema's defaults are not supplied there.
//
// Throws common::interfaces::StatusError with the stage's own status when it cannot be read, or with
// eInvalidArgument when the attribute holds something other than numbers.
std::optional<std::vector<double>> readNumbers(const common::interfaces::IData& context,
                                               const std::string& sensorPath,
                                               const char* attribute)
{
    namespace interfaces = common::interfaces;
    const auto read = context.read(interfaces::Paths{ sensorPath }, attribute);
    if (!read)
    {
        if (interfaces::details::isAbsent(read.getError()))
        {
            return std::nullopt;
        }
        throw interfaces::StatusError(read.getError());
    }
    const auto* values = std::get_if<Array>(&read.getValue().getStorage());
    if (values == nullptr)
    {
        throw interfaces::StatusError(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                std::string(attribute) + " of " + sensorPath + " must hold numbers" });
    }
    return values->flatten().get<std::vector<double>>();
}

// The threshold of the contact sensor prim at sensorPath. A threshold that the stage does not hold is the schema's
// default.
//
// Throws common::interfaces::StatusError with eInvalidArgument for a threshold that is not two finite, non-negative
// numbers in ascending order, or with the stage's own status when it cannot be read.
ContactThreshold readThreshold(const common::interfaces::IData& context, const std::string& sensorPath)
{
    namespace interfaces = common::interfaces;
    const std::optional<std::vector<double>> values = readNumbers(context, sensorPath, g_kContactThreshold);
    if (!values)
    {
        return {};
    }
    if (values->size() != 2 || !models::isValidThreshold(ContactThreshold{ (*values)[0], (*values)[1] }))
    {
        throw interfaces::StatusError(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument,
            std::string(g_kContactThreshold) + " of " + sensorPath +
                " must be a finite minimum and a maximum that is not below it, with a minimum of 0 or more" });
    }
    return { (*values)[0], (*values)[1] };
}

// The radius of the contact sensor prim at sensorPath, or none if it counts every contact: a radius that the stage does
// not hold is the schema's default of -1, and a radius of 0 or less counts every contact.
//
// Throws common::interfaces::StatusError with eInvalidArgument for a radius that is not finite, or with the stage's own
// status when it cannot be read.
std::optional<double> readRadius(const common::interfaces::IData& context, const std::string& sensorPath)
{
    const std::optional<std::vector<double>> values = readNumbers(context, sensorPath, g_kContactRadius);
    if (!values || values->empty())
    {
        return std::nullopt;
    }
    if (!std::isfinite(values->front()))
    {
        throw common::interfaces::StatusError(common::interfaces::Status{
            common::interfaces::StatusCode::eInvalidArgument,
            std::string(g_kContactRadius) + " of " + sensorPath + " must be a finite number" });
    }
    return values->front() > 0.0 ? std::optional<double>(values->front()) : std::nullopt;
}

// The position and the orientation (x, y, z, w) of the first prim of a pair of world poses.
struct Pose
{
    std::vector<double> position;
    std::vector<double> orientation;
};

Pose firstPose(const std::tuple<Array, Array>& poses)
{
    return { details::readRow(std::get<0>(poses), 3, "position").get<std::vector<double>>(),
             details::readRow(std::get<1>(poses), 4, "orientation").get<std::vector<double>>() };
}

// The position of the sensor prim in the frame of its rigid body, as the stage places them. It holds the translation of
// the prim and the scale of the body and of every ancestor, which the engine's pose of the body does not.
ContactVector readBodyOffset(const std::shared_ptr<common::interfaces::IContext>& context,
                             const std::string& sensorPath,
                             const std::string& bodyPath)
{
    const Pose sensor = firstPose(client::prims::Xform(context, sensorPath).getWorldPoses(std::nullopt, "xyzw"));
    const Pose body = firstPose(client::prims::Xform(context, bodyPath).getWorldPoses(std::nullopt, "xyzw"));
    const std::vector<double> offset =
        common::math::rotateByQuaternionInverse(
            Array(body.orientation),
            Array(std::vector<double>{ sensor.position[0] - body.position[0], sensor.position[1] - body.position[1],
                                       sensor.position[2] - body.position[2] }),
            "xyzw")
            .get<std::vector<double>>();
    return { offset[0], offset[1], offset[2] };
}

// The length of the net contact force on the body, as a float64 number.
double readForceMagnitude(const client::prims::physics::RigidContact& contact)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.physics.sensor");
    ISAACSIM_PROFILE_REGION(
        s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "ContactSensor.readForceMagnitude");

    const std::vector<double> force =
        details::readRow(contact.getNetContactForces(), 3, "net contact force").get<std::vector<double>>();
    return std::sqrt(force[0] * force[0] + force[1] * force[1] + force[2] * force[2]);
}

// The contact records of the body, which the engine keeps in arrays shared by its bodies. The force of a record times
// its normal is the force on the body, on every engine.
ContactRecords readRecords(const client::prims::physics::RigidContact& contact)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.physics.sensor");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "ContactSensor.readRecords");

    const client::prims::physics::RawContactData data = contact.getRawContactData();
    const std::vector<double> forces = data.forces.flatten().get<std::vector<double>>();
    const std::vector<double> points = data.points.flatten().get<std::vector<double>>();
    const std::vector<double> normals = data.normals.flatten().get<std::vector<double>>();
    const std::vector<int64_t> counts = data.counts.flatten().get<std::vector<int64_t>>();
    const std::vector<int64_t> starts = data.startIndices.flatten().get<std::vector<int64_t>>();
    if (counts.size() != 1 || starts.size() != 1 || points.size() != 3 * forces.size() ||
        normals.size() != 3 * forces.size())
    {
        throw std::runtime_error("the engine returned unexpected contact record shapes");
    }
    if (data.isSaturated())
    {
        // The engine keeps a fixed number of records and drops the rest, so Contacts, and the force of a sensor with a
        // radius, may miss contacts.
        ISAACSIM_LOG_WARNING_ONCE(g_kLogger,
                                  "the contact records of a body fill the engine's capacity of {}; contacts may be "
                                  "missing from the Contacts output and from the force of a sensor with a radius",
                                  data.capacity);
    }
    // The records of the body, kept inside the arrays whatever the engine reports: a range that starts or ends past
    // the arrays is cut to them.
    const auto first = std::min(static_cast<std::size_t>(std::max<int64_t>(starts.front(), 0)), forces.size());
    const auto end = std::min(first + static_cast<std::size_t>(std::max<int64_t>(counts.front(), 0)), forces.size());
    return {
        Array(std::vector<double>(forces.begin() + first, forces.begin() + end)),
        Array(std::vector<double>(points.begin() + 3 * first, points.begin() + 3 * end)).reshape({ end - first, 3 }),
        Array(std::vector<double>(normals.begin() + 3 * first, normals.begin() + 3 * end)).reshape({ end - first, 3 })
    };
}

// The records of a body that has none.
ContactRecords noRecords()
{
    return { Array(std::vector<double>{}), Array(std::vector<double>{}).reshape({ 0, 3 }),
             Array(std::vector<double>{}).reshape({ 0, 3 }) };
}

// Where the sensor prim is on its body, which a radius needs to place the prim in the world.
struct Mount
{
    ContactVector offset; ///< The sensor prim's position in the body's frame, with the scale that the stage gives it.
    std::shared_ptr<client::prims::physics::RigidBody> body; ///< The body that the sensor prim is on.

    // The position of the sensor prim in the world frame.
    ContactVector position() const
    {
        const Pose pose = firstPose(body->getWorldPoses(std::nullopt, "xyzw"));
        // The sensor prim is at the body's position plus its offset turned by the body's orientation.
        const std::vector<double> turned =
            common::math::rotateByQuaternion(
                Array(pose.orientation), Array(std::vector<double>(offset.begin(), offset.end())), "xyzw")
                .get<std::vector<double>>();
        const ContactVector sensor{ pose.position[0] + turned[0], pose.position[1] + turned[1],
                                    pose.position[2] + turned[2] };
        if (!std::all_of(sensor.begin(), sensor.end(), [](double value) { return std::isfinite(value); }))
        {
            throw std::runtime_error("the engine returned a body pose that does not place the sensor");
        }
        return sensor;
    }
};

// The channels of the Contacts output that the product of a sensor selects, in order, or none if it selects no
// Contacts: a RenderVar whose sourceName is Contacts selects the channels that it lists, or the default channels when
// it lists none.
// Only the first group of RenderVars of the product is read. A product that cannot be read selects none, and the
// reason is logged.
//
// Throws common::interfaces::StatusError with eInvalidArgument for a channel that the sensor does not report, or lists
// twice.
std::optional<std::vector<ContactChannel>> readContactChannels(const std::shared_ptr<common::interfaces::IContext>& context,
                                                               const std::string& product)
{
    namespace interfaces = common::interfaces;
    std::vector<std::string> sources;
    std::vector<std::vector<std::string>> listed; // The channels that the RenderVar of each source lists.
    try
    {
        client::prims::render::RenderProduct products(context, product);
        const std::vector<std::vector<std::string>> ordered = products.getOrderedVarPaths();
        if (ordered.empty() || ordered.front().empty())
        {
            return std::nullopt;
        }
        if (ordered.size() > 1)
        {
            ISAACSIM_LOG_WARNING(g_kLogger, "{} has {} groups of RenderVars; the contact sensor reads only the first",
                                 product, ordered.size());
        }
        client::prims::render::RenderVar variables(context, ordered.front());
        sources = variables.getSourceNames();
        listed.assign(sources.size(), {});
        // The channels that the RenderVars of Contacts list, read together: only they hold the attribute.
        std::vector<std::size_t> contactsVars;
        std::vector<std::string> contactsPaths;
        for (std::size_t index = 0; index < sources.size(); ++index)
        {
            if (sources[index] == g_kContactContactsName)
            {
                contactsVars.push_back(index);
                contactsPaths.push_back(ordered.front()[index]);
            }
        }
        if (!contactsPaths.empty())
        {
            const auto values = client::prims::render::RenderVar(context, contactsPaths).getAttributeValues("channels");
            if (const auto* nested = std::get_if<std::vector<std::vector<std::string>>>(&values);
                nested != nullptr && nested->size() == contactsVars.size())
            {
                for (std::size_t row = 0; row < contactsVars.size(); ++row)
                {
                    listed[contactsVars[row]] = (*nested)[row];
                }
            }
        }
    }
    catch (const std::exception& error)
    {
        ISAACSIM_LOG_WARNING(
            g_kLogger, "the contact sensor cannot read {}, so it publishes no Contacts: {}", product, error.what());
        return std::nullopt;
    }
    const std::vector<std::string> defaults{ g_kContactPositionChannel, g_kContactNormalChannel,
                                             g_kContactImpulseChannel };
    bool requested = false;
    std::vector<std::string> names;
    for (std::size_t index = 0; index < sources.size(); ++index)
    {
        if (sources[index] != g_kContactContactsName)
        {
            continue;
        }
        // A RenderVar that lists no channels selects the default ones.
        const std::vector<std::string>& wanted = listed[index].empty() ? defaults : listed[index];
        // The sensor publishes one Contacts tensor, which every RenderVar that selects it receives as it is.
        if (requested && wanted != names)
        {
            throw interfaces::StatusError(interfaces::Status{
                interfaces::StatusCode::eInvalidArgument,
                "the RenderVars of " + product + " select different channels of " + g_kContactContactsName +
                    ", but the contact sensor publishes one " + g_kContactContactsName + " tensor; list the same " +
                    "channels in every RenderVar that selects it" });
        }
        requested = true;
        names = wanted;
    }
    if (!requested)
    {
        return std::nullopt;
    }
    std::vector<ContactChannel> channels;
    for (std::size_t index = 0; index < names.size(); ++index)
    {
        const std::string& name = names[index];
        if (std::find(names.begin(), names.begin() + static_cast<std::ptrdiff_t>(index), name) !=
            names.begin() + static_cast<std::ptrdiff_t>(index))
        {
            throw interfaces::StatusError(interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                                              std::string("the contact sensor reports the channel ") +
                                                                  name + " of " + g_kContactContactsName +
                                                                  " once, but " + product + " lists it twice" });
        }
        if (name == g_kContactPositionChannel)
        {
            channels.push_back(ContactChannel::ePosition);
        }
        else if (name == g_kContactNormalChannel)
        {
            channels.push_back(ContactChannel::eNormal);
        }
        else if (name == g_kContactImpulseChannel)
        {
            channels.push_back(ContactChannel::eImpulse);
        }
        else
        {
            throw interfaces::StatusError(interfaces::Status{
                interfaces::StatusCode::eInvalidArgument,
                "the contact sensor reports the channels " + std::string(g_kContactPositionChannel) + ", " +
                    g_kContactNormalChannel + " and " + g_kContactImpulseChannel + " of " + g_kContactContactsName +
                    ", not " + name + "; select those channels of " + product });
        }
    }
    return channels;
}

// Reports the contact force on one rigid body: the net force, or the force of the contacts within its radius. It also
// reports the contacts themselves when the product selects them.
class ContactSensor final : public Sensor
{
public:
    ContactSensor(std::shared_ptr<client::prims::physics::RigidContact> contact,
                  models::ContactModel model,
                  std::optional<Mount> mount,
                  std::optional<std::vector<ContactChannel>> channels)
        : m_contact(std::move(contact)),
          m_model(std::move(model)),
          m_mount(std::move(mount)),
          m_channels(std::move(channels))
    {
    }

    std::optional<Sample> compute(common::interfaces::Duration elapsed) override
    {
        return read(elapsed);
    }

    bool needsEveryStep() const noexcept override
    {
        // The whole sample comes from the engine's latest contacts and the sensor keeps no history, so a step that is
        // not due needs no read.
        return false;
    }

    void reset() noexcept override
    {
    }

    Sample invalidSample() const override
    {
        Sample sample = makeSample(ContactReading{});
        if (m_channels)
        {
            sample.tensors.push_back(
                SampleTensor{ g_kContactContactsName,
                              m_model.contactsTensor(noRecords(), *m_channels, common::interfaces::Duration::zero()) });
        }
        return sample;
    }

    // Reads the engine and builds the sample of a step of the given length.
    Sample read(common::interfaces::Duration elapsed) const
    {
        // The records are read only when the radius or the Contacts output needs them; the net force is cheaper.
        const bool hasRadius = m_model.radius().has_value();
        ContactRecords records = noRecords();
        if (hasRadius || m_channels)
        {
            records = readRecords(*m_contact);
            if (hasRadius)
            {
                records = m_model.select(records, m_mount->position());
            }
        }
        const ContactReading reading =
            hasRadius ? m_model.measure(records) : m_model.measure(readForceMagnitude(*m_contact));
        Sample sample = makeSample(reading);
        if (m_channels)
        {
            sample.tensors.push_back(
                SampleTensor{ g_kContactContactsName, m_model.contactsTensor(records, *m_channels, elapsed) });
        }
        return sample;
    }

private:
    std::shared_ptr<client::prims::physics::RigidContact> m_contact;
    models::ContactModel m_model;
    std::optional<Mount> m_mount;
    std::optional<std::vector<ContactChannel>> m_channels;
};

} // namespace

Contact::Contact(std::string schema) : m_schema(std::move(schema))
{
    details::requireSchema(m_schema, "a contact model");
}

const std::string& Contact::schema() const
{
    return m_schema;
}

std::unique_ptr<Sensor> Contact::create(const std::shared_ptr<common::interfaces::IContext>& context,
                                        const SensorSpec& spec) const
{
    details::requireSourceCount(spec.sources, 1, "a contact product");
    const std::string& sensorPath = spec.sources.front();
    if (!context)
    {
        throw std::invalid_argument("a contact sensor needs a simulation data context");
    }
    const common::interfaces::IData& data = client::utils::getDataInterface(context);
    const ContactThreshold threshold = readThreshold(data, sensorPath);
    const std::optional<double> radius = readRadius(data, sensorPath);
    std::optional<std::vector<ContactChannel>> channels = readContactChannels(context, spec.product);
    // A path that cannot name a sensor on a body (no such prim, or no parent) is the descriptor's fault, and is
    // reported as such.
    const std::string bodyPath = details::getParentPrimPath(context, sensorPath, "rigid body");
    auto contact = std::make_shared<client::prims::physics::RigidContact>(context, bodyPath);
    // The engine must report the body's contacts now, so that a body that it does not report fails here, with the
    // reason, and not at the first step.
    try
    {
        (void)readForceMagnitude(*contact);
    }
    catch (const std::runtime_error& error)
    {
        throw std::runtime_error(std::string(error.what()) + "; create a contact sensor after the physics engine is " +
                                 "running, on a prim whose parent is a rigid body, and on PhysX give that body the " +
                                 "PhysxContactReportAPI schema");
    }
    std::optional<Mount> mount;
    if (radius)
    {
        mount = Mount{ readBodyOffset(context, sensorPath, bodyPath),
                       std::make_shared<client::prims::physics::RigidBody>(context, bodyPath) };
    }
    auto sensor = std::make_unique<ContactSensor>(
        std::move(contact), models::ContactModel(threshold, radius), std::move(mount), std::move(channels));
    // Fail now, with the reason, rather than at the first step, if the records or the sensor's position cannot be read.
    (void)sensor->read(common::interfaces::Duration::zero());
    return sensor;
}

} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
