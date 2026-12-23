// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/client/prims/sensors/physics/PhysicsSensor.hpp>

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
namespace sensors
{
namespace physics
{

/**
 * @brief Batched contact-force sensor authoring, with forces in newtons and radii in meters, as every simulation stage
 * is in meters and kilograms (see the Conventions page of the libraries documentation).
 */
class ISAACSIM_CLIENT_PRIMS_API ContactSensor : public PhysicsSensor
{
public:
    /** @brief Source name of the output with the magnitude of the net contact force, selected by default. */
    static constexpr char s_kForceMagnitude[] = "ForceMagnitude";
    /** @brief Source name of the output that tells whether the body is in contact, selected by default. */
    static constexpr char s_kInContact[] = "InContact";
    /** @brief Source name of the optional composite output with the contacts, whose channels are below. */
    static constexpr char s_kContacts[] = "Contacts";
    /** @brief Channel of #s_kContacts with the contact positions. */
    static constexpr char s_kPositionChannel[] = "Position";
    /** @brief Channel of #s_kContacts with the contact normals. */
    static constexpr char s_kNormalChannel[] = "Normal";
    /** @brief Channel of #s_kContacts with the contact impulses. */
    static constexpr char s_kImpulseChannel[] = "Impulse";

    /** @brief Wrap existing contact sensors without authoring opinions.
     * @param[in] context Retained simulation data context.
     * @param[in] paths Existing paths or regular expressions.
     * @param[in] productPaths One product per sensor, or empty for <sensor>/RenderProduct; validated on access.
     * @throws std::invalid_argument if sensor types or model APIs do not match.
     * @throws std::runtime_error if a prim is missing or has the wrong type.
     * @throws interfaces::StatusError if schema inspection or stage access fails.
     */
    ContactSensor(std::shared_ptr<interfaces::IContext> context,
                  const interfaces::Paths& paths,
                  const std::vector<std::string>& productPaths = {});

    /** @brief Define new IsaacContactSensor prims.
     * @param[in] context Retained simulation data context.
     * @param[in] paths New literal prim paths. Existing, duplicate, and nested paths are rejected.
     * @param[in] productPaths New product paths, one per sensor, or empty for <sensor>/RenderProduct.
     * @param[in] outputs Ordered source names, or nullopt for the modality defaults. Must not be empty.
     * @param[in] outputChannels Channel selections keyed by source name. Omitted entries use default channels.
     * @param[in] provider Sensor participant provider token authored as @c isaac:sensor:provider on every
     *                     product, s_kDefaultProvider by default; nullopt authors none.
     * @param[in] host Sensor participant host authored as @c isaac:sensor:host on every product; nullopt
     *                 authors none.
     * @param[in] enabled Whether sensor participants serve every product, authored as @c isaac:sensor:enabled;
     *                    nullopt authors none.
     * @param[in] frameRate Frame rate of every sensor, authored as @c omni:sensor:frameRate; nullopt authors none, so
     *                      the sensors keep their model's default. Checked before any prim is authored.
     * @return Wrapper over the new sensors, products, and selected RenderVars.
     * @throws std::invalid_argument if paths, outputs, or channel selections are invalid, or the frame rate's numerator
     *         or denominator is zero or above 2^53.
     * @throws std::runtime_error if the context cannot apply IsaacSensorPublicationAPI to a product, or authoring
     *         fails and the created prims cannot all be removed.
     * @throws interfaces::StatusError if schema inspection or prim authoring fails.
     */
    static ContactSensor define(const std::shared_ptr<interfaces::IContext>& context,
                                const interfaces::Paths& paths,
                                const std::vector<std::string>& productPaths = {},
                                const std::optional<std::vector<std::string>>& outputs = std::nullopt,
                                const OutputChannels& outputChannels = {},
                                const std::optional<std::string>& provider = std::string(PhysicsSensor::s_kDefaultProvider),
                                std::optional<uint32_t> host = std::nullopt,
                                std::optional<bool> enabled = std::nullopt,
                                std::optional<interfaces::RationalRate> frameRate = std::nullopt);

    /** @brief Set ordered, nonnegative minimum/maximum force thresholds.
     * @param[in] thresholds Values broadcastable to (N, 2).
     * @param[in] indices Optional sensor selection.
     * @throws std::invalid_argument if the values or their shapes are invalid.
     * @throws interfaces::StatusError if the backend cannot write the attributes.
     */
    void setThresholds(const array::Array& thresholds, const std::optional<array::Array>& indices = std::nullopt) const;

    /** @brief Read force thresholds.
     * @param[in] indices Optional sensor selection.
     * @return Float32 (N, 2) array.
     * @throws interfaces::StatusError if attributes are unavailable or cannot be read.
     * @note On OVStage, which applies no schema defaults, a value that was never written throws
     *       interfaces::StatusError; OpenUSD returns the schema default.
     */
    array::Array getThresholds(const std::optional<array::Array>& indices = std::nullopt) const;

    /** @brief Set contact radii in meters; -1 includes all body contacts.
     * @param[in] radii Nonnegative radii or -1, broadcastable to (N, 1).
     * @param[in] indices Optional sensor selection.
     * @throws std::invalid_argument if the values or their shapes are invalid.
     * @throws interfaces::StatusError if the backend cannot write the attributes.
     */
    void setRadii(const array::Array& radii, const std::optional<array::Array>& indices = std::nullopt) const;

    /** @brief Read contact radii.
     * @param[in] indices Optional sensor selection.
     * @return Float32 (N, 1) array in meters; -1 includes all body contacts.
     * @throws interfaces::StatusError if attributes are unavailable or cannot be read.
     * @note On OVStage, which applies no schema defaults, a value that was never written throws
     *       interfaces::StatusError; OpenUSD returns the schema default.
     */
    array::Array getRadii(const std::optional<array::Array>& indices = std::nullopt) const;
};

/** @brief Batched IMU sensor authoring. */
class ISAACSIM_CLIENT_PRIMS_API ImuSensor : public PhysicsSensor
{
public:
    /** @brief Source name of the specific force output, selected by default. */
    static constexpr char s_kSpecificForce[] = "SpecificForce";
    /** @brief Source name of the angular velocity output, selected by default. */
    static constexpr char s_kAngularVelocity[] = "AngularVelocity";
    /** @brief Source name of the orientation output, selected by default. */
    static constexpr char s_kOrientation[] = "Orientation";
    /** @brief Source name of the optional coordinate acceleration output. */
    static constexpr char s_kCoordinateAcceleration[] = "CoordinateAcceleration";

    /** @brief Wrap existing IMU sensors without authoring opinions.
     * @param[in] context Retained simulation data context.
     * @param[in] paths Existing paths or regular expressions.
     * @param[in] productPaths One product per sensor, or empty for <sensor>/RenderProduct; validated on access.
     * @throws std::invalid_argument if sensor types or model APIs do not match.
     * @throws std::runtime_error if a prim is missing or has the wrong type.
     * @throws interfaces::StatusError if schema inspection or stage access fails.
     */
    ImuSensor(std::shared_ptr<interfaces::IContext> context,
              const interfaces::Paths& paths,
              const std::vector<std::string>& productPaths = {});

    /** @brief Define new IsaacImuSensor prims.
     * @copydetails ContactSensor::define
     */
    static ImuSensor define(const std::shared_ptr<interfaces::IContext>& context,
                            const interfaces::Paths& paths,
                            const std::vector<std::string>& productPaths = {},
                            const std::optional<std::vector<std::string>>& outputs = std::nullopt,
                            const OutputChannels& outputChannels = {},
                            const std::optional<std::string>& provider = std::string(PhysicsSensor::s_kDefaultProvider),
                            std::optional<uint32_t> host = std::nullopt,
                            std::optional<bool> enabled = std::nullopt,
                            std::optional<interfaces::RationalRate> frameRate = std::nullopt);

    /** @brief Set positive integer rolling-average widths for acceleration, angular velocity, and orientation.
     * @param[in] filterWidths Values broadcastable to (N, 3), in that order.
     * @param[in] indices Optional sensor selection.
     * @throws std::invalid_argument if the values or their shapes are invalid.
     * @throws interfaces::StatusError if the backend cannot write the attributes.
     * @note Attribute writes are not transactional; backend failures can leave partial updates.
     */
    void setFilterWidths(const array::Array& filterWidths,
                         const std::optional<array::Array>& indices = std::nullopt) const;

    /** @brief Read filter widths in acceleration, angular velocity, orientation order.
     * @param[in] indices Optional sensor selection.
     * @return Int32 (N, 3) array.
     * @throws interfaces::StatusError if attributes are unavailable or cannot be read.
     * @note On OVStage, which applies no schema defaults, a value that was never written throws
     *       interfaces::StatusError; OpenUSD returns the schema default.
     */
    array::Array getFilterWidths(const std::optional<array::Array>& indices = std::nullopt) const;
};

/** @brief Batched joint state sensor authoring.
 * @details The sensor reads the articulation that is the parent of its prim. It has no attributes of its own. Its
 * outputs are the Positions, Velocities, and Efforts of the DOFs, in articulation order.
 */
class ISAACSIM_CLIENT_PRIMS_API JointStateSensor : public PhysicsSensor
{
public:
    /** @brief Source name of the output with each degree of freedom's position, selected by default. */
    static constexpr char s_kPositions[] = "Positions";
    /** @brief Source name of the output with each degree of freedom's velocity, selected by default. */
    static constexpr char s_kVelocities[] = "Velocities";
    /** @brief Source name of the output with each degree of freedom's applied effort, selected by default. */
    static constexpr char s_kEfforts[] = "Efforts";

    /** @brief Wrap existing joint state sensors without authoring opinions.
     * @param[in] context Retained simulation data context.
     * @param[in] paths Existing paths or regular expressions.
     * @param[in] productPaths One product per sensor, or empty for <sensor>/RenderProduct; validated on access.
     * @throws std::invalid_argument if sensor types or model APIs do not match.
     * @throws std::runtime_error if a prim is missing or has the wrong type.
     * @throws interfaces::StatusError if schema inspection or stage access fails.
     */
    JointStateSensor(std::shared_ptr<interfaces::IContext> context,
                     const interfaces::Paths& paths,
                     const std::vector<std::string>& productPaths = {});

    /** @brief Define new IsaacJointStateSensor prims.
     * @param[in] context Retained simulation data context.
     * @param[in] paths New literal prim paths. Existing, duplicate, and nested paths are rejected. Each is a child of
     * the articulation that it reads.
     * @param[in] productPaths New product paths, one per sensor, or empty for <sensor>/RenderProduct.
     * @param[in] outputs Ordered source names, or nullopt for the modality defaults (Positions, Velocities, and
     * Efforts). Must not be empty.
     * @param[in] outputChannels Channel selections keyed by source name. Omitted entries use default channels.
     * @param[in] provider Sensor participant provider token authored as @c isaac:sensor:provider on every
     *                     product, s_kDefaultProvider by default; nullopt authors none.
     * @param[in] host Sensor participant host authored as @c isaac:sensor:host on every product; nullopt
     *                 authors none.
     * @param[in] enabled Whether sensor participants serve every product, authored as @c isaac:sensor:enabled;
     *                    nullopt authors none.
     * @param[in] frameRate Frame rate of every sensor, authored as @c omni:sensor:frameRate; nullopt authors none, so
     *                      the sensors keep their model's default. Checked before any prim is authored.
     * @return Wrapper over the new sensors, products, and selected RenderVars.
     * @throws std::invalid_argument if paths, outputs, or channel selections are invalid, or the frame rate's numerator
     *         or denominator is zero or above 2^53.
     * @throws std::runtime_error if the context cannot apply IsaacSensorPublicationAPI to a product, or authoring
     *         fails and the created prims cannot all be removed.
     * @throws interfaces::StatusError if schema inspection or prim authoring fails.
     */
    static JointStateSensor define(
        const std::shared_ptr<interfaces::IContext>& context,
        const interfaces::Paths& paths,
        const std::vector<std::string>& productPaths = {},
        const std::optional<std::vector<std::string>>& outputs = std::nullopt,
        const OutputChannels& outputChannels = {},
        const std::optional<std::string>& provider = std::string(PhysicsSensor::s_kDefaultProvider),
        std::optional<uint32_t> host = std::nullopt,
        std::optional<bool> enabled = std::nullopt,
        std::optional<interfaces::RationalRate> frameRate = std::nullopt);
};

/**
 * @brief Batched physics raycast authoring, independent of renderer lifetime, with ray origins and ranges in meters, as
 * every simulation stage is in meters (see the Conventions page of the libraries documentation).
 */
class ISAACSIM_CLIENT_PRIMS_API RaycastSensor : public PhysicsSensor
{
public:
    /** @brief Wrap existing physics raycast sensors without authoring opinions.
     * @param[in] context Retained simulation data context.
     * @param[in] paths Existing paths or regular expressions.
     * @param[in] productPaths One product per sensor, or empty for <sensor>/RenderProduct; validated on access.
     * @throws std::invalid_argument if sensor types or model APIs do not match.
     * @throws std::runtime_error if a prim is missing or has the wrong type.
     * @throws interfaces::StatusError if schema inspection or stage access fails.
     */
    RaycastSensor(std::shared_ptr<interfaces::IContext> context,
                  const interfaces::Paths& paths,
                  const std::vector<std::string>& productPaths = {});

    /** @brief Define new IsaacRaycastSensor prims.
     * @copydetails ContactSensor::define
     */
    static RaycastSensor define(const std::shared_ptr<interfaces::IContext>& context,
                                const interfaces::Paths& paths,
                                const std::vector<std::string>& productPaths = {},
                                const std::optional<std::vector<std::string>>& outputs = std::nullopt,
                                const OutputChannels& outputChannels = {},
                                const std::optional<std::string>& provider = std::string(PhysicsSensor::s_kDefaultProvider),
                                std::optional<uint32_t> host = std::nullopt,
                                std::optional<bool> enabled = std::nullopt,
                                std::optional<interfaces::RationalRate> frameRate = std::nullopt);

    /** @brief Set a shared ray pattern for selected sensors and derive numRays.
     * @param[in] origins Finite (R, 3) local origins, in meters; R must be positive.
     * @param[in] directions Finite nonzero (R, 3) local directions; unit length is not required.
     * @param[in] timeOffsets Optional finite (R,) time offsets in seconds; absent or empty means zero.
     * @param[in] indices Optional sensor selection. Separate calls can assign different patterns to sensors.
     * @details Validates the complete pattern before changing attributes. Since sensors can hold patterns with
     *          different ray counts, read them with the inherited getAttributeValues() for rayOrigins,
     *          rayDirections, and rayTimeOffsets.
     * @throws std::invalid_argument if values or their shapes are invalid.
     * @throws interfaces::StatusError if the backend cannot write the attributes.
     * @note Attribute writes are not transactional; backend failures can leave partial updates.
     */
    void setRays(const array::Array& origins,
                 const array::Array& directions,
                 const std::optional<array::Array>& timeOffsets = std::nullopt,
                 const std::optional<array::Array>& indices = std::nullopt) const;

    /** @brief Set ordered, nonnegative minimum/maximum hit ranges in meters.
     * @param[in] ranges Values broadcastable to (N, 2).
     * @param[in] indices Optional sensor selection.
     * @throws std::invalid_argument if the values or their shapes are invalid.
     * @throws interfaces::StatusError if the backend cannot write the attributes.
     * @note Attribute writes are not transactional; backend failures can leave partial updates.
     */
    void setRanges(const array::Array& ranges, const std::optional<array::Array>& indices = std::nullopt) const;

    /** @brief Read hit ranges in meters.
     * @param[in] indices Optional sensor selection.
     * @return Float32 (N, 2) array.
     * @throws interfaces::StatusError if attributes are unavailable or cannot be read.
     * @note On OVStage, which applies no schema defaults, a value that was never written throws
     *       interfaces::StatusError; OpenUSD returns the schema default.
     */
    array::Array getRanges(const std::optional<array::Array>& indices = std::nullopt) const;

    /** @brief Select the hit-position and hit-normal coordinate frame.
     * @param[in] outputFrames SENSOR or WORLD, broadcast or one per selected sensor.
     * @param[in] indices Optional sensor selection.
     * @throws std::invalid_argument if the values or their count are invalid.
     * @throws interfaces::StatusError if the backend cannot write the attributes.
     */
    void setOutputFrames(const std::variant<std::string, std::vector<std::string>>& outputFrames,
                         const std::optional<array::Array>& indices = std::nullopt) const;

    /** @brief Read the hit-position and hit-normal coordinate frame.
     * @param[in] indices Optional sensor selection.
     * @return SENSOR or WORLD, one per selected sensor.
     * @throws interfaces::StatusError if the attribute is unavailable or cannot be read.
     * @note On OVStage, which applies no schema defaults, a value that was never written throws
     *       interfaces::StatusError; OpenUSD returns the schema default.
     */
    std::vector<std::string> getOutputFrames(const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace physics
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
