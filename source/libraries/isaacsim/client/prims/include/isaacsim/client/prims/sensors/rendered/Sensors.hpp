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

#include <isaacsim/client/prims/sensors/rendered/RenderedSensor.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace sensors
{
namespace rendered
{
/** @brief Batched lidar configuration; see RenderedSensor for creation and wrapping contracts. */
class ISAACSIM_CLIENT_PRIMS_API LidarSensor : public RenderedSensor
{
public:
    /**
     * @brief Wrap existing sensors without changing them.
     * @param[in] context Simulation data context retained by the wrapper.
     * @param[in] paths Sensor paths or regular expressions resolving to existing sensors.
     * @param[in] productPaths One associated product path per sensor, or empty for <sensor>/RenderProduct.
     * @throws std::invalid_argument if the model schema, required schemas, or sensor/product associations do not
     *         match.
     * @throws std::runtime_error if a sensor or product path is missing or has the wrong prim type.
     * @throws interfaces::StatusError if the context cannot read the schemas or relationships.
     */
    LidarSensor(std::shared_ptr<interfaces::IContext> context,
                const interfaces::Paths& paths,
                const std::vector<std::string>& productPaths = {});
    /**
     * @brief Define sensors, their render products, and the selected output RenderVars.
     * @details Outputs, channels and the frame rate are validated before any prim is authored. If authoring fails
     *          after prims were created, the prims created by this call are removed.
     * @param[in] context Simulation data context retained by the wrapper.
     * @param[in] paths New literal sensor paths.
     * @param[in] productPaths One product path per sensor, or empty for <sensor>/RenderProduct.
     * @param[in] modelSchema Registered model API compatible with this modality.
     * @param[in] outputs Ordered RenderVar source names shared across the batch; nullopt selects modality defaults.
     * @param[in] outputChannels Channel selection keyed by output source; omitted entries use defaults.
     * @param[in] provider Sensor participant provider token authored as @c isaac:sensor:provider on every
     *                     product, s_kDefaultProvider by default; nullopt authors none.
     * @param[in] host Sensor participant host authored as @c isaac:sensor:host on every product; nullopt
     *                 authors none.
     * @param[in] enabled Whether sensor participants serve every product, authored as @c isaac:sensor:enabled;
     *                    nullopt authors none.
     * @param[in] frameRate Frame rate of every sensor, authored as @c omni:sensor:frameRate; nullopt authors none, so
     *                      the sensors keep their model's default.
     * @return Created batch.
     * @throws std::invalid_argument for empty, duplicate, or unsupported outputs or channels, channels for unselected
     *         outputs, a frame rate whose numerator or denominator is zero or above 2^53, a model schema that is not
     *         applicable, or a path that is not a new literal prim path or overlaps another sensor or product path.
     * @throws std::runtime_error if the context cannot apply IsaacSensorPublicationAPI to a product, or authoring
     *         fails and the created prims cannot all be removed.
     * @throws interfaces::StatusError if the context does not implement IPrim, cannot validate a custom model
     *         schema (eNotSupported), or fails to author the prims.
     */
    static LidarSensor define(const std::shared_ptr<interfaces::IContext>& context,
                              const interfaces::Paths& paths,
                              const std::vector<std::string>& productPaths = {},
                              const std::string& modelSchema = "OmniSensorGenericLidarWpmAPI",
                              const std::optional<std::vector<std::string>>& outputs = std::nullopt,
                              const OutputChannels& outputChannels = {},
                              const std::optional<std::string>& provider = std::string(RenderedSensor::s_kDefaultProvider),
                              std::optional<uint32_t> host = std::nullopt,
                              std::optional<bool> enabled = std::nullopt,
                              std::optional<interfaces::RationalRate> frameRate = std::nullopt);
};
/** @brief Batched radar configuration; see RenderedSensor for creation and wrapping contracts. */
class ISAACSIM_CLIENT_PRIMS_API RadarSensor : public RenderedSensor
{
public:
    /** @copydoc LidarSensor::LidarSensor */
    RadarSensor(std::shared_ptr<interfaces::IContext> context,
                const interfaces::Paths& paths,
                const std::vector<std::string>& productPaths = {});
    /** @copydoc LidarSensor::define */
    static RadarSensor define(const std::shared_ptr<interfaces::IContext>& context,
                              const interfaces::Paths& paths,
                              const std::vector<std::string>& productPaths = {},
                              const std::string& modelSchema = "OmniSensorGenericRadarWpmDmatAPI",
                              const std::optional<std::vector<std::string>>& outputs = std::nullopt,
                              const OutputChannels& outputChannels = {},
                              const std::optional<std::string>& provider = std::string(RenderedSensor::s_kDefaultProvider),
                              std::optional<uint32_t> host = std::nullopt,
                              std::optional<bool> enabled = std::nullopt,
                              std::optional<interfaces::RationalRate> frameRate = std::nullopt);
};
/** @brief Batched acoustic sensor configuration; see RenderedSensor for creation and wrapping contracts. */
class ISAACSIM_CLIENT_PRIMS_API AcousticSensor : public RenderedSensor
{
public:
    /** @copydoc LidarSensor::LidarSensor */
    AcousticSensor(std::shared_ptr<interfaces::IContext> context,
                   const interfaces::Paths& paths,
                   const std::vector<std::string>& productPaths = {});
    /**
     * @brief Define sensors, their render products, and the selected output RenderVars.
     * @details Outputs, channels and the frame rate are validated before any prim is authored. SignalWays requires
     *          its complete channel set, in any order. If authoring fails after prims were created, the prims created
     *          by this call are removed.
     * @param[in] context Simulation data context retained by the wrapper.
     * @param[in] paths New literal sensor paths.
     * @param[in] productPaths One product path per sensor, or empty for <sensor>/RenderProduct.
     * @param[in] modelSchema Registered model API compatible with this modality.
     * @param[in] outputs Ordered RenderVar source names shared across the batch; nullopt selects modality defaults.
     * @param[in] outputChannels Channel selection keyed by output source; omitted entries use defaults.
     * @param[in] provider Sensor participant provider token authored as @c isaac:sensor:provider on every
     *                     product, s_kDefaultProvider by default; nullopt authors none.
     * @param[in] host Sensor participant host authored as @c isaac:sensor:host on every product; nullopt
     *                 authors none.
     * @param[in] enabled Whether sensor participants serve every product, authored as @c isaac:sensor:enabled;
     *                    nullopt authors none.
     * @param[in] frameRate Frame rate of every sensor, authored as @c omni:sensor:frameRate; nullopt authors none, so
     *                      the sensors keep their model's default.
     * @return Created batch.
     * @throws std::invalid_argument for empty, duplicate, or unsupported outputs or channels, channels for unselected
     *         outputs, a SignalWays channel subset, a frame rate whose numerator or denominator is zero or above 2^53,
     *         a model schema that is not applicable, or a path that is not a new literal prim path or overlaps another
     *         sensor or product path.
     * @throws std::runtime_error if the context cannot apply IsaacSensorPublicationAPI to a product, or authoring
     *         fails and the created prims cannot all be removed.
     * @throws interfaces::StatusError if the context does not implement IPrim, cannot validate a custom model
     *         schema (eNotSupported), or fails to author the prims.
     */
    static AcousticSensor define(const std::shared_ptr<interfaces::IContext>& context,
                                 const interfaces::Paths& paths,
                                 const std::vector<std::string>& productPaths = {},
                                 const std::string& modelSchema = "OmniSensorGenericAcousticWpmAPI",
                                 const std::optional<std::vector<std::string>>& outputs = std::nullopt,
                                 const OutputChannels& outputChannels = {},
                                 const std::optional<std::string>& provider = std::string(RenderedSensor::s_kDefaultProvider),
                                 std::optional<uint32_t> host = std::nullopt,
                                 std::optional<bool> enabled = std::nullopt,
                                 std::optional<interfaces::RationalRate> frameRate = std::nullopt);
};
/** @brief Batched camera configuration; see RenderedSensor for creation and wrapping contracts. */
class ISAACSIM_CLIENT_PRIMS_API CameraSensor : public RenderedSensor
{
public:
    /** @copydoc LidarSensor::LidarSensor */
    CameraSensor(std::shared_ptr<interfaces::IContext> context,
                 const interfaces::Paths& paths,
                 const std::vector<std::string>& productPaths = {});
    /** @copydoc LidarSensor::define */
    static CameraSensor define(const std::shared_ptr<interfaces::IContext>& context,
                               const interfaces::Paths& paths,
                               const std::vector<std::string>& productPaths = {},
                               const std::string& modelSchema = "OmniSensorAPI",
                               const std::optional<std::vector<std::string>>& outputs = std::nullopt,
                               const OutputChannels& outputChannels = {},
                               const std::optional<std::string>& provider = std::string(RenderedSensor::s_kDefaultProvider),
                               std::optional<uint32_t> host = std::nullopt,
                               std::optional<bool> enabled = std::nullopt,
                               std::optional<interfaces::RationalRate> frameRate = std::nullopt);
};
/** @brief Batched single-view depth camera configuration; see RenderedSensor for creation and wrapping contracts. */
class ISAACSIM_CLIENT_PRIMS_API DepthCameraSensor : public RenderedSensor
{
public:
    /**
     * @brief Wrap existing sensors without changing them.
     * @param[in] context Simulation data context retained by the wrapper.
     * @param[in] paths Sensor paths or regular expressions resolving to existing sensors.
     * @param[in] productPaths One associated product path per sensor, or empty for <sensor>/RenderProduct.
     * @throws std::invalid_argument if the model schema, required schemas, or sensor/product associations do not
     *         match, or a product lacks the required depth inputs.
     * @throws std::runtime_error if a sensor or product path is missing or has the wrong prim type.
     * @throws interfaces::StatusError if the context cannot read the schemas or relationships.
     */
    DepthCameraSensor(std::shared_ptr<interfaces::IContext> context,
                      const interfaces::Paths& paths,
                      const std::vector<std::string>& productPaths = {});
    /**
     * @brief Define sensors, their render products, and the selected output RenderVars.
     * @details Outputs, channels and the frame rate are validated before any prim is authored. The required depth
     *          inputs are authored first, followed by the remaining selected outputs. If authoring fails after prims
     *          were created, the prims created by this call are removed.
     * @param[in] context Simulation data context retained by the wrapper.
     * @param[in] paths New literal sensor paths.
     * @param[in] productPaths One product path per sensor, or empty for <sensor>/RenderProduct.
     * @param[in] modelSchema Registered model API compatible with this modality.
     * @param[in] outputs Ordered RenderVar source names shared across the batch; nullopt selects modality defaults.
     * @param[in] outputChannels Channel selection keyed by output source; omitted entries use defaults.
     * @param[in] provider Sensor participant provider token authored as @c isaac:sensor:provider on every
     *                     product, s_kDefaultProvider by default; nullopt authors none.
     * @param[in] host Sensor participant host authored as @c isaac:sensor:host on every product; nullopt
     *                 authors none.
     * @param[in] enabled Whether sensor participants serve every product, authored as @c isaac:sensor:enabled;
     *                    nullopt authors none.
     * @param[in] frameRate Frame rate of every sensor, authored as @c omni:sensor:frameRate; nullopt authors none, so
     *                      the sensors keep their model's default.
     * @return Created batch.
     * @throws std::invalid_argument for empty, duplicate, or unsupported outputs or channels, channels for unselected
     *         outputs, a frame rate whose numerator or denominator is zero or above 2^53, a model schema that is not
     *         applicable, or a path that is not a new literal prim path or overlaps another sensor or product path.
     * @throws std::runtime_error if the context cannot apply IsaacSensorPublicationAPI to a product, or authoring
     *         fails and the created prims cannot all be removed.
     * @throws interfaces::StatusError if the context does not implement IPrim, cannot validate a custom model
     *         schema (eNotSupported), or fails to author the prims.
     */
    static DepthCameraSensor define(
        const std::shared_ptr<interfaces::IContext>& context,
        const interfaces::Paths& paths,
        const std::vector<std::string>& productPaths = {},
        const std::string& modelSchema = "OmniSensorGenericDepthSensorSingleViewAPI",
        const std::optional<std::vector<std::string>>& outputs = std::nullopt,
        const OutputChannels& outputChannels = {},
        const std::optional<std::string>& provider = std::string(RenderedSensor::s_kDefaultProvider),
        std::optional<uint32_t> host = std::nullopt,
        std::optional<bool> enabled = std::nullopt,
        std::optional<interfaces::RationalRate> frameRate = std::nullopt);
};
} // namespace rendered
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
