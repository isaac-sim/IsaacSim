// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/client/prims/sensors/Sensor.hpp>

#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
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
 * @brief Common authoring interface for physics sensors on OmniSensor prims.
 * @details Wrappers retain the context and do not evaluate sensors or acquire readings. define() applies
 *          IsaacSensorPublicationAPI to the products when it authors one of its attributes.
 *          OpenUSD resolves unauthored schema defaults. OVStage reads only authored or populated values.
 *          Products and variables are checked only when accessed, so assets without products can still be wrapped.
 *          Generic attribute operations remain available through Prim.
 */
class ISAACSIM_CLIENT_PRIMS_API PhysicsSensor : public sensors::Sensor
{
public:
    /**
     * @brief Provider token that define() authors when no provider is given: "physics".
     * @details The PROVIDER_TOKEN of isaacsim.sensors.physics.sensor.
     */
    static constexpr char s_kDefaultProvider[] = "physics";

    /** @brief Return the model API for each selected sensor; reject conflicting model APIs.
     * @param[in] indices Optional sensor selection.
     * @return One API schema name per selected sensor.
     * @throws std::invalid_argument if model APIs are absent or conflict.
     * @throws interfaces::StatusError if the backend cannot inspect the schemas.
     */
    std::vector<std::string> getModelSchemas(const std::optional<array::Array>& indices = std::nullopt) const override;

protected:
    /** @brief Wrap physics sensors and check any additional model requirements.
     * @param[in] context Simulation data context retained by the wrapper.
     * @param[in] paths Sensor paths or regular expressions.
     * @param[in] modelSchema Physics model API required on every sensor.
     * @param[in] productPaths One product per sensor, or empty for <sensor>/RenderProduct.
     * @param[in] requiredSchemas Additional API schemas required on every sensor.
     * @param[in] requiredVariables Required inputs on every product. Empty permits assets without products.
     * @throws std::invalid_argument if the model or additional requirements do not match.
     * @throws std::runtime_error if a sensor or required output prim is missing or has the wrong type.
     * @throws interfaces::StatusError if schema inspection or stage access fails.
     */
    PhysicsSensor(std::shared_ptr<interfaces::IContext> context,
                  const interfaces::Paths& paths,
                  const std::string& modelSchema,
                  const std::vector<std::string>& productPaths,
                  std::initializer_list<std::string_view> requiredSchemas = {},
                  std::initializer_list<RenderVarRequirement> requiredVariables = {});

    std::string m_modelSchema; ///< Required physics model API.
};

} // namespace physics
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
