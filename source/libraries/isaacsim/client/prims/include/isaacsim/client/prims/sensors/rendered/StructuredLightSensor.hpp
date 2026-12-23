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

#include <isaacsim/client/prims/lights/RectLight.hpp>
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

/**
 * @brief Batched camera and pattern projectors with explicit application-controlled pattern selection.
 * @details Each camera has a Projector Xform child and one RectLight child per pattern. Projector poses
 *          are relative to the camera. Wrapping accepts explicit projector paths for existing rigs.
 *          The application selects patterns before rendering; this class has no clock or update subscription.
 */
class ISAACSIM_CLIENT_PRIMS_API StructuredLightSensor : public RenderedSensor
{
public:
    /**
     * @brief Wrap existing structured-light rigs without changing them.
     * @param[in] context Simulation data context retained by the wrapper.
     * @param[in] paths Camera paths or regular expressions.
     * @param[in] productPaths One associated product path per camera, or empty for <camera>/RenderProduct.
     * @param[in] projectorPaths Optional projector Xforms, one per camera. Defaults to <camera>/Projector.
     * @details Direct RectLight children are the pattern order, sorted by path; other children are ignored. All
     *          must have ShapingAPI, isProjector enabled, and nonempty pattern and direction textures.
     * @throws std::invalid_argument if the camera batch is invalid as for RenderedSensor, the projector count does not
     *         match the camera count, a projector has no RectLight child, or a pattern light is invalid.
     * @throws std::runtime_error if a camera, product, or projector path is missing or has the wrong prim type.
     * @throws interfaces::StatusError if the context cannot read the projector children or pattern-light attributes.
     */
    StructuredLightSensor(std::shared_ptr<interfaces::IContext> context,
                          const interfaces::Paths& paths,
                          const std::vector<std::string>& productPaths = {},
                          const std::vector<std::string>& projectorPaths = {});

    /**
     * @brief Define complete structured-light rigs and select the first pattern.
     * @param[in] context Simulation data context retained by the wrapper.
     * @param[in] paths New camera paths.
     * @param[in] patternTextures Nonempty texture paths, shared across the batch in pattern order.
     * @param[in] directionTexture Nonempty projector direction texture asset path, authored as given.
     * @param[in] productPaths One product path per camera, or empty for <camera>/RenderProduct. Products must be
     *            outside the projector subtree.
     * @param[in] modelSchema Registered camera model API.
     * @param[in] outputs Camera RenderVar source names; nullopt selects LdrColor.
     * @param[in] outputChannels Channel selections; camera image outputs do not accept channels.
     * @param[in] provider Sensor participant provider token authored as @c isaac:sensor:provider on every
     *                     product, s_kDefaultProvider by default; nullopt authors none.
     * @param[in] host Sensor participant host authored as @c isaac:sensor:host on every product; nullopt
     *                 authors none.
     * @param[in] enabled Whether sensor participants serve every product, authored as @c isaac:sensor:enabled;
     *                    nullopt authors none.
     * @param[in] frameRate Frame rate of every sensor, authored as @c omni:sensor:frameRate; nullopt authors none, so
     *                      the sensors keep their model's default. Checked before any prim is authored.
     * @return New rigs, with projector intensity 150000 and width/height 1 scene unit.
     * @details Customize lenses, projector poses and lights through the returned wrappers. Assets are resolved
     *          by the application renderer. This method does not download assets or check texture dimensions.
     *          If authoring fails after prims were created, the prims created by this call are removed.
     * @throws std::invalid_argument if a texture path is empty, a product is inside a projector subtree, the output
     *         or channel selection is invalid, the frame rate's numerator or denominator is zero or above 2^53, the
     *         model schema is not applicable, or a path is not a new literal prim path or overlaps another sensor or
     *         product path.
     * @throws std::runtime_error if the context cannot apply IsaacSensorPublicationAPI to a product, or authoring
     *         fails and the created prims cannot all be removed.
     * @throws interfaces::StatusError if the context does not implement IPrim, cannot validate a custom model
     *         schema (eNotSupported), or fails to author the prims.
     */
    static StructuredLightSensor define(
        const std::shared_ptr<interfaces::IContext>& context,
        const interfaces::Paths& paths,
        const std::vector<std::string>& patternTextures,
        const std::string& directionTexture,
        const std::vector<std::string>& productPaths = {},
        const std::string& modelSchema = "OmniSensorAPI",
        const std::optional<std::vector<std::string>>& outputs = std::nullopt,
        const OutputChannels& outputChannels = {},
        const std::optional<std::string>& provider = std::string(RenderedSensor::s_kDefaultProvider),
        std::optional<uint32_t> host = std::nullopt,
        std::optional<bool> enabled = std::nullopt,
        std::optional<interfaces::RationalRate> frameRate = std::nullopt);

    /** @brief Wrap projector transforms in sensor order. @return Batched projector transforms. */
    prims::Xform getProjectors() const;

    /** @brief Wrap all pattern lights in sensor/pattern order. @return Flattened batch of lights. */
    prims::lights::RectLight getPatternLights() const;

    /** @brief Return pattern paths per sensor. @return One ordered path list per camera. */
    const std::vector<std::vector<std::string>>& getPatternPaths() const;

    /**
     * @brief Select a visible pattern per camera without changing light intensity.
     * @param[in] activePatterns Integer pattern indices broadcastable to (N, 1). -1 hides all patterns.
     * @param[in] indices Optional camera selection.
     * @details Authors the pattern lights' visibility: inherited for the selected pattern, invisible for the others.
     * @throws std::invalid_argument if @p activePatterns cannot be broadcast to (N, 1), or a value is not finite, is
     *         fractional, is below -1, or is not an available pattern index, before any mutation.
     * @throws std::out_of_range if an index in indices is out of range.
     */
    void setActivePatterns(const array::Array& activePatterns,
                           const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the visible pattern of each selected camera.
     * @param[in] indices Optional camera selection.
     * @return Int32 (N, 1) pattern indices: the first pattern light that is not invisible, or -1 if all are.
     * @throws std::out_of_range if an index in indices is out of range.
     * @throws interfaces::StatusError if the context cannot read the visibility of the pattern lights.
     */
    array::Array getActivePatterns(const std::optional<array::Array>& indices = std::nullopt) const;

private:
    std::vector<std::string> m_projectorPaths;
    std::vector<std::vector<std::string>> m_patternPaths;
};

} // namespace rendered
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
