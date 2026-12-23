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

#include <isaacsim/context/usd/Export.h>

#include <string_view>

namespace isaacsim::context::usd::details
{

/**
 * @brief Checks whether a write that UsdContext hands to a simulation running over an OVStage stage changes other
 * attributes than the one written, or is refused.
 * @details UsdContext::write() converts mass fields and articulation attributes into the attributes the stage stores,
 * and packed world poses into transforms, and refuses the generated `xform:` attributes, which need direct stage
 * authoring. A write that bypasses UsdContext, such as a batch of run input, would store such an attribute under its
 * own name instead. These are also the names whose `has` query predicates UsdContext resolves itself, such as
 * `has("xform:local:translation")` selecting every Xformable prim, where World State would test a stored attribute.
 *
 * @param[in] attribute Attribute name.
 *
 * @return True for mass fields, packed world poses, articulation attributes and generated `xform:` attributes.
 */
ISAACSIM_CONTEXT_USD_API bool isConvertedForRun(std::string_view attribute);

/**
 * @brief Checks whether an attribute is a transform attribute that UsdContext generates for an OVStage stage from the
 * transforms the stage stores (`xform:local:`, `xform:world:` and `xform:op-order:reset` names).
 *
 * @param[in] attribute Attribute name.
 *
 * @return True for a generated `xform:` attribute.
 */
ISAACSIM_CONTEXT_USD_API bool isGeneratedTransform(std::string_view attribute);

} // namespace isaacsim::context::usd::details
