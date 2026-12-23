// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/source/scene_read_context.h"

namespace ovr::provider::collection {

// Typed interface forwarding reads from one sealed source. Ordinary constants
// keep the one-read path; connection payloads never become scalar/asset bytes.
bool read_forwarded_attribute(const ovr::source::SceneReadContext& context,
                              const std::string& prim, const std::string& attr,
                              std::vector<uint8_t>& bytes,
                              ovstage_attribute_semantic_t& semantic, DLDataType& type);
float read_scalar(const ovr::source::SceneReadContext& context,
                  const std::string& prim, const std::string& attr, float fallback);
bool read_float2(const ovr::source::SceneReadContext& context,
                 const std::string& prim, const std::string& attr, float out[2]);
bool read_color3(const ovr::source::SceneReadContext& context,
                 const std::string& prim, const std::string& attr, float out[3]);
bool read_color4(const ovr::source::SceneReadContext& context,
                 const std::string& prim, const std::string& attr, float out[4]);
bool read_bool_attr(const ovr::source::SceneReadContext& context,
                    const std::string& prim, const std::string& attr, bool fallback);
std::string read_asset_resolved(const ovr::source::SceneReadContext& context,
                                const std::string& prim, const std::string& attr);
std::string read_material_token(const ovr::source::SceneReadContext& context,
                                const std::string& prim, const std::string& attr);

// Follow terminal/texture output forwarding without evaluating shader nodes.
// The returned property path retains the selected output channel.
std::string resolve_material_connection(const ovr::source::SceneReadContext& context,
                                        const std::string& target);

} // namespace ovr::provider::collection
