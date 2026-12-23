// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Attribute interest for raster scene ingestion, not the public data-plane API.
#pragma once
#include <string_view>
#include <array>

namespace ovr::source {
inline constexpr char visibilityAttribute[] = "visibility";
inline constexpr char purposeAttribute[] = "purpose";
inline bool authoredXformAttribute(std::string_view name) {
    return name == "xformOpOrder" || name.rfind("xformOp:", 0) == 0;
}
// Matrix/reset roles retain TransformUpdates' stable numeric order.
inline constexpr std::array transformStateAttributes{
    "localMatrix", "omni:fabric:localMatrix", "omni:xform",
    "omni:fabric:worldMatrix", "worldMatrix",
    "omni:resetXformStack", "omni:fabric:resetXformStack"};
// Latest prototype composition reads exactly these fields, including optional
// defaults that broad discovery may omit at the same ordinal.
inline constexpr std::array prototypeTransformAttributes{
    "omni:fabric:localMatrix", "omni:xform", "omni:fabric:worldMatrix",
    "omni:resetXformStack", "omni:fabric:resetXformStack"};
inline bool transformSceneAttribute(std::string_view name) {
    if (authoredXformAttribute(name)) return true;
    for (const char* field : transformStateAttributes) if (name == field) return true;
    return false;
}
inline constexpr std::array sceneStructureAttributes{
    "usd-prim-type", "usd-schemas", "material:binding", "purpose", "visibility",
    "usd-stage-up-axis", "skel:skeleton",
    // PointInstancer prototype ownership/index and its relative-transform reset.
    "_instancerPath", "_protoIndex", "resetXformStack"};
inline bool structureAndTransformAttribute(std::string_view name) {
    if (transformSceneAttribute(name)) return true;
    for (const char* field : sceneStructureAttributes) if (name == field) return true;
    return false;
}
inline bool rasterSceneAttribute(std::string_view name) {
    // Instance census uses the public instancing API and prototype paths.
    // These population bookkeeping columns have no scene interpretation.
    // Leave them accessible to explicit metadata queries without retaining
    // one row per native instance in the render snapshot.
    if (name == "_protoPrimType" || name == "_instanceMaterialBinding") return false;
    // Simulation state and authored/aggregate bounds are not inputs to the
    // raster scene. Geometry bounds are derived from points and transforms on
    // the GPU. Keep these columns available to on-demand metadata queries,
    // but do not read and retain them for every rendered frame. In Warehouse,
    // extent alone produces thousands of read groups on the initial pull.
    if (name == "extent" || name == "_worldExtent" ||
        name.rfind("physics:", 0) == 0 || name.rfind("physx", 0) == 0 ||
        name.rfind("drive:", 0) == 0 || name.rfind("state:", 0) == 0 ||
        name.rfind("omni:physics:", 0) == 0 ||
        name.rfind("omni:simulation:", 0) == 0) return false;
    // Isaac's transform journal is producer bookkeeping. The authoritative
    // world matrices are separate OVStage columns that remain in this read.
    // Pulling the journal would classify every physics tick as a material or
    // topology delta and force a full scene rebuild.
    if (name == "omni:isaac:transformJournal") return false;
    // Isaac publishes frame handles and metadata back into OVStage. These are
    // renderer outputs, not scene inputs. Discovering them during a population
    // resync must not turn each subsequent publication into a scene rebuild.
    // Keep the namespace boundary exact and preserve on-demand metadata access.
    if (name == "isaacsim:render:frame" ||
        name.rfind("isaacsim:render:frame:", 0) == 0) return false;
    // Population registers hundreds of ray-tracing settings. This renderer
    // has no consumers for those options, so asking OVStage to resolve their
    // types and payloads on each snapshot performs work with no render effect.
    // Keep the existing skip/admission metadata. New supported RTX-namespace
    // options must be added here together with their scene interpretation.
    return name.rfind("omni:rtx:", 0) != 0 ||
        name == "omni:rtx:skip" ||
        name == "omni:rtx:autoExposure:enabled" ||
        name == "omni:rtx:rt:ecoMode:enabled";
}
inline bool nonRasterSceneAttribute(std::string_view name) {
    return !rasterSceneAttribute(name);
}
} // namespace ovr::source
