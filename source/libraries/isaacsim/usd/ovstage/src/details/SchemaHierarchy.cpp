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

#include "SchemaHierarchy.hpp"

#include <string>
#include <unordered_map>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

namespace
{

// Parent of each typed schema, following the UsdGeom, UsdLux, UsdSkel, UsdVol, UsdMedia and UsdPhysics class
// hierarchy and the bundled OmniSensor types. Used for IsA when ancestry metadata is absent,
// and to update ancestry after a directly authored type change.
// clang-format off
const std::unordered_map<std::string, std::string> g_kSchemaParents = {
    { "Imageable",             "Typed" },
    { "Scope",                 "Imageable" },
    { "Xformable",             "Imageable" },
    { "Xform",                 "Xformable" },
    { "Camera",                "Xformable" },
    { "OmniSensor",            "Xformable" },
    { "OmniLidar",             "OmniSensor" },
    { "OmniRadar",             "OmniSensor" },
    { "OmniAcoustic",          "OmniSensor" },
    { "IsaacContactSensor",    "OmniSensor" },
    { "IsaacImuSensor",        "OmniSensor" },
    { "IsaacJointStateSensor", "OmniSensor" },
    { "IsaacRaycastSensor",    "OmniSensor" },
    { "Boundable",             "Xformable" },
    { "PointInstancer",        "Boundable" },
    { "SkelRoot",              "Boundable" },
    { "Skeleton",              "Boundable" },
    { "SpatialAudio",          "Xformable" },
    { "Gprim",                 "Boundable" },
    { "Cube",                  "Gprim" },
    { "Sphere",                "Gprim" },
    { "Cone",                  "Gprim" },
    { "Cylinder",              "Gprim" },
    { "Cylinder_1",            "Gprim" },
    { "Capsule",               "Gprim" },
    { "Capsule_1",             "Gprim" },
    { "Plane",                 "Gprim" },
    { "PointBased",            "Gprim" },
    { "Mesh",                  "PointBased" },
    { "TetMesh",               "PointBased" },
    { "Volume",                "Gprim" },
    { "Points",                "PointBased" },
    { "NurbsPatch",            "PointBased" },
    { "Curves",                "PointBased" },
    { "BasisCurves",           "Curves" },
    { "NurbsCurves",           "Curves" },
    { "HermiteCurves",         "Curves" },
    { "BoundableLightBase",    "Boundable" },
    { "SphereLight",           "BoundableLightBase" },
    { "RectLight",             "BoundableLightBase" },
    { "DiskLight",             "BoundableLightBase" },
    { "CylinderLight",         "BoundableLightBase" },
    { "PortalLight",           "BoundableLightBase" },
    { "NonboundableLightBase", "Xformable" },
    { "DistantLight",          "NonboundableLightBase" },
    { "DomeLight",             "NonboundableLightBase" },
    { "DomeLight_1",           "NonboundableLightBase" },
    { "GeometryLight",         "NonboundableLightBase" },
    { "PhysicsScene",          "Typed" },
    { "PhysicsJoint",          "Imageable" },
    { "PhysicsFixedJoint",     "PhysicsJoint" },
    { "PhysicsRevoluteJoint",  "PhysicsJoint" },
    { "PhysicsPrismaticJoint", "PhysicsJoint" },
    { "PhysicsSphericalJoint", "PhysicsJoint" },
    { "PhysicsDistanceJoint",  "PhysicsJoint" },
};
// clang-format on

} // namespace

std::vector<std::string> getSchemaAncestors(const std::string& typeName)
{
    std::vector<std::string> ancestors;
    auto parent = g_kSchemaParents.find(typeName);
    while (parent != g_kSchemaParents.end())
    {
        ancestors.push_back(parent->second);
        parent = g_kSchemaParents.find(parent->second);
    }
    return ancestors;
}

bool isSchemaTypeOrDerived(const std::string& typeName, const std::string& schemaType)
{
    for (std::string type = typeName; !type.empty();)
    {
        if (type == schemaType)
        {
            return true;
        }
        const auto parent = g_kSchemaParents.find(type);
        type = parent == g_kSchemaParents.end() ? std::string() : parent->second;
    }
    return false;
}

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
