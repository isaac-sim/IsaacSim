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

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{
namespace details
{

/* UsdSkel linear-blend skinning evaluator for lite.gl.
 *
 * Reads only the UsdSkel arrays and relationships that OVPopulation mirrors
 * into ovstage, without OpenUSD. Follows OpenUSD's row-vector linear-blend
 * convention.
 */
class UsdSkelDeformer
{
public:
    using AttributeReader =
        std::function<bool(const std::string& primPath, const std::string& attributeName, std::vector<uint8_t>& output)>;

    explicit UsdSkelDeformer(AttributeReader reader);

    /* Deform points and authored normals in mesh-local space. Normals may be
     * vertex-rate (#points) or face-varying (#faceVertexIndices). Returns true
     * only when a complete inherited UsdSkel binding was evaluated. */
    bool deform(const std::string& meshPath,
                const int* faceVertexIndices,
                size_t faceVertexIndexCount,
                std::vector<float>& points,
                std::vector<float>& normals);

private:
    struct SkeletonPose;

    bool _readAttribute(const std::string& path, const std::string& name, std::vector<uint8_t>& output) const;
    bool _readInheritedAttribute(const std::string& path, const std::string& name, std::vector<uint8_t>& output) const;
    std::string _readInheritedTarget(const std::string& path, const std::string& relationship) const;
    const SkeletonPose* _getPose(const std::string& skeletonPath);

    AttributeReader m_reader;
    std::unordered_map<std::string, std::shared_ptr<SkeletonPose>> m_poseCache;
};

} // namespace details
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
