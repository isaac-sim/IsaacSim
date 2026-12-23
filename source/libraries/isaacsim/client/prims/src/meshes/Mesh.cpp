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

#include "../details/Arguments.hpp"
#include "MeshUtils.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/meshes/Mesh.hpp>
#include <isaacsim/client/prims/meshes/PointBased.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/details/TransformMath.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace meshes
{

namespace
{

using details::computeExtent;
using details::resolveItem;

// The primitive generators below mirror the evaluators of the 'omni.kit.primitive.mesh' Kit extension, which is the
// implementation the Python 'Mesh' class reaches through the 'CreateMeshPrimWithDefaultXformCommand' command.
// They only emit Z-up geometry: the winding order and texture coordinates of the Y-up variants differ, and Isaac Sim
// stages are Z-up.

using isaacsim::common::ovstage::details::cross;
using isaacsim::common::ovstage::details::g_kPi;
using isaacsim::common::ovstage::details::normalized;
using isaacsim::common::ovstage::details::Vector3;

using Vector2 = std::array<double, 2>;

// Face-varying geometry of a generated primitive. 'points' is XYZ-interleaved and 'textureCoordinates' is
// UV-interleaved. 'points' holds one entry per mesh vertex, while 'normals' and 'textureCoordinates' hold one entry
// per *face* vertex, that is, one per element of 'faceVertexIndices'.
struct MeshData
{
    std::vector<float> points;
    std::vector<float> normals;
    std::vector<float> textureCoordinates;
    std::vector<int64_t> faceVertexIndices;
    std::vector<int64_t> faceVertexCounts;
};

// Which pair of axes a quad grid spans, named after the axis it faces along.
enum class GridAxis
{
    eX,
    eY,
    eZ
};

// Geometry is computed in double precision and only narrowed to float when it is appended, since USD stores mesh
// points, normals and texture coordinates as single precision.
void appendVector2(std::vector<float>& values, const Vector2& value)
{
    values.push_back(static_cast<float>(value[0]));
    values.push_back(static_cast<float>(value[1]));
}

void appendVector3(std::vector<float>& values, const Vector3& value)
{
    values.push_back(static_cast<float>(value[0]));
    values.push_back(static_cast<float>(value[1]));
    values.push_back(static_cast<float>(value[2]));
}

Vector3 readVector3(const std::vector<float>& values, int64_t index)
{
    const std::size_t offset = 3 * static_cast<std::size_t>(index);
    return { values[offset], values[offset + 1], values[offset + 2] };
}

Vector3 scaleAndOffsetPoint(const Vector3& point, const Vector3& origin, double scale)
{
    return { scale * point[0] + origin[0], scale * point[1] + origin[1], scale * point[2] + origin[2] };
}

// Reverse the orientation of every face by reversing all of its vertices but the first. 'values' is a flat buffer of
// 'stride' components per face vertex, laid out face after face in the order given by 'faceVertexCounts'.
template <typename T>
void modifyWindingOrder(const std::vector<int64_t>& faceVertexCounts, std::vector<T>& values, std::size_t stride)
{
    std::size_t offset = 0;
    for (int64_t count : faceVertexCounts)
    {
        if (count >= 3)
        {
            std::size_t low = offset + 1;
            std::size_t high = offset + static_cast<std::size_t>(count) - 1;
            for (; low < high; ++low, --high)
            {
                for (std::size_t component = 0; component < stride; ++component)
                {
                    std::swap(values[low * stride + component], values[high * stride + component]);
                }
            }
        }
        offset += static_cast<std::size_t>(count);
    }
}

// Points of a unit circle on the XY plane, in the order the disk cap and the cylinder body both rely on.
std::vector<Vector3> generateCirclePoints(int64_t pointCount, double delta)
{
    std::vector<Vector3> points;
    points.reserve(static_cast<std::size_t>(pointCount));
    for (int64_t i = 0; i < pointCount; ++i)
    {
        const double theta = static_cast<double>(i) * delta * 2.0 * g_kPi;
        points.push_back({ std::cos(theta), std::sin(theta), 0.0 });
    }
    return points;
}

// Disk centered on 'centerPoint', tessellated as a fan of 'segmentCount' triangles around its center. The rim points
// come first so that a caller can share them with an adjoining body, and the center point comes last.
MeshData buildDisk(const Vector3& centerPoint, int64_t segmentCount, double halfScale)
{
    MeshData data;
    const Vector3 center = scaleAndOffsetPoint(centerPoint, { 0.0, 0.0, 0.0 }, halfScale);
    for (const Vector3& circlePoint : generateCirclePoints(segmentCount, 1.0 / static_cast<double>(segmentCount)))
    {
        appendVector3(data.points, scaleAndOffsetPoint(circlePoint, center, halfScale));
    }
    appendVector3(data.points, center);

    const int64_t centerIndex = segmentCount;
    const auto calculateTextureCoordinate = [&](int64_t index) -> Vector2
    {
        // Undo the scale to bring the point back onto [-1, 1], then map that onto [0, 1].
        const Vector3 point = readVector3(data.points, index);
        return { (point[0] / halfScale + 1.0) / 2.0, (point[1] / halfScale + 1.0) / 2.0 };
    };
    for (int64_t segment = 0; segment < segmentCount; ++segment)
    {
        const int64_t first = segment;
        const int64_t second = (segment + 1) % segmentCount;
        appendVector2(data.textureCoordinates, calculateTextureCoordinate(first));
        appendVector2(data.textureCoordinates, calculateTextureCoordinate(second));
        appendVector2(data.textureCoordinates, calculateTextureCoordinate(centerIndex));
        data.faceVertexIndices.insert(data.faceVertexIndices.end(), { first, second, centerIndex });
        data.faceVertexCounts.push_back(3);
        for (int64_t vertex = 0; vertex < 3; ++vertex)
        {
            appendVector3(data.normals, { 0.0, 0.0, 1.0 });
        }
    }
    return data;
}

// Planar grid of 'uPatches' by 'vPatches' quads, centered on 'origin' and spanning '2 * halfScale' along both of the
// axes that 'axis' does not face along.
MeshData buildQuadGrid(const Vector3& origin, double halfScale, int64_t uPatches, int64_t vPatches, GridAxis axis)
{
    const int64_t uVertexCount = uPatches + 1;
    const int64_t vVertexCount = vPatches + 1;
    const double uDelta = 1.0 / static_cast<double>(uPatches);
    const double vDelta = 1.0 / static_cast<double>(vPatches);
    const double uStep = 2.0 * halfScale * uDelta;
    const double vStep = 2.0 * halfScale * vDelta;

    Vector3 bottomLeft{};
    Vector3 uDirection{};
    Vector3 vDirection{};
    Vector3 normal{};
    switch (axis)
    {
    case GridAxis::eX:
        bottomLeft = { origin[0], origin[1] - halfScale, origin[2] - halfScale };
        uDirection = { 0.0, 1.0, 0.0 };
        vDirection = { 0.0, 0.0, 1.0 };
        normal = { 1.0, 0.0, 0.0 };
        break;
    case GridAxis::eY:
        bottomLeft = { origin[0] - halfScale, origin[1], origin[2] - halfScale };
        uDirection = { 1.0, 0.0, 0.0 };
        vDirection = { 0.0, 0.0, 1.0 };
        normal = { 0.0, 1.0, 0.0 };
        break;
    case GridAxis::eZ:
        bottomLeft = { origin[0] - halfScale, origin[1] - halfScale, origin[2] };
        uDirection = { 1.0, 0.0, 0.0 };
        vDirection = { 0.0, 1.0, 0.0 };
        normal = { 0.0, 0.0, 1.0 };
        break;
    }

    MeshData data;
    for (int64_t j = 0; j < vVertexCount; ++j)
    {
        for (int64_t i = 0; i < uVertexCount; ++i)
        {
            const double u = static_cast<double>(i) * uStep;
            const double v = static_cast<double>(j) * vStep;
            appendVector3(data.points, { bottomLeft[0] + u * uDirection[0] + v * vDirection[0],
                                         bottomLeft[1] + u * uDirection[1] + v * vDirection[1],
                                         bottomLeft[2] + u * uDirection[2] + v * vDirection[2] });
        }
    }

    // Unlike the disk, cylinder and torus, the grid does not wrap around, so every corner has its own vertex.
    const auto calculateIndex = [&](int64_t i, int64_t j) { return j * uVertexCount + i; };
    const auto calculateTextureCoordinate = [&](int64_t i, int64_t j) -> Vector2
    {
        const double u = static_cast<double>(i) * uDelta;
        // The Y-facing grid is the only one whose V runs back towards the origin.
        if (axis == GridAxis::eY)
        {
            return { u, 1.0 - static_cast<double>(j) * vDelta };
        }
        return { u, static_cast<double>(j) * vDelta };
    };

    for (int64_t j = 0; j < vPatches; ++j)
    {
        for (int64_t i = 0; i < uPatches; ++i)
        {
            const int64_t index00 = calculateIndex(i, j);
            const int64_t index10 = calculateIndex(i + 1, j);
            const int64_t index11 = calculateIndex(i + 1, j + 1);
            const int64_t index01 = calculateIndex(i, j + 1);

            // The Z-facing grid winds along U first; the other two wind along V first to keep their normals outwards.
            if (axis == GridAxis::eZ)
            {
                appendVector2(data.textureCoordinates, calculateTextureCoordinate(i, j));
                appendVector2(data.textureCoordinates, calculateTextureCoordinate(i + 1, j));
                appendVector2(data.textureCoordinates, calculateTextureCoordinate(i + 1, j + 1));
                appendVector2(data.textureCoordinates, calculateTextureCoordinate(i, j + 1));
                data.faceVertexIndices.insert(data.faceVertexIndices.end(), { index00, index10, index11, index01 });
            }
            else
            {
                appendVector2(data.textureCoordinates, calculateTextureCoordinate(i, j));
                appendVector2(data.textureCoordinates, calculateTextureCoordinate(i, j + 1));
                appendVector2(data.textureCoordinates, calculateTextureCoordinate(i + 1, j + 1));
                appendVector2(data.textureCoordinates, calculateTextureCoordinate(i + 1, j));
                data.faceVertexIndices.insert(data.faceVertexIndices.end(), { index00, index01, index11, index10 });
            }
            data.faceVertexCounts.push_back(4);
            for (int64_t vertex = 0; vertex < 4; ++vertex)
            {
                appendVector3(data.normals, normal);
            }
        }
    }
    return data;
}

// Close one end of a cone or cylinder body with a disk cap. The cap reuses the body's rim vertices, which start at
// 'rimStartIndex', so only the disk's remaining points are appended.
void appendCap(MeshData& data,
               const Vector3& centerPoint,
               int64_t rimStartIndex,
               int64_t uPatches,
               double halfScale,
               bool invertWindingOrder)
{
    MeshData cap = buildDisk(centerPoint, uPatches, halfScale);
    const int64_t bodyPointCount = static_cast<int64_t>(data.points.size() / 3);

    data.points.insert(data.points.end(), cap.points.begin() + 3 * uPatches, cap.points.end());
    data.faceVertexCounts.insert(data.faceVertexCounts.end(), cap.faceVertexCounts.begin(), cap.faceVertexCounts.end());
    // The cap is flat, so every one of its face vertices shares the normal that points away from the body.
    const Vector3 capNormal = normalized(centerPoint);
    for (std::size_t i = 0; i < cap.faceVertexIndices.size(); ++i)
    {
        appendVector3(data.normals, capNormal);
    }

    for (int64_t& index : cap.faceVertexIndices)
    {
        index += index >= uPatches ? bodyPointCount - uPatches : rimStartIndex;
    }
    if (invertWindingOrder)
    {
        modifyWindingOrder(cap.faceVertexCounts, cap.faceVertexIndices, 1);
        modifyWindingOrder(cap.faceVertexCounts, cap.textureCoordinates, 2);
        for (std::size_t i = 0; i < cap.textureCoordinates.size(); i += 2)
        {
            appendVector2(data.textureCoordinates, { cap.textureCoordinates[i], 1.0 - cap.textureCoordinates[i + 1] });
        }
    }
    else
    {
        data.textureCoordinates.insert(
            data.textureCoordinates.end(), cap.textureCoordinates.begin(), cap.textureCoordinates.end());
    }
    data.faceVertexIndices.insert(
        data.faceVertexIndices.end(), cap.faceVertexIndices.begin(), cap.faceVertexIndices.end());
}

// Each generator tessellates its primitive with the patch counts of the reference evaluators' default settings.

MeshData generatePlane(double halfScale)
{
    return buildQuadGrid({ 0.0, 0.0, 0.0 }, halfScale, 1, 1, GridAxis::eZ);
}

MeshData generateDisk(double halfScale)
{
    constexpr int64_t segmentCount = 32;
    return buildDisk({ 0.0, 0.0, 0.0 }, segmentCount, halfScale);
}

MeshData generateSphere(double halfScale)
{
    constexpr int64_t uPatches = 32;
    constexpr int64_t vPatches = 16;

    const double uDelta = 1.0 / static_cast<double>(uPatches);
    const double vDelta = 1.0 / static_cast<double>(vPatches);
    const int64_t uVertexCount = uPatches;
    const int64_t vVertexCount = vPatches + 1;

    // Both poles are single points; the rings in between carry 'uVertexCount' points each.
    MeshData data;
    appendVector3(data.points, scaleAndOffsetPoint({ 0.0, 0.0, -1.0 }, { 0.0, 0.0, 0.0 }, halfScale));
    for (int64_t j = 1; j < vVertexCount - 1; ++j)
    {
        const double phi = (static_cast<double>(j) * vDelta - 0.5) * g_kPi;
        const double cosinePhi = std::cos(phi);
        for (int64_t i = 0; i < uVertexCount; ++i)
        {
            const double theta = static_cast<double>(i) * uDelta * 2.0 * g_kPi;
            appendVector3(data.points, scaleAndOffsetPoint(
                                           { cosinePhi * std::cos(theta), cosinePhi * std::sin(theta), std::sin(phi) },
                                           { 0.0, 0.0, 0.0 }, halfScale));
        }
    }
    appendVector3(data.points, scaleAndOffsetPoint({ 0.0, 0.0, 1.0 }, { 0.0, 0.0, 0.0 }, halfScale));

    const int64_t northPoleIndex = static_cast<int64_t>(data.points.size() / 3) - 1;
    const auto calculateIndex = [&](int64_t i, int64_t j) -> int64_t
    {
        if (j == 0)
        {
            return 0;
        }
        if (j == vVertexCount - 1)
        {
            return northPoleIndex;
        }
        return (j - 1) * uVertexCount + (i < uVertexCount ? i : 0) + 1;
    };
    const auto calculateTextureCoordinate = [&](int64_t i, int64_t j) -> Vector2 {
        return { static_cast<double>(i) * uDelta, static_cast<double>(j) * vDelta };
    };

    for (int64_t j = 0; j < vPatches; ++j)
    {
        for (int64_t i = 0; i < uPatches; ++i)
        {
            const int64_t index00 = calculateIndex(i, j);
            const int64_t index10 = calculateIndex(i + 1, j);
            const int64_t index11 = calculateIndex(i + 1, j + 1);
            const int64_t index01 = calculateIndex(i, j + 1);

            // At either pole two of the corners collapse onto the same point, leaving a triangle.
            std::array<int64_t, 4> faceIndices{};
            std::array<Vector2, 4> faceCoordinates{};
            std::size_t faceVertexCount = 0;
            if (index11 == index01)
            {
                faceIndices = { index00, index10, index01 };
                faceCoordinates = { calculateTextureCoordinate(i, j), calculateTextureCoordinate(i + 1, j),
                                    calculateTextureCoordinate(i, j + 1) };
                faceVertexCount = 3;
            }
            else if (index00 == index10)
            {
                faceIndices = { index00, index11, index01 };
                faceCoordinates = { calculateTextureCoordinate(i, j), calculateTextureCoordinate(i + 1, j + 1),
                                    calculateTextureCoordinate(i, j + 1) };
                faceVertexCount = 3;
            }
            else
            {
                faceIndices = { index00, index10, index11, index01 };
                faceCoordinates = { calculateTextureCoordinate(i, j), calculateTextureCoordinate(i + 1, j),
                                    calculateTextureCoordinate(i + 1, j + 1), calculateTextureCoordinate(i, j + 1) };
                faceVertexCount = 4;
            }

            data.faceVertexIndices.insert(
                data.faceVertexIndices.end(), faceIndices.begin(), faceIndices.begin() + faceVertexCount);
            data.faceVertexCounts.push_back(static_cast<int64_t>(faceVertexCount));
            for (std::size_t vertex = 0; vertex < faceVertexCount; ++vertex)
            {
                appendVector2(data.textureCoordinates, faceCoordinates[vertex]);
            }
            // On a sphere centered on the origin the position also points along the surface normal.
            for (std::size_t vertex = 0; vertex < faceVertexCount; ++vertex)
            {
                appendVector3(data.normals, normalized(readVector3(data.points, faceIndices[vertex])));
            }
        }
    }
    return data;
}

MeshData generateTorus(double halfScale)
{
    constexpr int64_t uPatches = 32;
    constexpr int64_t vPatches = 32;
    constexpr double holeRadius = 1.0;
    constexpr double tubeRadius = 0.5;
    const double uDelta = 1.0 / static_cast<double>(uPatches);
    const double vDelta = 1.0 / static_cast<double>(vPatches);
    const int64_t uVertexCount = uPatches;
    const int64_t vVertexCount = vPatches;

    MeshData data;
    std::vector<Vector3> vertexNormals;
    vertexNormals.reserve(static_cast<std::size_t>(uVertexCount * vVertexCount));
    for (int64_t j = 0; j < vVertexCount; ++j)
    {
        const double phi = static_cast<double>(j) * vDelta * 2.0 * g_kPi - 0.5 * g_kPi;
        const double tubeCosinePhi = tubeRadius * std::cos(phi);
        for (int64_t i = 0; i < uVertexCount; ++i)
        {
            const double theta = static_cast<double>(i) * uDelta * 2.0 * g_kPi;
            const Vector3 point = { (holeRadius + tubeCosinePhi) * std::cos(theta),
                                    (holeRadius + tubeCosinePhi) * std::sin(theta), tubeRadius * std::sin(phi) };
            // The normal points from the center of the tube out to the surface.
            const Vector3 tubeCenter = { holeRadius * std::cos(theta), holeRadius * std::sin(theta), 0.0 };
            vertexNormals.push_back(
                normalized({ point[0] - tubeCenter[0], point[1] - tubeCenter[1], point[2] - tubeCenter[2] }));
            appendVector3(data.points, scaleAndOffsetPoint(point, { 0.0, 0.0, 0.0 }, halfScale));
        }
    }

    // Both directions wrap around, so the last patch of each row and column closes back onto the first vertex.
    const auto calculateIndex = [&](int64_t i, int64_t j)
    { return (j < vVertexCount ? j : 0) * uVertexCount + (i < uVertexCount ? i : 0); };
    const auto calculateTextureCoordinate = [&](int64_t i, int64_t j) -> Vector2
    {
        return { i < uVertexCount ? static_cast<double>(i) * uDelta : 1.0,
                 j < vVertexCount ? static_cast<double>(j) * vDelta : 1.0 };
    };

    for (int64_t j = 0; j < vPatches; ++j)
    {
        for (int64_t i = 0; i < uPatches; ++i)
        {
            const std::array<int64_t, 4> faceIndices = { calculateIndex(i, j), calculateIndex(i + 1, j),
                                                         calculateIndex(i + 1, j + 1), calculateIndex(i, j + 1) };
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i, j));
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i + 1, j));
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i + 1, j + 1));
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i, j + 1));
            data.faceVertexIndices.insert(data.faceVertexIndices.end(), faceIndices.begin(), faceIndices.end());
            data.faceVertexCounts.push_back(4);
            for (int64_t index : faceIndices)
            {
                appendVector3(data.normals, vertexNormals[static_cast<std::size_t>(index)]);
            }
        }
    }
    return data;
}

// The cone is the only primitive whose reference tessellation setting does not default to 1: 'v_scale' defaults to 3,
// so an untouched cone is three patches tall.
MeshData generateCone(double halfScale)
{
    constexpr int64_t uPatches = 64;
    constexpr int64_t vPatches = 3;
    constexpr double height = 2.0;
    // The tip is pulled just short of v = 1 to keep the surface derivatives that define the normals finite.
    constexpr double apexEpsilon = 0.00001;
    const double uDelta = 1.0 / static_cast<double>(uPatches);
    const double vDelta = (1.0 - apexEpsilon) / static_cast<double>(vPatches);
    const int64_t uVertexCount = uPatches;
    const int64_t vVertexCount = vPatches + 1;

    MeshData data;
    std::vector<Vector3> vertexNormals;
    vertexNormals.reserve(static_cast<std::size_t>(uVertexCount * vVertexCount));
    for (int64_t j = 0; j < vVertexCount; ++j)
    {
        const double v = static_cast<double>(j) * vDelta;
        for (int64_t i = 0; i < uVertexCount; ++i)
        {
            const double theta = static_cast<double>(i) * uDelta * 2.0 * g_kPi;
            const double x = (1.0 - v) * std::cos(theta);
            const double y = (1.0 - v) * std::sin(theta);
            const Vector3 partialU = { -2.0 * g_kPi * y, 2.0 * g_kPi * x, 0.0 };
            const Vector3 partialV = { -x / (1.0 - v), -y / (1.0 - v), height };
            vertexNormals.push_back(normalized(cross(partialU, partialV)));
            appendVector3(data.points, scaleAndOffsetPoint({ x, y, v * height - 1.0 }, { 0.0, 0.0, 0.0 }, halfScale));
        }
    }

    const auto calculateIndex = [&](int64_t i, int64_t j) { return j * uVertexCount + (i < uVertexCount ? i : 0); };
    const auto calculateTextureCoordinate = [&](int64_t i, int64_t j) -> Vector2
    {
        return { i < uVertexCount ? static_cast<double>(i) * uDelta : 1.0,
                 j != vVertexCount - 1 ? static_cast<double>(j) * vDelta : 1.0 };
    };

    for (int64_t j = 0; j < vPatches; ++j)
    {
        for (int64_t i = 0; i < uPatches; ++i)
        {
            const std::array<int64_t, 4> faceIndices = { calculateIndex(i, j), calculateIndex(i + 1, j),
                                                         calculateIndex(i + 1, j + 1), calculateIndex(i, j + 1) };
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i, j));
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i + 1, j));
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i + 1, j + 1));
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i, j + 1));
            data.faceVertexIndices.insert(data.faceVertexIndices.end(), faceIndices.begin(), faceIndices.end());
            data.faceVertexCounts.push_back(4);
            for (int64_t index : faceIndices)
            {
                appendVector3(data.normals, vertexNormals[static_cast<std::size_t>(index)]);
            }
        }
    }

    // The apex ring has collapsed to a near-point, so its cap needs a single ring; the base gets the full one.
    const int64_t apexRimStartIndex = static_cast<int64_t>(data.points.size() / 3) - uVertexCount;
    appendCap(data, { 0.0, 0.0, 1.0 - apexEpsilon }, apexRimStartIndex, uPatches, halfScale, false);
    appendCap(data, { 0.0, 0.0, -1.0 }, 0, uPatches, halfScale, true);
    return data;
}

MeshData generateCylinder(double halfScale)
{
    constexpr int64_t uPatches = 32;
    constexpr int64_t vPatches = 1;

    const double uDelta = 1.0 / static_cast<double>(uPatches);
    const double vDelta = 1.0 / static_cast<double>(vPatches);
    const int64_t uVertexCount = uPatches;
    const int64_t vVertexCount = vPatches + 1;

    MeshData data;
    const std::vector<Vector3> circlePoints = generateCirclePoints(uVertexCount, uDelta);
    for (int64_t j = 0; j < vVertexCount; ++j)
    {
        const double v = static_cast<double>(j) * vDelta;
        for (int64_t i = 0; i < uVertexCount; ++i)
        {
            Vector3 point = circlePoints[static_cast<std::size_t>(i)];
            point[2] = 2.0 * (v - 0.5);
            appendVector3(data.points, scaleAndOffsetPoint(point, { 0.0, 0.0, 0.0 }, halfScale));
        }
    }

    const auto calculateIndex = [&](int64_t i, int64_t j)
    { return (j < vVertexCount ? j : 0) * uVertexCount + (i < uVertexCount ? i : 0); };
    const auto calculateTextureCoordinate = [&](int64_t i, int64_t j) -> Vector2
    {
        return { i < uVertexCount ? static_cast<double>(i) * uDelta : 1.0,
                 j < vVertexCount ? static_cast<double>(j) * vDelta : 1.0 };
    };

    for (int64_t j = 0; j < vPatches; ++j)
    {
        for (int64_t i = 0; i < uPatches; ++i)
        {
            const std::array<int64_t, 4> faceIndices = { calculateIndex(i, j), calculateIndex(i + 1, j),
                                                         calculateIndex(i + 1, j + 1), calculateIndex(i, j + 1) };
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i, j));
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i + 1, j));
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i + 1, j + 1));
            appendVector2(data.textureCoordinates, calculateTextureCoordinate(i, j + 1));
            data.faceVertexIndices.insert(data.faceVertexIndices.end(), faceIndices.begin(), faceIndices.end());
            data.faceVertexCounts.push_back(4);
            // The side normal is the point pushed onto the XY plane, since the cylinder axis is Z.
            for (int64_t index : faceIndices)
            {
                const Vector3 point = readVector3(data.points, index);
                appendVector3(data.normals, normalized({ point[0], point[1], 0.0 }));
            }
        }
    }

    // Resolve the top rim before either cap appends points, so that it still refers to the body's last ring.
    const int64_t topRimStartIndex = static_cast<int64_t>(data.points.size() / 3) - uVertexCount;
    appendCap(data, { 0.0, 0.0, -1.0 }, 0, uPatches, halfScale, true);
    appendCap(data, { 0.0, 0.0, 1.0 }, topRimStartIndex, uPatches, halfScale, false);
    return data;
}

MeshData generateCube(double halfScale)
{
    constexpr int64_t uPatches = 1;
    constexpr int64_t vPatches = 1;
    constexpr int64_t wPatches = 1;

    // Each grid is built once at the near face and reused for the opposite one by offsetting it across the cube.
    const MeshData frontGrid = buildQuadGrid({ 0.0, 0.0, halfScale }, halfScale, uPatches, vPatches, GridAxis::eZ);
    const MeshData bottomGrid = buildQuadGrid({ 0.0, -halfScale, 0.0 }, halfScale, uPatches, wPatches, GridAxis::eY);
    const MeshData leftGrid = buildQuadGrid({ -halfScale, 0.0, 0.0 }, halfScale, vPatches, wPatches, GridAxis::eX);

    MeshData data;
    // 'remapCoordinate' rotates or mirrors the grid's texture coordinates onto the face's own UV convention.
    const auto appendFace = [&](const MeshData& grid, const Vector3& offset, const Vector3& normal,
                                bool invertWindingOrder, auto&& remapCoordinate)
    {
        const int64_t baseIndex = static_cast<int64_t>(data.points.size() / 3);
        for (std::size_t i = 0; i < grid.points.size(); i += 3)
        {
            appendVector3(data.points, { grid.points[i] + offset[0], grid.points[i + 1] + offset[1],
                                         grid.points[i + 2] + offset[2] });
        }
        for (std::size_t i = 0; i < grid.normals.size(); i += 3)
        {
            appendVector3(data.normals, normal);
        }

        std::vector<int64_t> faceIndices = grid.faceVertexIndices;
        std::vector<float> coordinates = grid.textureCoordinates;
        for (int64_t& index : faceIndices)
        {
            index += baseIndex;
        }
        if (invertWindingOrder)
        {
            modifyWindingOrder(grid.faceVertexCounts, faceIndices, 1);
            modifyWindingOrder(grid.faceVertexCounts, coordinates, 2);
        }
        for (std::size_t i = 0; i < coordinates.size(); i += 2)
        {
            appendVector2(data.textureCoordinates, remapCoordinate(Vector2{ coordinates[i], coordinates[i + 1] }));
        }
        data.faceVertexIndices.insert(data.faceVertexIndices.end(), faceIndices.begin(), faceIndices.end());
        data.faceVertexCounts.insert(
            data.faceVertexCounts.end(), grid.faceVertexCounts.begin(), grid.faceVertexCounts.end());
    };

    const auto keepCoordinate = [](Vector2 coordinate) { return coordinate; };
    const auto mirrorU = [](Vector2 coordinate) { return Vector2{ 1.0 - coordinate[0], coordinate[1] }; };
    const auto mirrorV = [](Vector2 coordinate) { return Vector2{ coordinate[0], 1.0 - coordinate[1] }; };
    const auto swapUV = [](Vector2 coordinate) { return Vector2{ coordinate[1], coordinate[0] }; };
    const auto swapAndMirrorUV = [](Vector2 coordinate) { return Vector2{ 1.0 - coordinate[1], coordinate[0] }; };

    appendFace(frontGrid, { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 1.0 }, false, keepCoordinate);
    appendFace(frontGrid, { 0.0, 0.0, -2.0 * halfScale }, { 0.0, 0.0, -1.0 }, true, mirrorU);
    appendFace(bottomGrid, { 0.0, 2.0 * halfScale, 0.0 }, { 0.0, 1.0, 0.0 }, false, keepCoordinate);
    appendFace(bottomGrid, { 0.0, 0.0, 0.0 }, { 0.0, -1.0, 0.0 }, true, mirrorV);
    appendFace(leftGrid, { 0.0, 0.0, 0.0 }, { -1.0, 0.0, 0.0 }, false, swapUV);
    appendFace(leftGrid, { 2.0 * halfScale, 0.0, 0.0 }, { 1.0, 0.0, 0.0 }, true, swapAndMirrorUV);

    // Weld the vertices that adjacent faces duplicate along the cube's edges. Cube point counts stay small enough
    // that the quadratic scan costs less than building a spatial index.
    constexpr double weldToleranceSquared = 1e-6 * 1e-6;
    const int64_t pointCount = static_cast<int64_t>(data.points.size() / 3);
    std::vector<int64_t> remappedIndices(static_cast<std::size_t>(pointCount), -1);
    std::vector<float> weldedPoints;
    weldedPoints.reserve(data.points.size());
    for (int64_t i = 0; i < pointCount; ++i)
    {
        if (remappedIndices[static_cast<std::size_t>(i)] != -1)
        {
            continue;
        }
        const Vector3 point = readVector3(data.points, i);
        appendVector3(weldedPoints, point);
        const int64_t weldedIndex = static_cast<int64_t>(weldedPoints.size() / 3) - 1;
        remappedIndices[static_cast<std::size_t>(i)] = weldedIndex;
        for (int64_t j = i + 1; j < pointCount; ++j)
        {
            if (remappedIndices[static_cast<std::size_t>(j)] != -1)
            {
                continue;
            }
            const Vector3 other = readVector3(data.points, j);
            const Vector3 difference = { other[0] - point[0], other[1] - point[1], other[2] - point[2] };
            const double distanceSquared =
                difference[0] * difference[0] + difference[1] * difference[1] + difference[2] * difference[2];
            if (distanceSquared <= weldToleranceSquared)
            {
                remappedIndices[static_cast<std::size_t>(j)] = weldedIndex;
            }
        }
    }
    for (int64_t& index : data.faceVertexIndices)
    {
        index = remappedIndices[static_cast<std::size_t>(index)];
    }
    data.points = std::move(weldedPoints);
    return data;
}

MeshData generatePrimitive(const std::string& primitive, double halfScale)
{
    if (primitive == "Cone")
    {
        return generateCone(halfScale);
    }
    if (primitive == "Cube")
    {
        return generateCube(halfScale);
    }
    if (primitive == "Cylinder")
    {
        return generateCylinder(halfScale);
    }
    if (primitive == "Disk")
    {
        return generateDisk(halfScale);
    }
    if (primitive == "Plane")
    {
        return generatePlane(halfScale);
    }
    if (primitive == "Sphere")
    {
        return generateSphere(halfScale);
    }
    if (primitive == "Torus")
    {
        return generateTorus(halfScale);
    }
    throw std::invalid_argument("Invalid primitive '" + primitive +
                                "' in 'primitives'. Expected 'Cone', 'Cube', 'Cylinder', 'Disk', 'Plane', 'Sphere' "
                                "or 'Torus'");
}

/** @brief Values of one prim's array attribute, with the leading batch dimension of one prim. */
array::Array toPrimRow(const array::Array& values)
{
    return values.reshape({ 1, -1 });
}

} // namespace

Mesh::Mesh(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : PointBased(std::move(context), paths, "Mesh")
{
}

Mesh Mesh::define(const std::shared_ptr<interfaces::IContext>& context,
                  const interfaces::Paths& paths,
                  const std::optional<std::variant<std::string, std::vector<std::string>>>& primitives,
                  const std::optional<ColorType>& colors)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Mesh.define");

    // Generate every distinct primitive before defining any prim, so that an invalid name or count leaves the stage
    // untouched and a broadcast name is only tessellated once.
    std::vector<std::string> primitiveNames;
    std::unordered_map<std::string, MeshData> geometries;
    if (primitives.has_value())
    {
        primitiveNames = prims::details::toStringList(*primitives);
        const std::size_t pathCount = prims::details::toStringList(paths).size();
        if (primitiveNames.empty() || (primitiveNames.size() != 1 && primitiveNames.size() != pathCount))
        {
            throw std::invalid_argument("Expected one primitive name or one per path (" + std::to_string(pathCount) +
                                        ") for 'primitives', got " + std::to_string(primitiveNames.size()));
        }
        // The reference primitives are authored with a 50 cm half extent; express it in stage units.
        const double metersPerUnit = std::get<0>(stage::Stage(context).getUnits());
        const double halfScale = 0.5 / (metersPerUnit > 0.0 ? metersPerUnit : 0.01);
        for (const std::string& primitive : primitiveNames)
        {
            if (geometries.find(primitive) == geometries.end())
            {
                geometries.emplace(primitive, generatePrimitive(primitive, halfScale));
            }
        }
    }
    Mesh meshes(context, _definePrims(context, paths, "Mesh"));
    if (!primitiveNames.empty())
    {
        for (std::size_t i = 0; i < meshes.size(); ++i)
        {
            const MeshData& data = geometries.at(primitiveNames[primitiveNames.size() == 1 ? 0 : i]);
            const Prim prim(context, meshes.paths()[i], /*resolvePaths=*/false);
            prim.setAttributeValues("points", array::Array(data.points).reshape({ 1, -1, 3 }));
            prim.setAttributeValues("normals", array::Array(data.normals).reshape({ 1, -1, 3 }));
            prim.setAttributeValues("faceVertexIndices", toPrimRow(array::Array(data.faceVertexIndices)));
            prim.setAttributeValues("faceVertexCounts", toPrimRow(array::Array(data.faceVertexCounts)));
            prim.createAttribute("primvars:st", "texCoord2f[]");
            prim.setAttributeValues("primvars:st", array::Array(data.textureCoordinates).reshape({ 1, -1, 2 }));
            prim.setAttributeValues("subdivisionScheme", std::vector<std::string>{ "none" });
            prim.setAttributeValues("extent", array::Array(computeExtent(data.points)).reshape({ 1, 2, 3 }));
        }
        // The primitive geometries store one normal and texture coordinate per face corner.
        meshes._setPropertyMetadataIfSupported("normals", "interpolation", "faceVarying");
        meshes._setPropertyMetadataIfSupported("primvars:st", "interpolation", "faceVarying");
    }
    meshes.resetXformOpProperties();
    // Initialize instance from arguments.
    if (colors.has_value())
    {
        meshes.setDisplayColors(*colors);
    }
    return meshes;
}

std::vector<size_t> Mesh::numFaces() const
{
    return this->_getRaggedAttributeSizes("faceVertexCounts");
}

void Mesh::setFaceSpecifications(
    const std::optional<std::vector<array::Array>>& vertexIndices,
    const std::optional<std::vector<array::Array>>& vertexCounts,
    const std::optional<std::variant<std::string, std::vector<std::string>>>& varyingLinearInterpolations,
    const std::optional<std::vector<array::Array>>& holeIndices,
    const std::optional<array::Array>& indices) const
{
    prims::details::requireAny({ vertexIndices.has_value(), vertexCounts.has_value(),
                                 varyingLinearInterpolations.has_value(), holeIndices.has_value() },
                               "'vertex_indices', 'vertex_counts', 'varying_linear_interpolations' and "
                               "'hole_indices'");
    // Each prim's arrays are written through one selection.
    const auto count = static_cast<std::size_t>(_resolveIndexedSize(indices));
    const std::array<std::tuple<const char*, const char*, const std::optional<std::vector<array::Array>>*>, 3> arrays{ {
        { "faceVertexIndices", "vertex_indices", &vertexIndices },
        { "faceVertexCounts", "vertex_counts", &vertexCounts },
        { "holeIndices", "hole_indices", &holeIndices },
    } };
    // Check the number of arrays before writing any, so that a mismatch leaves every prim untouched.
    for (const auto& [attributeName, argumentName, values] : arrays)
    {
        if (values->has_value() && count != 0)
        {
            resolveItem(**values, 0, count, argumentName);
        }
    }
    if (varyingLinearInterpolations.has_value())
    {
        (void)_resolveStringList(*varyingLinearInterpolations, indices, "varying_linear_interpolations");
    }
    this->_forEachSelectedPrim(
        indices,
        [&](const Prim& prim, std::size_t row)
        {
            for (const auto& [attributeName, argumentName, values] : arrays)
            {
                if (values->has_value())
                {
                    prim.setAttributeValues(attributeName, toPrimRow(resolveItem(**values, row, count, argumentName)));
                }
            }
        });
    if (varyingLinearInterpolations.has_value())
    {
        this->setAttributeValues("faceVaryingLinearInterpolation", _toInputValue(*varyingLinearInterpolations), indices);
    }
}

std::tuple<std::vector<array::Array>, std::vector<array::Array>, std::vector<std::string>, std::vector<array::Array>> Mesh::
    getFaceSpecifications(const std::optional<array::Array>& indices) const
{
    auto attributes = this->_getRaggedAttributes({ "faceVertexIndices", "faceVertexCounts", "holeIndices" }, indices);
    return { std::move(attributes[0]), std::move(attributes[1]),
             std::get<std::vector<std::string>>(this->getAttributeValues("faceVaryingLinearInterpolation", indices)),
             std::move(attributes[2]) };
}

void Mesh::setCreaseSpecifications(const std::vector<array::Array>& creaseIndices,
                                   const std::vector<array::Array>& creaseLengths,
                                   const std::vector<array::Array>& creaseSharpnesses,
                                   const std::optional<array::Array>& indices) const
{
    // Validate every prim's creases before writing any, so that invalid arguments leave every prim untouched.
    const auto count = static_cast<std::size_t>(_resolveIndexedSize(indices));
    for (std::size_t row = 0; row < count; ++row)
    {
        const array::Array& creaseIndex = resolveItem(creaseIndices, row, count, "crease_indices");
        const array::Array& creaseLength = resolveItem(creaseLengths, row, count, "crease_lengths");
        const array::Array& creaseSharpness = resolveItem(creaseSharpnesses, row, count, "crease_sharpnesses");

        // Each crease is at least one edge long, so its length accounts for one more point than edges.
        const std::vector<int64_t> lengths = creaseLength.flatten().get<std::vector<int64_t>>();
        const int64_t pointCount = std::accumulate(lengths.begin(), lengths.end(), int64_t{ 0 });
        const int64_t edgeCount = pointCount - static_cast<int64_t>(lengths.size());
        if (pointCount != static_cast<int64_t>(creaseIndex.size()))
        {
            throw std::invalid_argument("The sum of the elements of 'crease_lengths' (" + std::to_string(pointCount) +
                                        ") (at index " + std::to_string(row) +
                                        ") is not equal to the number of elements of 'crease_indices' (" +
                                        std::to_string(creaseIndex.size()) + ")");
        }
        if (creaseSharpness.size() != lengths.size() && static_cast<int64_t>(creaseSharpness.size()) != edgeCount)
        {
            throw std::invalid_argument(
                "The number of elements of 'crease_sharpnesses' (" + std::to_string(creaseSharpness.size()) +
                ") (at index " + std::to_string(row) +
                ") is not equal to the number of elements of 'crease_lengths' (" + std::to_string(lengths.size()) +
                ") or the sum over all X of (crease_lengths[X] - 1) (" + std::to_string(edgeCount) + ")");
        }
    }
    this->_forEachSelectedPrim(
        indices,
        [&](const Prim& prim, std::size_t row)
        {
            prim.setAttributeValues("creaseIndices", toPrimRow(resolveItem(creaseIndices, row, count, "crease_indices")));
            prim.setAttributeValues("creaseLengths", toPrimRow(resolveItem(creaseLengths, row, count, "crease_lengths")));
            prim.setAttributeValues(
                "creaseSharpnesses", toPrimRow(resolveItem(creaseSharpnesses, row, count, "crease_sharpnesses")));
        });
}

std::tuple<std::vector<array::Array>, std::vector<array::Array>, std::vector<array::Array>> Mesh::getCreaseSpecifications(
    const std::optional<array::Array>& indices) const
{
    auto attributes = this->_getRaggedAttributes({ "creaseIndices", "creaseLengths", "creaseSharpnesses" }, indices);
    return { std::move(attributes[0]), std::move(attributes[1]), std::move(attributes[2]) };
}

void Mesh::setCornerSpecifications(const std::vector<array::Array>& cornerIndices,
                                   const std::vector<array::Array>& cornerSharpnesses,
                                   const std::optional<array::Array>& indices) const
{
    // Validate every prim's corners before writing any, so that invalid arguments leave every prim untouched.
    const auto count = static_cast<std::size_t>(_resolveIndexedSize(indices));
    for (std::size_t row = 0; row < count; ++row)
    {
        const array::Array& cornerIndex = resolveItem(cornerIndices, row, count, "corner_indices");
        const array::Array& cornerSharpness = resolveItem(cornerSharpnesses, row, count, "corner_sharpnesses");
        if (cornerIndex.size() != cornerSharpness.size())
        {
            throw std::invalid_argument("Items from 'corner_indices' and 'corner_sharpnesses' (at index " +
                                        std::to_string(row) + ") have different sizes (" +
                                        std::to_string(cornerIndex.size()) +
                                        " != " + std::to_string(cornerSharpness.size()) + ")");
        }
    }
    this->_forEachSelectedPrim(
        indices,
        [&](const Prim& prim, std::size_t row)
        {
            prim.setAttributeValues("cornerIndices", toPrimRow(resolveItem(cornerIndices, row, count, "corner_indices")));
            prim.setAttributeValues(
                "cornerSharpnesses", toPrimRow(resolveItem(cornerSharpnesses, row, count, "corner_sharpnesses")));
        });
}

std::tuple<std::vector<array::Array>, std::vector<array::Array>> Mesh::getCornerSpecifications(
    const std::optional<array::Array>& indices) const
{
    auto attributes = this->_getRaggedAttributes({ "cornerIndices", "cornerSharpnesses" }, indices);
    return { std::move(attributes[0]), std::move(attributes[1]) };
}

void Mesh::setSubdivisionSpecifications(
    const std::optional<std::variant<std::string, std::vector<std::string>>>& subdivisionSchemes,
    const std::optional<std::variant<std::string, std::vector<std::string>>>& interpolateBoundaries,
    const std::optional<std::variant<std::string, std::vector<std::string>>>& triangleSubdivisionRules,
    const std::optional<array::Array>& indices) const
{
    prims::details::requireAny(
        { subdivisionSchemes.has_value(), interpolateBoundaries.has_value(), triangleSubdivisionRules.has_value() },
        "'subdivision_schemes', 'interpolate_boundaries' and 'triangle_subdivision_rules'");
    if (subdivisionSchemes.has_value())
    {
        this->setAttributeValues("subdivisionScheme", _toInputValue(*subdivisionSchemes), indices);
    }
    if (interpolateBoundaries.has_value())
    {
        this->setAttributeValues("interpolateBoundary", _toInputValue(*interpolateBoundaries), indices);
    }
    if (triangleSubdivisionRules.has_value())
    {
        this->setAttributeValues("triangleSubdivisionRule", _toInputValue(*triangleSubdivisionRules), indices);
    }
}

std::tuple<std::vector<std::string>, std::vector<std::string>, std::vector<std::string>> Mesh::getSubdivisionSpecifications(
    const std::optional<array::Array>& indices) const
{
    return { std::get<std::vector<std::string>>(this->getAttributeValues("subdivisionScheme", indices)),
             std::get<std::vector<std::string>>(this->getAttributeValues("interpolateBoundary", indices)),
             std::get<std::vector<std::string>>(this->getAttributeValues("triangleSubdivisionRule", indices)) };
}

array::Array Mesh::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("Mesh");
}

} // namespace meshes
} // namespace prims
} // namespace client
} // namespace isaacsim
