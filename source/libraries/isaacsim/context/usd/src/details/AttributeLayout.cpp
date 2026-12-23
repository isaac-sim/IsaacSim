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

#include "AttributeLayout.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace usd
{
namespace details
{

namespace
{

namespace array = isaacsim::common::array;

/**
 * @brief Element count of one value of a USD type, and whether the type is numeric and an array type.
 */
struct AttributeSpecification
{
    int64_t dimensions;
    bool isScalar;
    bool isArray;
};

// clang-format off
const std::unordered_map<std::string, AttributeSpecification> g_kAttributeSpecifications = {
    { "asset",         {  0, false, false } },
    { "asset[]",       {  0, false,  true } },

    { "bool",          {  1,  true, false } },
    { "bool[]",        {  1,  true,  true } },

    { "double",        {  1,  true, false } },
    { "double[]",      {  1,  true,  true } },

    { "float",         {  1,  true, false } },
    { "float[]",       {  1,  true,  true } },

    { "half",          {  1,  true, false } },
    { "half[]",        {  1,  true,  true } },

    { "int",           {  1,  true, false } },
    { "int[]",         {  1,  true,  true } },

    { "int64",         {  1,  true, false } },
    { "int64[]",       {  1,  true,  true } },

    { "uint",          {  1,  true, false } },
    { "uint[]",        {  1,  true,  true } },

    { "uint64",        {  1,  true, false } },
    { "uint64[]",      {  1,  true,  true } },

    { "uchar",         {  1,  true, false } },
    { "uchar[]",       {  1,  true,  true } },

    { "string",        {  0, false, false } },
    { "string[]",      {  0, false,  true } },

    { "token",         {  0, false, false } },
    { "token[]",       {  0, false,  true } },

    { "timecode",      {  1,  true, false } },
    { "timecode[]",    {  1,  true,  true } },

    // GfVec2d
    { "double2",       {  2,  true, false } },
    { "texCoord2d",    {  2,  true, false } },
    { "double2[]",     {  2,  true,  true } },
    { "texCoord2d[]",  {  2,  true,  true } },

    // GfVec3d
    { "double3",       {  3,  true, false } },
    { "color3d",       {  3,  true, false } },
    { "normal3d",      {  3,  true, false } },
    { "point3d",       {  3,  true, false } },
    { "vector3d",      {  3,  true, false } },
    { "texCoord3d",    {  3,  true, false } },
    { "double3[]",     {  3,  true,  true } },
    { "color3d[]",     {  3,  true,  true } },
    { "normal3d[]",    {  3,  true,  true } },
    { "point3d[]",     {  3,  true,  true } },
    { "vector3d[]",    {  3,  true,  true } },
    { "texCoord3d[]",  {  3,  true,  true } },

    // GfVec4d
    { "double4",       {  4,  true, false } },
    { "color4d",       {  4,  true, false } },
    { "double4[]",     {  4,  true,  true } },
    { "color4d[]",     {  4,  true,  true } },

    // GfVec2f
    { "float2",        {  2,  true, false } },
    { "texCoord2f",    {  2,  true, false } },
    { "float2[]",      {  2,  true,  true } },
    { "texCoord2f[]",  {  2,  true,  true } },

    // GfVec3f
    { "float3",        {  3,  true, false } },
    { "color3f",       {  3,  true, false } },
    { "normal3f",      {  3,  true, false } },
    { "point3f",       {  3,  true, false } },
    { "vector3f",      {  3,  true, false } },
    { "texCoord3f",    {  3,  true, false } },
    { "float3[]",      {  3,  true,  true } },
    { "color3f[]",     {  3,  true,  true } },
    { "normal3f[]",    {  3,  true,  true } },
    { "point3f[]",     {  3,  true,  true } },
    { "vector3f[]",    {  3,  true,  true } },
    { "texCoord3f[]",  {  3,  true,  true } },

    // GfVec4f
    { "float4",        {  4,  true, false } },
    { "color4f",       {  4,  true, false } },
    { "float4[]",      {  4,  true,  true } },
    { "color4f[]",     {  4,  true,  true } },

    // GfVec2h
    { "half2",         {  2,  true, false } },
    { "texCoord2h",    {  2,  true, false } },
    { "half2[]",       {  2,  true,  true } },
    { "texCoord2h[]",  {  2,  true,  true } },

    // GfVec3h
    { "half3",         {  3,  true, false } },
    { "color3h",       {  3,  true, false } },
    { "normal3h",      {  3,  true, false } },
    { "point3h",       {  3,  true, false } },
    { "vector3h",      {  3,  true, false } },
    { "texCoord3h",    {  3,  true, false } },
    { "half3[]",       {  3,  true,  true } },
    { "color3h[]",     {  3,  true,  true } },
    { "normal3h[]",    {  3,  true,  true } },
    { "point3h[]",     {  3,  true,  true } },
    { "vector3h[]",    {  3,  true,  true } },
    { "texCoord3h[]",  {  3,  true,  true } },

    // GfVec4h
    { "half4",         {  4,  true, false } },
    { "color4h",       {  4,  true, false } },
    { "half4[]",       {  4,  true,  true } },
    { "color4h[]",     {  4,  true,  true } },

    // GfVec2i
    { "int2",          {  2,  true, false } },
    { "int2[]",        {  2,  true,  true } },

    // GfVec3i
    { "int3",          {  3,  true, false } },
    { "int3[]",        {  3,  true,  true } },

    // GfVec4i
    { "int4",          {  4,  true, false } },
    { "int4[]",        {  4,  true,  true } },

    // GfMatrix2d
    { "matrix2d",      {  4,  true, false } },
    { "matrix2d[]",    {  4,  true,  true } },

    // GfMatrix3d
    { "matrix3d",      {  9,  true, false } },
    { "matrix3d[]",    {  9,  true,  true } },

    // GfMatrix4d
    { "matrix4d",      { 16,  true, false } },
    { "frame4d",       { 16,  true, false } },
    { "matrix4d[]",    { 16,  true,  true } },
    { "frame4d[]",     { 16,  true,  true } },

    // GfQuatd
    { "quatd",         {  4,  true, false } },
    { "quatd[]",       {  4,  true,  true } },

    // GfQuatf
    { "quatf",         {  4,  true, false } },
    { "quatf[]",       {  4,  true,  true } },

    // GfQuath
    { "quath",         {  4,  true, false } },
    { "quath[]",       {  4,  true,  true } },
};
// clang-format on

} // namespace

array::Array broadcastRows(const array::Array& values, int64_t elementCount, size_t pathCount)
{
    const array::Shape rows = values.size() == 1 ? array::Shape(std::vector<int64_t>{ 1 }) :
                                                   array::Shape(std::vector<int64_t>{ int64_t{ -1 }, elementCount });
    const array::Array reshaped = values.reshape(rows);
    if (reshaped.ndim() == 2 && reshaped.shape()[0] != 1 && reshaped.shape()[0] != static_cast<int64_t>(pathCount))
    {
        throw std::invalid_argument("Expected " + std::to_string(pathCount) + " values of " +
                                    std::to_string(elementCount) + " elements, got " +
                                    std::to_string(reshaped.shape()[0]));
    }
    return reshaped.broadcastTo(array::Shape(std::vector<int64_t>{ static_cast<int64_t>(pathCount), elementCount }));
}

std::optional<array::Array> broadcastToPaths(const array::Array& values, const std::string& typeName, size_t pathCount)
{
    const auto specification = g_kAttributeSpecifications.find(typeName);
    if (specification == g_kAttributeSpecifications.end() || !specification->second.isScalar ||
        specification->second.isArray)
    {
        return std::nullopt;
    }
    return broadcastRows(values, specification->second.dimensions, pathCount);
}

} // namespace details
} // namespace usd
} // namespace context
} // namespace isaacsim
