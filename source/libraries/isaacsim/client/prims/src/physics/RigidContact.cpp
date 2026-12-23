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


#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/physics/RigidContact.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace physics
{

namespace
{

// Schema PhysX needs on a body to report its contacts.
constexpr const char* g_kContactReportApi = "PhysxContactReportAPI";

// Arrays of the raw contact data attribute: forces, points, normals, separations, counts, start indices and the
// other-actor identifiers.
constexpr std::size_t g_kRawContactArrayCount = 7;

} // namespace

RigidContact::RigidContact(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : isaacsim::client::prims::Xform(std::move(context), paths, std::nullopt)
{
}

RigidContact RigidContact::apply(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    // The engine resolves contact bodies from the schemas on the stage, so they are applied before any read.
    RigidContact contacts(context, paths);
    contacts.applyApi(g_kContactReportApi);
    return contacts;
}

array::Array RigidContact::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    // A contact body is a transformable prim carrying the contact report schema.
    const isaacsim::client::prims::Prim prims(context, paths);
    return prims.isA("Xformable") && prims.hasApi(g_kContactReportApi);
}

template <class Read>
auto RigidContact::_read(const char* name, Read&& read) const -> decltype(read())
{
    try
    {
        return read();
    }
    catch (const interfaces::StatusError& error)
    {
        // A context that does not serve the name, such as a stage, or a PhysX body without the contact report schema,
        // reports it as absent; the engine's own failures keep their status.
        if (interfaces::details::isAbsent(error.getStatus()))
        {
            throw std::runtime_error(std::string("RigidContact cannot read '") + name +
                                     "': the context does not report contacts for these bodies; on "
                                     "PhysX the bodies need the PhysxContactReportAPI schema, as RigidContact.apply "
                                     "adds");
        }
        throw;
    }
}

array::Array RigidContact::getNetContactForces(const std::optional<array::Array>& indices) const
{
    return _read("net-contact-forces",
                 [&] { return std::get<array::Array>(this->getAttributeValues("net-contact-forces", indices)); });
}

RawContactData RigidContact::getRawContactData() const
{
    std::vector<array::Array> arrays =
        _read("raw-contact-data",
              [&]
              {
                  auto values = this->getAttributeValues("raw-contact-data");
                  auto* list = std::get_if<interfaces::Values::ArrayList>(&values);
                  if (list == nullptr)
                  {
                      throw std::runtime_error("RigidContact: 'raw-contact-data' did not return a list of arrays");
                  }
                  return std::move(*list);
              });
    if (arrays.size() != g_kRawContactArrayCount)
    {
        throw std::runtime_error("RigidContact: the context returned " + std::to_string(arrays.size()) +
                                 " raw contact arrays, expected " + std::to_string(g_kRawContactArrayCount));
    }
    RawContactData data{ std::move(arrays[0]), std::move(arrays[1]), std::move(arrays[2]), std::move(arrays[3]),
                         std::move(arrays[4]), std::move(arrays[5]), std::move(arrays[6]) };
    data.capacity = data.forces.shape()[0];
    return data;
}

bool RawContactData::isSaturated() const
{
    // Counts are per body, so their total is the number of retained records; filling every row means the engine may
    // have had more contacts than it could keep.
    const std::vector<int64_t> perBody = counts.flatten().get<std::vector<int64_t>>();
    int64_t total = 0;
    for (const int64_t count : perBody)
    {
        total += count;
    }
    return capacity > 0 && total >= capacity;
}

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
