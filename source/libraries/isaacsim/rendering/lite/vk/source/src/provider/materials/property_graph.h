// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <stdexcept>
#include <string>
#include <utility>

namespace ovr::materials {

struct MaterialProperty {
    std::string prim;
    std::string name;
    bool operator==(const MaterialProperty&) const = default;
};

inline MaterialProperty parseMaterialConnection(const std::string& target) {
    const auto dot = target.rfind('.');
    if (target.empty() || target.front() != '/' || dot == std::string::npos ||
        dot <= 1 || target.find('/', dot) != std::string::npos)
        throw std::runtime_error("Malformed material connection: " + target);
    MaterialProperty property{target.substr(0, dot), target.substr(dot + 1)};
    const auto colon = property.name.find(':');
    if ((property.name.rfind("inputs:", 0) != 0 &&
         property.name.rfind("outputs:", 0) != 0) ||
        colon + 1 == property.name.size())
        throw std::runtime_error("Unsupported material connection property: " + target);
    return property;
}

// Visit each property once, preserving its output name (e.g. outputs:r).
// The visitor reads/retains the value and returns its forwarding connection,
// or an empty string for a value, shader leaf, or missing property. This walks
// USD interface/output forwarding; it does not evaluate shader operations.
// No global cache: every visit belongs to the caller's sealed source snapshot.
template<class Visit>
MaterialProperty followMaterialProperty(MaterialProperty property, Visit&& visit) {
    std::string connection = visit(property);
    if (connection.empty()) return property;
    // Permit 64 forwarding edges plus their final value/leaf, matching the
    // existing scalar input depth limit.
    std::array<MaterialProperty, 65> visited;
    size_t count = 1;
    visited[0] = std::move(property);
    for (;;) {
        property = parseMaterialConnection(connection);
        for (size_t i = 0; i < count; ++i)
            if (visited[i] == property)
                throw std::runtime_error("Material connection graph cycle at " +
                                         property.prim + "." + property.name);
        if (count == visited.size())
            throw std::runtime_error("Material connection graph exceeds 64 edges");
        connection = visit(property);
        if (connection.empty()) return property;
        visited[count++] = std::move(property);
    }
}

} // namespace ovr::materials
