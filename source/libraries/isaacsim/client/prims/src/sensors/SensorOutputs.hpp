// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/render/RenderVar.hpp>
#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>

#include <array>
#include <cstddef>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace sensors
{
namespace details
{
// Non-owning view of static catalog arrays (C++17).
template <class T>
struct Catalog
{
    const T* data = nullptr;
    size_t count = 0;

    constexpr Catalog() = default;
    constexpr Catalog(const T* values, size_t size) : data(values), count(size)
    {
    }
    template <size_t N>
    constexpr Catalog(const T (&values)[N]) : data(values), count(N)
    {
    }
    template <size_t N>
    constexpr Catalog(const std::array<T, N>& values) : data(values.data()), count(N)
    {
    }
    constexpr const T* begin() const
    {
        return data;
    }
    constexpr const T* end() const
    {
        return count ? data + count : data;
    }
    constexpr bool empty() const
    {
        return count == 0;
    }
};

struct OutputSpec
{
    std::string_view sourceName;
    std::string_view dataType;
    Catalog<std::string_view> channels;
    Catalog<std::string_view> defaultChannels;
};

struct Output
{
    std::string sourceName;
    std::string dataType;
    std::vector<std::string> channels;
};

/** @brief Formats paths for an error message, such as @c "['/A', '/B']". */
inline std::string formatPaths(const std::vector<std::string>& paths)
{
    std::string text = "[";
    for (const auto& path : paths)
    {
        text += (text.size() == 1 ? "'" : ", '") + path + "'";
    }
    return text + "]";
}

std::vector<std::string> productPathsFor(const std::vector<std::string>& sensors,
                                         const std::vector<std::string>& supplied);
std::vector<Output> selectOutputs(Catalog<OutputSpec> available,
                                  Catalog<std::string_view> defaults,
                                  const std::optional<std::vector<std::string>>& requested,
                                  const OutputChannels& channels);
void validateRequiredSchemas(const Prim& sensors, std::initializer_list<std::string_view> schemas);
prims::render::RenderVar getRenderVars(const std::shared_ptr<interfaces::IContext>& context,
                                       const std::vector<std::vector<std::string>>& orderedPaths,
                                       const std::string& sourceName,
                                       std::initializer_list<RenderVarRequirement> required = {});
} // namespace details
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
