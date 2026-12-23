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

// Bounded table of the DOF attributes each selection read last, shared by OvPhysxSession.cpp and its unit
// tests. Kept free of ovphysx headers so the in-process doctest suite can compile it without linking the
// backend .so.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{
namespace details
{

/**
 * @brief An ordered list of row paths that is cheap to copy and to compare.
 * @details Copies share one immutable path list. Two selections compare equal when they hold the same paths in the
 * same order. A shared list or a differing hash decides without comparing the paths.
 */
class RowSelection
{
public:
    RowSelection() = default;

    /**
     * @brief Creates a selection of row paths.
     * @param[in] paths The row paths, in consumer order.
     */
    explicit RowSelection(std::vector<std::string> paths)
        : m_paths(std::make_shared<const std::vector<std::string>>(std::move(paths)))
    {
        for (const std::string& path : *m_paths)
        {
            // Boost-style combine keeps the order of the paths in the hash.
            m_hash ^= std::hash<std::string>{}(path) + 0x9e3779b97f4a7c15ull + (m_hash << 6) + (m_hash >> 2);
        }
    }

    /**
     * @brief Gets the row paths.
     * @return The row paths, in consumer order. Empty for a default-constructed selection.
     */
    const std::vector<std::string>& getPaths() const
    {
        static const std::vector<std::string> s_kEmpty;
        return m_paths ? *m_paths : s_kEmpty;
    }

    bool operator==(const RowSelection& other) const
    {
        if (m_paths == other.m_paths)
        {
            return true;
        }
        return m_hash == other.m_hash && getPaths() == other.getPaths();
    }

    bool operator!=(const RowSelection& other) const
    {
        return !(*this == other);
    }

private:
    std::shared_ptr<const std::vector<std::string>> m_paths;
    uint64_t m_hash{ 0 };
};

/**
 * @brief Remembers which DOF bundle attributes each selection read in its latest epoch.
 * @details A selection is an ovphysx instance handle with an ordered list of row paths. The attributes that a
 * selection reads in one epoch are the set to fetch together in a later epoch. The table keeps at most
 * #s_kMaxPatterns selections. A new selection past that limit replaces the one that was noted longest ago.
 * @note The table has no lock. The caller must synchronize all access.
 */
class DofBundlePatterns
{
public:
    /** @brief Number of DOF bundle attributes that a selection can read. */
    static constexpr int s_kBundleSize = 3;

    /** @brief Largest number of selections that the table keeps. */
    static constexpr size_t s_kMaxPatterns = 256;

    /** @brief Flags of the bundle attributes that a selection read, indexed by bundle attribute. */
    using Seen = std::array<bool, s_kBundleSize>;

    /**
     * @brief Records that a selection read one bundle attribute in an epoch.
     * @details The first record of a selection in a new epoch discards the attributes that it read in earlier
     * epochs. An index outside the bundle records the epoch only.
     * @param[in] handle The ovphysx instance handle of the selection.
     * @param[in] rowPaths The row paths of the selection.
     * @param[in] epoch The session epoch of the read. It must not be zero.
     * @param[in] bundleIndex The index of the bundle attribute that was read.
     */
    void note(uint64_t handle, const RowSelection& rowPaths, uint64_t epoch, int bundleIndex)
    {
        Pattern* pattern = _find(handle, rowPaths);
        if (pattern == nullptr)
        {
            if (m_patterns.size() < s_kMaxPatterns)
            {
                pattern = &m_patterns.emplace_back();
            }
            else
            {
                pattern = &*std::min_element(m_patterns.begin(), m_patterns.end(),
                                             [](const Pattern& left, const Pattern& right)
                                             { return left.epoch < right.epoch; });
                *pattern = Pattern{};
            }
            pattern->handle = handle;
            pattern->rowPaths = rowPaths;
        }
        if (pattern->epoch != epoch)
        {
            pattern->epoch = epoch;
            pattern->seen.fill(false);
        }
        if (bundleIndex >= 0 && bundleIndex < s_kBundleSize)
        {
            pattern->seen[static_cast<size_t>(bundleIndex)] = true;
        }
    }

    /**
     * @brief Gets the attributes that a selection read in an earlier epoch.
     * @param[in] handle The ovphysx instance handle of the selection.
     * @param[in] rowPaths The row paths of the selection.
     * @param[in] epoch The current session epoch.
     * @param[out] seen The attributes that the selection read when it was last noted. It is unchanged when the
     * function returns false.
     * @return True if the table holds the selection, and it was last noted in an epoch other than \p epoch.
     */
    bool previous(uint64_t handle, const RowSelection& rowPaths, uint64_t epoch, Seen& seen) const
    {
        for (const Pattern& pattern : m_patterns)
        {
            if (pattern.handle == handle && pattern.rowPaths == rowPaths)
            {
                if (pattern.epoch == 0 || pattern.epoch == epoch)
                {
                    return false;
                }
                seen = pattern.seen;
                return true;
            }
        }
        return false;
    }

    /**
     * @brief Removes every selection of one ovphysx instance.
     * @param[in] handle The ovphysx instance handle.
     */
    void forget(uint64_t handle)
    {
        m_patterns.erase(std::remove_if(m_patterns.begin(), m_patterns.end(),
                                        [handle](const Pattern& pattern) { return pattern.handle == handle; }),
                         m_patterns.end());
    }

    /**
     * @brief Gets the number of selections in the table.
     * @return The number of selections, never more than #s_kMaxPatterns.
     */
    size_t size() const
    {
        return m_patterns.size();
    }

private:
    struct Pattern
    {
        uint64_t handle{ 0 };
        RowSelection rowPaths;
        uint64_t epoch{ 0 };
        Seen seen{};
    };

    Pattern* _find(uint64_t handle, const RowSelection& rowPaths)
    {
        for (Pattern& pattern : m_patterns)
        {
            if (pattern.handle == handle && pattern.rowPaths == rowPaths)
            {
                return &pattern;
            }
        }
        return nullptr;
    }

    std::vector<Pattern> m_patterns;
};

} // namespace details
} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
