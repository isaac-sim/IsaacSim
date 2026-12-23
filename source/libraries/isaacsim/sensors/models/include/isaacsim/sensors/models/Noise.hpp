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

/**
 * @file
 * @brief Seeds and Gaussian noise for measurement models that add noise to their readings.
 */

#pragma once

#include <cmath>
#include <cstdint>
#include <random>
#include <string>

namespace isaacsim
{
namespace sensors
{
namespace models
{

/**
 * @brief Checks whether a standard deviation can be used.
 *
 * @param[in] stddev Standard deviation to check.
 * @return True if @p stddev is finite and not negative. A value of zero is valid and adds no noise.
 */
inline bool isValidStddev(double stddev) noexcept
{
    return std::isfinite(stddev) && stddev >= 0.0;
}

/**
 * @brief Computes the seed for the noise generator of one sensor.
 * @details The result mixes the base seed with the prim path (FNV-1a). Sensors that share a base seed get different
 * seeds when their paths differ. The result is the same on every platform.
 *
 * @param[in] seed Base seed.
 * @param[in] path Prim path of the sensor.
 * @return The 64-bit seed for the sensor.
 */
inline std::uint64_t sensorSeed(std::uint64_t seed, const std::string& path) noexcept
{
    std::uint64_t hash = 14695981039346656037ull ^ seed;
    for (const char c : path)
    {
        hash = (hash ^ static_cast<unsigned char>(c)) * 1099511628211ull;
    }
    return hash;
}

/**
 * @brief A seeded source of zero-mean Gaussian noise.
 * @details The same seed gives the same sequence on one standard library. The distribution is
 * std::normal_distribution. The C++ standard does not fix its values across standard libraries. A copy has the same
 * generator state, so it continues the same sequence.
 */
class GaussianNoise
{
public:
    /**
     * @brief Creates a noise source.
     *
     * @param[in] seed Seed of the generator.
     */
    explicit GaussianNoise(std::uint64_t seed) : m_generator(seed)
    {
    }

    /**
     * @brief Draws the next sample.
     *
     * @param[in] stddev Standard deviation of the sample. It must satisfy isValidStddev().
     * @return A sample of the zero-mean Gaussian distribution with standard deviation @p stddev.
     */
    double next(double stddev) noexcept
    {
        return stddev * m_unitNormal(m_generator);
    }

private:
    std::mt19937_64 m_generator;
    std::normal_distribution<double> m_unitNormal{ 0.0, 1.0 };
};

} // namespace models
} // namespace sensors
} // namespace isaacsim
