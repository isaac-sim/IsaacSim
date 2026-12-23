// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
// Near/far split of unshadowed local lights.
//
// USD lights have unbounded falloff, so without a range every local light
// reaches every cluster cell and every pixel loops over all of them (480 sphere
// lights in a closed hall: a 21-24 ms colour pass at 1080p). A plain cutoff
// drops the summed tails of hundreds of lights, which is far from negligible.
//
// Instead each eligible light is split by the shader's existing range window
// W(d) = (1 - (d/R)^4)^2. The windowed part stays in the exact clustered loop
// with range R. The remainder, 1 - W(d), is accumulated as order-2 spherical
// harmonics of incident light at the points of a world grid and read back with
// trilinear interpolation. The two parts sum to the original light, so nothing
// is cut off and no range edge appears. R is a fixed number of grid cells.
//
// The far field carries no visibility, so only lights that cast no shadows are
// eligible (Fast Diffuse marks every light shadowless), plus, given the shadow
// atlas's view budget, lights the atlas would omit: they render unshadowed
// anyway. Those are marked non-casting here so the atlas skips them as well.
// Rectangles whose shadows are ray traced take no atlas views, but the budget
// still decides which of them keep shadows: tracing all 96 robot-demo wall lamps
// took a 1080p frame from 48 to 67-77 ms (visibility pass 18 -> 35-43 ms) for a
// smaller gain on the upper walls than the specular scale below.
// Lit also reads the far lights' specular from the same SH (radiance around the
// reflection direction), scaled by the point's specular scale.
// Offline prediction on the lamp-hall perf scene (usd-render-harness
// tools/predict_far_field_lights.py): 1 m cells, R = 3 m, order 2 leaves 5.8 of
// 480 lights per pixel with a worst display error of 0.044.
//
// Words appended after the photometric tail of the light buffer (light_buffer.h):
//   [0] grid point count (0: no far field)  [1..3] grid dimensions
//   [4..6] grid origin  [7] cell size
//   [8..] per point, 9 SH coefficients x RGB, already convolved with the
//         clamped cosine and divided by pi: base * sum_k c_k Y_k(n) is the
//         reflected radiance of a white Lambertian receiver; then the specular
//         scale, the lights' specular over diffuse multiplier (luminance
//         weighted), which scales the specular read.
#include <ovr/detail/cluster.h>
#include <ovr/detail/host_concurrency.h>
#include <ovr/photometry.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <span>
#include <thread>
#include <vector>

namespace ovr::lighting {

struct LightFarFieldSettings {
    bool enabled = true;
    uint32_t maxPoints = 32768;   // grid points (each 112 bytes)
    float rangeCells = 3.f;       // near range R in grid cells
    uint32_t minLights = 16;      // fewer eligible lights: keep the plain loop
    uint64_t maxWork = 256ull << 20; // points x lights evaluated per rebuild

    static LightFarFieldSettings fromEnvironment() {
        LightFarFieldSettings s;
        auto read = [](const char *name) -> const char * {
            const char *value = std::getenv(name);
            return value && *value ? value : nullptr;
        };
        if (auto v = read("OVR_LIGHT_FAR_FIELD")) s.enabled = std::strcmp(v, "0") != 0;
        if (auto v = read("OVR_LIGHT_FAR_FIELD_POINTS")) s.maxPoints = uint32_t(std::max(8l, std::strtol(v, nullptr, 10)));
        if (auto v = read("OVR_LIGHT_FAR_FIELD_RANGE_CELLS")) s.rangeCells = std::max(1.f, std::strtof(v, nullptr));
        if (auto v = read("OVR_LIGHT_FAR_FIELD_MIN_LIGHTS")) s.minLights = uint32_t(std::max(0l, std::strtol(v, nullptr, 10)));
        return s;
    }
};

// Words per grid point: 27 SH coefficients and the specular scale (far_field_light.glsl reads
// the same stride).
inline constexpr uint32_t farFieldPointWords = 28;

struct LightFarField {
    std::array<uint32_t, 3> dims{};
    std::array<float, 3> origin{};
    float cell = 0;
    // Per point: 27 SH coefficients, then the specular scale (the lights' specular multiplier
    // over their diffuse one, weighted by their luminance there).
    std::vector<float> coefficients; // points x farFieldPointWords
    // Inputs of the last build, to skip identical rebuilds (a moving sun
    // re-uploads every light without changing the local ones).
    std::vector<detail::LightRecord> sources;
    std::array<float, 6> region{};
    uint32_t eligible = 0;

    bool empty() const { return coefficients.empty(); }
    size_t points() const { return size_t(dims[0]) * dims[1] * dims[2]; }
    size_t words() const { return 8 + coefficients.size(); }
    void write(std::span<std::byte> destination) const {
        std::array<uint32_t, 8> header{};
        if (!empty()) {
            header[0] = uint32_t(points());
            for (int i = 0; i < 3; ++i) {
                header[1 + i] = dims[i];
                std::memcpy(&header[4 + i], &origin[i], 4);
            }
            std::memcpy(&header[7], &cell, 4);
        }
        if (destination.size() < words() * 4)
            throw std::length_error("Far-field light words exceed their reservation");
        std::memcpy(destination.data(), header.data(), sizeof(header));
        if (!empty())
            std::memcpy(destination.data() + sizeof(header), coefficients.data(),
                        coefficients.size() * sizeof(float));
    }
};

// Local, unbounded (USD default range), shadowless and diffuse-contributing.
// An IES profile is eligible when its lookup is supplied: the grid samples it
// in each grid point's direction (photometricFactor). Authored ranges are kept
// as they are. Shaped lights (focus or an area cone) stay exact: the grid does
// not apply lightShaping.
inline bool farFieldEligible(const detail::LightRecord &r, bool photometric,
                             bool profileKnown = false) {
    return r.intensityType[3] != 0 && r.positionRange[3] >= 1e5f && r.axisU[3] == 0 &&
           r.params[2] > 0 && (!photometric || profileKnown) && !(r.shapingFocus[0] > 0) &&
           !(r.shapingCone[0] > -1);
}

// The profile's multiplier toward `toward` (unit, from the light): the CPU
// twin of photometric_light.glsl photometricLightFactor and photometry.h.
inline float photometricFactor(const detail::LightRecord &r, const PhotometricLookup &profile,
                               const float toward[3]) {
    const float *n = r.directionOuter.data();
    const float *axis = (r.shapingAxis[0] * r.shapingAxis[0] + r.shapingAxis[1] * r.shapingAxis[1] +
                         r.shapingAxis[2] * r.shapingAxis[2]) > 0 ? r.shapingAxis.data() : r.axisU.data();
    const float along = axis[0] * n[0] + axis[1] * n[1] + axis[2] * n[2];
    float x[3]{axis[0] - n[0] * along, axis[1] - n[1] * along, axis[2] - n[2] * along};
    const float xl = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
    if (!(xl > 0)) return 1.f;
    for (float &c : x) c /= xl;
    const float y[3]{x[1] * n[2] - x[2] * n[1], x[2] * n[0] - x[0] * n[2], x[0] * n[1] - x[1] * n[0]};
    constexpr float pi = 3.14159265358979323846f;
    const float theta = std::acos(std::clamp(toward[0] * n[0] + toward[1] * n[1] + toward[2] * n[2], -1.f, 1.f));
    const float dx = toward[0] * x[0] + toward[1] * x[1] + toward[2] * x[2];
    const float dy = toward[0] * y[0] + toward[1] * y[1] + toward[2] * y[2];
    float u = (std::abs(dx) + std::abs(dy) > 1e-20f ? std::atan2(dy, dx) : 0.f) / (2 * pi);
    u -= std::floor(u);
    const uint32_t w = profile.width(), h = profile.height();
    if (w < 2 || h < 2) return 1.f;
    const float fx = u * float(w - 1), fy = theta / pi * float(h - 1);
    const uint32_t ix = std::min(uint32_t(fx), w - 2), iy = std::min(uint32_t(fy), h - 2);
    const auto v = profile.samples();
    const size_t at = size_t(iy) * w + ix;
    const float tx = fx - float(ix), ty = fy - float(iy);
    const float top = v[at] + (v[at + 1] - v[at]) * tx;
    const float bottom = v[at + w] + (v[at + w + 1] - v[at + w]) * tx;
    return top + (bottom - top) * ty;
}

namespace far_field_detail {
inline void basis(const float d[3], float out[9]) {
    const float x = d[0], y = d[1], z = d[2];
    out[0] = .282095f;
    out[1] = .488603f * y; out[2] = .488603f * z; out[3] = .488603f * x;
    out[4] = 1.092548f * x * y; out[5] = 1.092548f * y * z;
    out[6] = .315392f * (3 * z * z - 1); out[7] = 1.092548f * x * z;
    out[8] = .546274f * (x * x - y * y);
}
// Clamped-cosine convolution divided by pi: pi/pi, (2pi/3)/pi, (pi/4)/pi.
constexpr float kBand[9]{1.f, 2.f / 3, 2.f / 3, 2.f / 3, .25f, .25f, .25f, .25f, .25f};
inline float length3(const float *v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
} // namespace far_field_detail

// Shadow-casting records the atlas cannot fit: the same views-per-light and
// in-order assignment as shadow_atlas.h (a light that does not fit is skipped
// and later, smaller requests may still fit). Disabled or black lights take no
// views there and none here.
inline std::vector<bool> shadowAtlasOmissions(const std::vector<detail::LightRecord> &records,
                                              uint32_t viewBudget) {
    std::vector<bool> omitted(records.size(), false);
    uint32_t used = 0;
    for (size_t i = 0; i < records.size(); ++i) {
        const auto &r = records[i];
        if (r.axisU[3] >= 0 || (r.params[2] == 0 && r.params[3] == 0) ||
            (r.intensityType[0] == 0 && r.intensityType[1] == 0 && r.intensityType[2] == 0))
            continue;
        const uint32_t views = r.intensityType[3] < .5f ? 4
            : r.intensityType[3] == 2 && r.directionOuter[3] > .01f ? 1 : 6;
        if (used + views > viewBudget) omitted[i] = true;
        else used += views;
    }
    return omitted;
}

// Builds the far field for `records` (prepareLights output) over the receiver
// region [lo, hi] and clips the eligible records' ranges to their near range.
// `photometric[i]` marks records with an IES profile (may be empty). With a
// nonzero `shadowViewBudget`, shadow-casting lights the atlas would omit are
// eligible too and are marked non-casting. Reuses `previous` when the eligible
// lights and region are unchanged.
inline LightFarField buildLightFarField(std::vector<detail::LightRecord> &records,
                                        std::span<const bool> photometric,
                                        const std::array<float, 3> &lo,
                                        const std::array<float, 3> &hi,
                                        const LightFarFieldSettings &settings,
                                        const LightFarField *previous = nullptr,
                                        uint32_t shadowViewBudget = 0,
                                        std::span<const PhotometricLookup *const> profiles = {}) {
    const auto profileOf = [&](size_t i) -> const PhotometricLookup * {
        return i < profiles.size() ? profiles[i] : nullptr;
    };
    const auto isPhotometric = [&](size_t i) { return i < photometric.size() && photometric[i]; };
    using namespace far_field_detail;
    LightFarField field;
    if (!settings.enabled) return field;
    // Candidates the atlas would omit become shadowless first; the copy keeps
    // the caller's records unchanged when no far field results.
    std::vector<detail::LightRecord> candidate;
    if (shadowViewBudget) {
        const auto omitted = shadowAtlasOmissions(records, shadowViewBudget);
        if (std::find(omitted.begin(), omitted.end(), true) != omitted.end()) {
            candidate = records;
            for (size_t i = 0; i < records.size(); ++i)
                if (omitted[i] && candidate[i].intensityType[3] != 0 &&
                    candidate[i].positionRange[3] >= 1e5f && candidate[i].params[2] > 0 &&
                    (!isPhotometric(i) || profileOf(i)))
                    candidate[i].axisU[3] = 0;
        }
    }
    auto &input = candidate.empty() ? records : candidate;
    std::vector<size_t> eligible;
    for (size_t i = 0; i < input.size(); ++i)
        if (farFieldEligible(input[i], isPhotometric(i), profileOf(i) != nullptr))
            eligible.push_back(i);
    if (eligible.size() < std::max<uint32_t>(settings.minLights, 1)) return field;
    std::array<float, 3> extent{};
    float largest = 0;
    for (int a = 0; a < 3; ++a) {
        if (!std::isfinite(lo[a]) || !std::isfinite(hi[a]) || hi[a] < lo[a]) return field;
        extent[a] = hi[a] - lo[a];
        largest = std::max(largest, extent[a]);
    }
    if (!(largest > 0)) return field;
    // Cell size: the finest whose grid fits maxPoints and maxWork.
    const uint64_t pointBudget = std::max<uint64_t>(
        8, std::min<uint64_t>(settings.maxPoints, settings.maxWork / eligible.size()));
    auto countFor = [&](float c, std::array<uint32_t, 3> &dims) {
        uint64_t total = 1;
        for (int a = 0; a < 3; ++a) {
            dims[a] = std::max<uint32_t>(2, uint32_t(std::ceil(extent[a] / c)) + 1);
            total *= dims[a];
        }
        return total;
    };
    float volume = 1;
    for (int a = 0; a < 3; ++a) volume *= std::max(extent[a], largest * 1e-3f);
    float cell = std::max(std::cbrt(volume / float(pointBudget)), largest * 1e-4f);
    while (countFor(cell, field.dims) > pointBudget) cell *= 1.05f;
    field.cell = cell;
    for (int a = 0; a < 3; ++a)
        field.origin[a] = .5f * (lo[a] + hi[a]) - .5f * cell * float(field.dims[a] - 1);
    // Near range: rangeCells cells, and at least three times the emitter size so
    // the far field may treat it as a point (rectangles: half diagonal).
    std::vector<float> range(eligible.size());
    for (size_t e = 0; e < eligible.size(); ++e) {
        const auto &r = input[eligible[e]];
        float size = r.params[1];
        if (r.intensityType[3] > 2.5f)
            size = std::sqrt(r.axisU[0] * r.axisU[0] + r.axisU[1] * r.axisU[1] + r.axisU[2] * r.axisU[2] +
                             r.axisV[0] * r.axisV[0] + r.axisV[1] * r.axisV[1] + r.axisV[2] * r.axisV[2]);
        range[e] = std::max(settings.rangeCells * cell, 3 * size);
    }
    field.eligible = uint32_t(eligible.size());
    field.region = {lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]};
    field.sources.reserve(eligible.size());
    for (auto i : eligible) field.sources.push_back(input[i]);
    const bool reuse = previous && !previous->empty() && previous->region == field.region &&
                       previous->dims == field.dims && previous->cell == field.cell &&
                       previous->sources.size() == field.sources.size() &&
                       std::memcmp(previous->sources.data(), field.sources.data(),
                                   field.sources.size() * sizeof(detail::LightRecord)) == 0;
    if (reuse) {
        field.coefficients = previous->coefficients;
    } else {
        const size_t points = field.points();
        field.coefficients.assign(points * farFieldPointWords, 0.f);
        auto fill = [&](size_t begin, size_t end) {
            for (size_t p = begin; p < end; ++p) {
                const size_t ix = p % field.dims[0], iy = (p / field.dims[0]) % field.dims[1],
                             iz = p / (size_t(field.dims[0]) * field.dims[1]);
                const float point[3]{field.origin[0] + cell * ix, field.origin[1] + cell * iy,
                                     field.origin[2] + cell * iz};
                double sum[27]{}, diffuseWeight = 0, specularWeight = 0;
                for (size_t e = 0; e < eligible.size(); ++e) {
                    const auto &r = input[eligible[e]];
                    const float delta[3]{r.positionRange[0] - point[0], r.positionRange[1] - point[1],
                                         r.positionRange[2] - point[2]};
                    const float d = length3(delta);
                    if (!(d > 1e-6f)) continue;
                    float window = 0;
                    if (d < range[e]) {
                        const float t = d / range[e], t4 = t * t * t * t;
                        window = (1 - t4) * (1 - t4);
                    }
                    float weight = (1 - window) * r.params[2];
                    if (!(weight > 0)) continue;
                    const float l[3]{delta[0] / d, delta[1] / d, delta[2] / d};
                    // Direction from the light toward the receiver, against its axis.
                    const float emit = -(l[0] * r.directionOuter[0] + l[1] * r.directionOuter[1] +
                                         l[2] * r.directionOuter[2]);
                    if (r.intensityType[3] > 2.5f) {
                        // Distant rectangle: A cos(theta_e) / (pi d^2) form factor,
                        // A = 4 |u x v| (area_light.h areaIntegralAdaptive).
                        if (emit <= 0) continue;
                        const float cross[3]{r.axisU[1] * r.axisV[2] - r.axisU[2] * r.axisV[1],
                                             r.axisU[2] * r.axisV[0] - r.axisU[0] * r.axisV[2],
                                             r.axisU[0] * r.axisV[1] - r.axisU[1] * r.axisV[0]};
                        weight *= 4 * length3(cross) * emit;
                    } else {
                        const float clamped = std::max(d, r.params[1]);
                        weight *= d * d / (clamped * clamped);
                        if (r.intensityType[3] > 1.5f) {
                            // UsdLux cone: smoothstep over the angle (cluster.h coneFalloff).
                            const float outer = std::acos(std::clamp(r.directionOuter[3], -1.f, 1.f)),
                                        inner = std::acos(std::clamp(r.params[0], -1.f, 1.f));
                            const float width = outer - inner;
                            float cone = width > 1e-6f
                                ? std::clamp((outer - std::acos(std::clamp(emit, -1.f, 1.f))) / width, 0.f, 1.f)
                                : (emit >= r.directionOuter[3] ? 1.f : 0.f);
                            weight *= cone * cone * (3 - 2 * cone);
                        }
                    }
                    weight /= d * d;
                    if (const auto *profile = profileOf(eligible[e]); profile && isPhotometric(eligible[e])) {
                        const float toward[3]{-l[0], -l[1], -l[2]};
                        weight *= photometricFactor(r, *profile, toward);
                    }
                    if (!(weight > 0)) continue;
                    // The specular scale: each light's specular multiplier relative to its diffuse
                    // one (robot demo wall lamps: specular 0.15; at 1 their far reflections lit the
                    // floor about 3x too bright).
                    const double luminance =
                        double(weight) * (.2126 * r.intensityType[0] + .7152 * r.intensityType[1] +
                                          .0722 * r.intensityType[2]);
                    diffuseWeight += luminance;
                    specularWeight += luminance * r.params[3] / r.params[2];
                    float y[9];
                    basis(l, y);
                    for (int k = 0; k < 9; ++k)
                        for (int c = 0; c < 3; ++c)
                            sum[k * 3 + c] += double(weight) * r.intensityType[c] * y[k];
                }
                float *out = &field.coefficients[p * farFieldPointWords];
                for (int k = 0; k < 9; ++k)
                    for (int c = 0; c < 3; ++c) out[k * 3 + c] = float(sum[k * 3 + c] * kBand[k]);
                out[27] = diffuseWeight > 0 ? float(specularWeight / diffuseWeight) : 0.f;
            }
        };
        const size_t work = points * eligible.size();
        const unsigned threads =
            work < (1u << 16) ? 1u : std::max(1u, std::min(16u, ovr::detail::hostConcurrency()));
        const size_t chunk = (points + threads - 1) / threads;
        ovr::detail::forEachIndex((points + chunk - 1) / chunk, threads, [&](size_t t) {
            fill(t * chunk, std::min(points, (t + 1) * chunk));
        });
    }
    for (size_t e = 0; e < eligible.size(); ++e)
        input[eligible[e]].positionRange[3] = range[e];
    if (!candidate.empty()) records = std::move(candidate);
    return field;
}

} // namespace ovr::lighting
