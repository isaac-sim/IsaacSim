// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

/* Official-phase sensor cadence helpers for the portable OVRTX adapter.
 *
 * OVRTX authors frameRate and startTime as rational double2 values.  A
 * scheduler that repeatedly adds the rounded period eventually moves a tick
 * across a public step boundary. Match OVRTX 0.4's FixedPrecisionTime
 * construction instead: collapse each authored value to double, round the
 * start and direct per-index offset independently, then add their integer
 * nanoseconds:
 *
 *     round_ns(double(start_numerator / start_denominator) * 1e9)
 *       + round_ns((double(tick_index) /
 *                   double(rate_numerator / rate_denominator)) * 1e9)
 *
 * Both interval boundaries and presentation times live on the same
 * non-negative integer-nanosecond clock used by OVRTX 0.4. The final public
 * timestamp is still a double (the OVRTX ABI), but it is only a serialization
 * of that integer tick. History is a value type so callers can plan into a
 * copy and commit it only after rendering the complete product set succeeds.
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace ovrtx_ovgl_cadence {

inline constexpr int64_t kNanosecondsPerSecond = INT64_C(1000000000);
inline constexpr size_t kMaxFramesPerStep = size_t{1024} * size_t{1024};
inline constexpr int64_t
    kDefaultMinimumContinuousRenderDurationNanoseconds = INT64_C(10000);

struct Rational {
    double numerator = 0.0;
    double denominator = 1.0;
};

// frameLimit when none applies. Zero is a limit of no frames.
inline constexpr uint64_t kUnlimitedFrames = std::numeric_limits<uint64_t>::max();

struct Definition {
    Rational frame_rate{0.0, 1.0};
    Rational start_time{0.0, 1.0};
    // The maximum number of completed frames for one activation of the
    // product; kUnlimitedFrames when unlimited.
    uint64_t frame_limit = kUnlimitedFrames;
};

struct History {
    Definition definition{};
    // Semantic values cached for validation/diagnostics and the exact integer
    // start phase produced by OVRTX 0.4's FixedPrecisionTime(double).
    double period_seconds = 0.0;
    double authored_start_seconds = 0.0;
    int64_t authored_start_nanoseconds = 0;
    // Tick indices always remain on the authored startTime grid. Activation,
    // omission/reintroduction, and reset discard counters but never re-phase
    // that grid to the current simulation time.
    uint64_t next_tick_index = 1;
    uint64_t completed_frame_count = 0;
    bool initialized = false;
};

// Continuous exposure scheduling has deliberately separate history from the
// instant cadence above. Official OVRTX computes every exposure from the
// authored grid on every simulation step; the only persistent per-sensor
// state is callback-accepted frame metadata.
struct ContinuousDefinition {
    Definition cadence{};
    Rational capture_duration{0.0, 1.0};
};

struct ContinuousHistory {
    ContinuousDefinition definition{};
    double period_seconds = 0.0;
    double authored_start_seconds = 0.0;
    double capture_duration_seconds = 0.0;
    int64_t authored_start_nanoseconds = 0;
    int64_t tick_interval_nanoseconds = 0;
    int64_t capture_duration_nanoseconds = 0;

    // These fields mirror SensorInfo's state. They change only after a render
    // callback passes the duration filter. completed_frame_count includes
    // exposures the frame limit blocked.
    uint64_t completed_frame_count = 0;
    uint64_t frame_split_index = 0;
    int64_t full_frame_start_nanoseconds = 0;
    double full_frame_start_time = 0.0;
    // As in OVRTX, once the frame limit blocks a slice of an exposure, every
    // slice is dropped, even after the limit is raised, until that exposure
    // ends. Exposures blocked meanwhile do not extend it.
    bool dropping = false;
    uint64_t dropping_until_tick = 0;
    bool initialized = false;
};

struct ExposureSlice {
    uint64_t tick_index = 0;
    int64_t authored_exposure_start_nanoseconds = 0;
    int64_t authored_exposure_end_nanoseconds = 0;
    int64_t render_start_nanoseconds = 0;
    int64_t render_end_nanoseconds = 0;
    int64_t full_frame_start_nanoseconds = 0;
    // These are the exact public callback values after the source's clamp
    // back to the original (possibly non-nanosecond-aligned) input doubles.
    double render_start_time = 0.0;
    double render_end_time = 0.0;
    double full_frame_start_time = 0.0;
    uint64_t frame_number = 0;
    uint64_t frame_split_index = 0;
    bool is_full_frame = false;
};

enum class ScheduleError {
    kNone,
    kInvalidInterval,
    kInvalidDefinition,
    kTimelinePrecision,
    kIndexExhausted,
    kTooManyFrames,
};

enum class ClockError {
    kNone,
    kInvalidTime,
    kOutOfRange,
    kCollapsedDelta,
};

inline const char* schedule_error_string(ScheduleError error) noexcept {
    switch (error) {
    case ScheduleError::kNone: return "none";
    case ScheduleError::kInvalidInterval: return "invalid sensor step interval";
    case ScheduleError::kInvalidDefinition: return "invalid sensor cadence definition";
    case ScheduleError::kTimelinePrecision: return "frame period is below timeline precision";
    case ScheduleError::kIndexExhausted: return "sensor tick index is exhausted";
    case ScheduleError::kTooManyFrames: return "sensor schedule exceeds the per-step frame safety limit";
    }
    return "unknown sensor cadence error";
}

inline bool rational_value(const Rational& rational, double* out) noexcept {
    if (!out || !std::isfinite(rational.numerator) ||
        !std::isfinite(rational.denominator) || rational.denominator == 0.0)
        return false;
    const double value = rational.numerator / rational.denominator;
    if (!std::isfinite(value)) return false;
    *out = value;
    return true;
}

inline bool definition_values(const Definition& definition,
                              double* out_period_seconds,
                              double* out_start_seconds) noexcept {
    double frame_rate_hz = 0.0;
    double start_seconds = 0.0;
    if (!out_period_seconds || !out_start_seconds ||
        !(definition.frame_rate.numerator > 0.0) ||
        !(definition.frame_rate.denominator > 0.0) ||
        definition.start_time.numerator < 0.0 ||
        !(definition.start_time.denominator > 0.0) ||
        !rational_value(definition.frame_rate, &frame_rate_hz) ||
        !(frame_rate_hz > 0.0) ||
        !rational_value(definition.start_time, &start_seconds) ||
        start_seconds < 0.0)
        return false;
    const double period_seconds =
        definition.frame_rate.denominator / definition.frame_rate.numerator;
    if (!std::isfinite(period_seconds) || !(period_seconds > 0.0) ||
        frame_rate_hz > static_cast<double>(kNanosecondsPerSecond))
        return false;
    *out_period_seconds = period_seconds;
    *out_start_seconds = start_seconds;
    return true;
}

inline ScheduleError round_half_up_nanoseconds(long double nanoseconds,
                                               int64_t* out) noexcept {
    if (!out || !std::isfinite(nanoseconds))
        return ScheduleError::kTimelinePrecision;
    // Decompose before applying the half threshold. `floor(x + 0.5)` loses an
    // already-integral unit at sufficiently large magnitudes on Apple
    // platforms, where long double has the same precision as double (for
    // example 2^52 + 1 can become 2^52 + 2). This preserves mathematical
    // floor(x + 0.5), including its signed tie behavior, without performing
    // that precision-losing addition.
    long double integral = 0.0L;
    const long double fractional = std::modf(nanoseconds, &integral);
    long double rounded = integral;
    if (fractional >= 0.5L)
        rounded += 1.0L;
    else if (fractional < -0.5L)
        rounded -= 1.0L;
    constexpr long double kInt64Minimum = -9223372036854775808.0L;
    constexpr long double kInt64ExclusiveUpper = 9223372036854775808.0L;
    if (!std::isfinite(rounded) || rounded < kInt64Minimum ||
        rounded >= kInt64ExclusiveUpper)
        return ScheduleError::kTimelinePrecision;
    *out = static_cast<int64_t>(rounded);
    return ScheduleError::kNone;
}

inline ScheduleError seconds_to_nanoseconds(double seconds,
                                            int64_t* out) noexcept {
    if (!std::isfinite(seconds)) return ScheduleError::kInvalidInterval;
    return round_half_up_nanoseconds(
        static_cast<long double>(seconds) *
            static_cast<long double>(kNanosecondsPerSecond),
        out);
}

// OVRTX 0.4's FixedPrecisionTime constructor performs the multiplication and
// std::round in double, not extended precision. Use this only for authored
// scheduler components; simulation boundaries retain their compensated
// integer-clock conversion above.
inline ScheduleError fixed_precision_time_nanoseconds(
    double seconds, int64_t* out) noexcept {
    if (!out || !std::isfinite(seconds))
        return ScheduleError::kTimelinePrecision;
    const double nanoseconds =
        seconds * static_cast<double>(kNanosecondsPerSecond);
    if (!std::isfinite(nanoseconds))
        return ScheduleError::kTimelinePrecision;
    const double rounded = std::round(nanoseconds);
    constexpr double kInt64Minimum = -9223372036854775808.0;
    // The upper bound is exclusive because +2^63 cannot be represented by
    // int64_t even though it is exactly representable as a double.
    constexpr double kInt64ExclusiveUpper = 9223372036854775808.0;
    if (!std::isfinite(rounded) || rounded < kInt64Minimum ||
        rounded >= kInt64ExclusiveUpper)
        return ScheduleError::kTimelinePrecision;
    *out = static_cast<int64_t>(rounded);
    return ScheduleError::kNone;
}

inline double nanoseconds_to_seconds(int64_t nanoseconds) noexcept {
    return static_cast<double>(nanoseconds) /
           static_cast<double>(kNanosecondsPerSecond);
}

inline bool equivalent_rational(const Rational& lhs,
                                const Rational& rhs) noexcept {
    double lhs_value = 0.0;
    double rhs_value = 0.0;
    if (!rational_value(lhs, &lhs_value) || !rational_value(rhs, &rhs_value))
        return false;
    // OVRTX consumes the collapsed numerator/denominator double, not the
    // mathematical rational. Cross multiplication can round two distinct
    // quotients to equal products (notably when Apple long double == double),
    // incorrectly preserving history whose fixed timestamps differ.
    return lhs_value == rhs_value;
}

inline bool same_definition(const History& history,
                            const Definition& definition) noexcept {
    double period_seconds = 0.0;
    double start_seconds = 0.0;
    return history.initialized &&
           definition_values(definition, &period_seconds, &start_seconds) &&
           equivalent_rational(history.definition.frame_rate,
                               definition.frame_rate) &&
           equivalent_rational(history.definition.start_time,
                               definition.start_time) &&
           history.definition.frame_limit == definition.frame_limit;
}

inline ScheduleError initialize_history(const Definition& definition,
                                        double step_start,
                                        History* out_history) noexcept {
    if (!out_history || !std::isfinite(step_start) || step_start < 0.0)
        return ScheduleError::kInvalidInterval;
    double period_seconds = 0.0;
    double start_seconds = 0.0;
    if (!definition_values(definition, &period_seconds, &start_seconds))
        return ScheduleError::kInvalidDefinition;
    int64_t step_start_nanoseconds = 0;
    const ScheduleError boundary_error =
        seconds_to_nanoseconds(step_start, &step_start_nanoseconds);
    if (boundary_error != ScheduleError::kNone) return boundary_error;
    int64_t authored_start_nanoseconds = 0;
    const ScheduleError authored_start_error =
        fixed_precision_time_nanoseconds(start_seconds,
                                         &authored_start_nanoseconds);
    if (authored_start_error != ScheduleError::kNone)
        return authored_start_error;

    History history;
    history.definition = definition;
    history.period_seconds = period_seconds;
    history.authored_start_seconds = start_seconds;
    history.authored_start_nanoseconds = authored_start_nanoseconds;
    history.next_tick_index = 1;
    history.completed_frame_count = 0;
    history.initialized = true;
    *out_history = history;
    return ScheduleError::kNone;
}

inline long double epoch_nanoseconds_value(const History& history) noexcept {
    return static_cast<long double>(history.authored_start_nanoseconds);
}

// Fixed-clock timestamp for an arbitrary tick. This is intentionally
// direct-indexed and is also used by the adversarial no-render unit tests.
inline ScheduleError timestamp_ns_at(const History& history,
                                     uint64_t tick_index,
                                     int64_t* out_timestamp_ns) noexcept {
    if (!history.initialized || !out_timestamp_ns || tick_index == 0)
        return ScheduleError::kInvalidDefinition;
    if (tick_index >
        static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
        return ScheduleError::kIndexExhausted;
    double frame_rate_hz = 0.0;
    if (!rational_value(history.definition.frame_rate, &frame_rate_hz) ||
        !(frame_rate_hz > 0.0))
        return ScheduleError::kInvalidDefinition;
    // This operation order is source-significant: official OVRTX converts
    // the index to double, divides by the already-collapsed double rate, and
    // constructs a second FixedPrecisionTime before integer addition.
    const double offset_seconds =
        static_cast<double>(tick_index) / frame_rate_hz;
    int64_t offset_nanoseconds = 0;
    const ScheduleError offset_error =
        fixed_precision_time_nanoseconds(offset_seconds,
                                         &offset_nanoseconds);
    if (offset_error != ScheduleError::kNone) return offset_error;
    if (offset_nanoseconds < 0 ||
        history.authored_start_nanoseconds >
            std::numeric_limits<int64_t>::max() - offset_nanoseconds)
        return ScheduleError::kTimelinePrecision;
    *out_timestamp_ns =
        history.authored_start_nanoseconds + offset_nanoseconds;
    return ScheduleError::kNone;
}

// OVRTX's public frame metadata remains seconds-as-double. Serialize the
// fixed timestamp only after half-up rounding; never expose the raw rational.
inline ScheduleError timestamp_at(const History& history, uint64_t tick_index,
                                  double* out_timestamp) noexcept {
    if (!out_timestamp) return ScheduleError::kInvalidDefinition;
    int64_t timestamp_ns = 0;
    const ScheduleError error =
        timestamp_ns_at(history, tick_index, &timestamp_ns);
    if (error != ScheduleError::kNone) return error;
    const double public_timestamp = nanoseconds_to_seconds(timestamp_ns);
    if (!std::isfinite(public_timestamp)) return ScheduleError::kTimelinePrecision;
    *out_timestamp = public_timestamp;
    return ScheduleError::kNone;
}

inline ScheduleError first_index_strictly_after_ns(
    const History& history, int64_t boundary_ns, uint64_t minimum_index,
    uint64_t* out_index) noexcept {
    if (!out_index || minimum_index == 0)
        return ScheduleError::kInvalidInterval;
    const long double period_nanoseconds =
        static_cast<long double>(history.definition.frame_rate.denominator) /
        static_cast<long double>(history.definition.frame_rate.numerator) *
        static_cast<long double>(kNanosecondsPerSecond);
    if (!std::isfinite(period_nanoseconds) ||
        !(period_nanoseconds >= 1.0L))
        return ScheduleError::kInvalidDefinition;
    // Estimate from the authored phase and rational period, then correct at
    // the authoritative component-rounded timestamps. Floating estimation
    // therefore never decides an open/closed boundary.
    const long double position =
        (static_cast<long double>(boundary_ns) + 0.5L -
         epoch_nanoseconds_value(history)) / period_nanoseconds;
    if (!std::isfinite(position)) return ScheduleError::kIndexExhausted;

    uint64_t candidate = minimum_index;
    if (position >= 0.0L) {
        const long double floored = std::floor(position);
        if (floored >=
            static_cast<long double>(std::numeric_limits<uint64_t>::max()))
            return ScheduleError::kIndexExhausted;
        // Start one before floor(position), when possible. That remains O(1)
        // for an arbitrarily old cadence while making the correction robust
        // on implementations where long double has double precision.
        const uint64_t floor_index = static_cast<uint64_t>(floored);
        const uint64_t estimated = floor_index > 0 ? floor_index - 1 : 1;
        candidate = std::max(candidate, estimated);
    }

    // Correct an unlikely upward estimation error first.
    while (candidate > minimum_index) {
        int64_t previous_ns = 0;
        ScheduleError error =
            timestamp_ns_at(history, candidate - 1, &previous_ns);
        if (error != ScheduleError::kNone) return error;
        if (previous_ns <= boundary_ns) break;
        --candidate;
    }

    for (;;) {
        int64_t timestamp_ns = 0;
        ScheduleError error =
            timestamp_ns_at(history, candidate, &timestamp_ns);
        if (error != ScheduleError::kNone) return error;
        if (timestamp_ns > boundary_ns) {
            *out_index = candidate;
            return ScheduleError::kNone;
        }
        if (candidate == std::numeric_limits<uint64_t>::max())
            return ScheduleError::kIndexExhausted;
        int64_t next_timestamp_ns = 0;
        error = timestamp_ns_at(history, candidate + 1, &next_timestamp_ns);
        if (error != ScheduleError::kNone) return error;
        if (!(next_timestamp_ns > timestamp_ns))
            return ScheduleError::kTimelinePrecision;
        ++candidate;
    }
}

inline ScheduleError first_index_strictly_after(const History& history,
                                                double boundary,
                                                uint64_t minimum_index,
                                                uint64_t* out_index) noexcept {
    int64_t boundary_ns = 0;
    const ScheduleError error =
        seconds_to_nanoseconds(boundary, &boundary_ns);
    if (error != ScheduleError::kNone) return error;
    return first_index_strictly_after_ns(
        history, boundary_ns, minimum_index, out_index);
}

// The last tick index at or before `boundary_ns`, given that `first_index`
// is. A tick whose timestamp does not fit lies beyond any boundary, so this
// never needs a representable timestamp past the boundary.
inline ScheduleError last_index_at_or_before_ns(const History& history,
                                                int64_t boundary_ns,
                                                uint64_t first_index,
                                                uint64_t* out_index) noexcept {
    const auto at_or_before = [&](uint64_t index, bool* out) {
        int64_t timestamp_ns = 0;
        const ScheduleError error =
            timestamp_ns_at(history, index, &timestamp_ns);
        *out = error == ScheduleError::kNone && timestamp_ns <= boundary_ns;
        return error == ScheduleError::kIndexExhausted ||
                       error == ScheduleError::kTimelinePrecision
                   ? ScheduleError::kNone
                   : error;
    };
    // Exponential then binary search over [low, high): low is at or before
    // the boundary and high is past it.
    uint64_t low = first_index;
    uint64_t high = first_index;
    for (uint64_t stride = 1;; stride *= 2) {
        if (stride > std::numeric_limits<uint64_t>::max() - low) {
            high = std::numeric_limits<uint64_t>::max();
            break;
        }
        high = low + stride;
        bool inside = false;
        const ScheduleError error = at_or_before(high, &inside);
        if (error != ScheduleError::kNone) return error;
        if (!inside) break;
        low = high;
        if (stride > std::numeric_limits<uint64_t>::max() / 2) {
            high = std::numeric_limits<uint64_t>::max();
            break;
        }
    }
    while (high - low > 1) {
        const uint64_t middle = low + (high - low) / 2;
        bool inside = false;
        const ScheduleError error = at_or_before(middle, &inside);
        if (error != ScheduleError::kNone) return error;
        (inside ? low : high) = middle;
    }
    *out_index = low;
    return ScheduleError::kNone;
}

// Schedule the exact public interval (step_start, step_end].  `history` is
// immutable; `out_history` is written only on success, enabling an outer
// render transaction to discard both frames and history after any failure.
inline ScheduleError schedule_interval(const History& history,
                                       double step_start, double step_end,
                                       size_t max_frames,
                                       std::vector<double>* out_timestamps,
                                       History* out_history) {
    if (!out_timestamps || !out_history || !history.initialized ||
        !std::isfinite(step_start) || !std::isfinite(step_end) ||
        step_start < 0.0 || step_end < step_start)
        return ScheduleError::kInvalidInterval;

    out_timestamps->clear();
    int64_t step_start_ns = 0;
    int64_t step_end_ns = 0;
    ScheduleError error =
        seconds_to_nanoseconds(step_start, &step_start_ns);
    if (error != ScheduleError::kNone) return error;
    error = seconds_to_nanoseconds(step_end, &step_end_ns);
    if (error != ScheduleError::kNone) return error;
    if (step_end_ns < step_start_ns)
        return ScheduleError::kInvalidInterval;

    History next = history;

    // Official OVRTX has one exception to the instant-sensor (start, end]
    // rule: a zero-duration call exactly at rounded startTime renders tick 0.
    // Repeated paused calls each render one frame until frameLimit. Tick 1 is
    // still independently scheduled at startTime + one direct-index period.
    if (step_start_ns == step_end_ns &&
        step_end_ns == next.authored_start_nanoseconds) {
        // As in OVRTX, a paused frame the limit blocks still counts.
        if (next.completed_frame_count >= next.definition.frame_limit) {
            if (next.completed_frame_count ==
                std::numeric_limits<uint64_t>::max())
                return ScheduleError::kIndexExhausted;
            ++next.completed_frame_count;
            *out_history = next;
            return ScheduleError::kNone;
        }
        if (max_frames == 0) return ScheduleError::kTooManyFrames;
        out_timestamps->push_back(nanoseconds_to_seconds(step_end_ns));
        ++next.completed_frame_count;
        *out_history = next;
        return ScheduleError::kNone;
    }

    uint64_t index = next.next_tick_index;
    error = first_index_strictly_after_ns(
        next, step_start_ns, index, &index);
    if (error != ScheduleError::kNone) return error;
    next.next_tick_index = index;

    int64_t timestamp_ns = 0;
    error = timestamp_ns_at(next, index, &timestamp_ns);
    if (error != ScheduleError::kNone) return error;
    const double public_step_start = nanoseconds_to_seconds(step_start_ns);
    double previous_public_timestamp = 0.0;
    bool have_previous_public_timestamp = false;
    // As in OVRTX, ticks the limit blocks still advance the frame count, so a
    // limit raised later admits none that have passed. Counts the in-window
    // ticks after `index`, and `index` itself when it is blocked too, then
    // moves past them.
    const auto skip_blocked = [&](bool index_blocked) {
        uint64_t last = index;
        const ScheduleError search =
            last_index_at_or_before_ns(next, step_end_ns, index, &last);
        if (search != ScheduleError::kNone) return search;
        const uint64_t skipped = last - index + (index_blocked ? 1 : 0);
        if (last == std::numeric_limits<uint64_t>::max() ||
            skipped > std::numeric_limits<uint64_t>::max() -
                          next.completed_frame_count)
            return ScheduleError::kIndexExhausted;
        next.completed_frame_count += skipped;
        index = last + 1;
        return ScheduleError::kNone;
    };
    while (timestamp_ns <= step_end_ns) {
        if (next.completed_frame_count >= next.definition.frame_limit) {
            error = skip_blocked(true);
            if (error != ScheduleError::kNone) return error;
            break;
        }
        if (out_timestamps->size() >= max_frames)
            return ScheduleError::kTooManyFrames;
        const double public_timestamp =
            nanoseconds_to_seconds(timestamp_ns);
        if (!std::isfinite(public_timestamp) ||
            !(public_timestamp > public_step_start) ||
            (have_previous_public_timestamp &&
             !(public_timestamp > previous_public_timestamp)))
            return ScheduleError::kTimelinePrecision;
        out_timestamps->push_back(public_timestamp);
        ++next.completed_frame_count;
        previous_public_timestamp = public_timestamp;
        have_previous_public_timestamp = true;
        if (index == std::numeric_limits<uint64_t>::max())
            return ScheduleError::kIndexExhausted;
        if (next.completed_frame_count >= next.definition.frame_limit) {
            error = skip_blocked(false);
            if (error != ScheduleError::kNone) return error;
            break;
        }
        int64_t following_ns = 0;
        error = timestamp_ns_at(next, index + 1, &following_ns);
        if (error != ScheduleError::kNone) return error;
        if (!(following_ns > timestamp_ns))
            return ScheduleError::kTimelinePrecision;
        const double following_public_timestamp =
            nanoseconds_to_seconds(following_ns);
        if (!std::isfinite(following_public_timestamp) ||
            !(following_public_timestamp > public_timestamp))
            return ScheduleError::kTimelinePrecision;
        ++index;
        timestamp_ns = following_ns;
    }
    next.next_tick_index = index;
    *out_history = next;
    return ScheduleError::kNone;
}

inline bool same_continuous_definition(
    const ContinuousHistory& history,
    const ContinuousDefinition& definition) noexcept {
    double period_seconds = 0.0;
    double start_seconds = 0.0;
    double capture_duration_seconds = 0.0;
    return history.initialized &&
           definition_values(definition.cadence, &period_seconds,
                             &start_seconds) &&
           definition.capture_duration.numerator >= 0.0 &&
           definition.capture_duration.denominator > 0.0 &&
           rational_value(definition.capture_duration,
                          &capture_duration_seconds) &&
           capture_duration_seconds > 0.0 &&
           equivalent_rational(history.definition.cadence.frame_rate,
                               definition.cadence.frame_rate) &&
           equivalent_rational(history.definition.cadence.start_time,
                               definition.cadence.start_time) &&
           history.definition.cadence.frame_limit ==
               definition.cadence.frame_limit &&
           equivalent_rational(history.definition.capture_duration,
                               definition.capture_duration);
}

// Initialize continuous callback history without moving the authored phase.
// `step_start` is validated because it is the activation boundary, but it is
// intentionally not incorporated into any timestamp calculation.
inline ScheduleError initialize_continuous_history(
    const ContinuousDefinition& definition, double step_start,
    ContinuousHistory* out_history) noexcept {
    if (!out_history || !std::isfinite(step_start) || step_start < 0.0)
        return ScheduleError::kInvalidInterval;

    int64_t unused_step_start_nanoseconds = 0;
    ScheduleError error = fixed_precision_time_nanoseconds(
        step_start, &unused_step_start_nanoseconds);
    if (error != ScheduleError::kNone) return error;

    double period_seconds = 0.0;
    double start_seconds = 0.0;
    if (!definition_values(definition.cadence, &period_seconds,
                           &start_seconds))
        return ScheduleError::kInvalidDefinition;

    double capture_duration_seconds = 0.0;
    if (definition.capture_duration.numerator < 0.0 ||
        !(definition.capture_duration.denominator > 0.0) ||
        !rational_value(definition.capture_duration,
                        &capture_duration_seconds) ||
        !(capture_duration_seconds > 0.0))
        return ScheduleError::kInvalidDefinition;

    double frame_rate_hz = 0.0;
    if (!rational_value(definition.cadence.frame_rate, &frame_rate_hz) ||
        !(frame_rate_hz > 0.0))
        return ScheduleError::kInvalidDefinition;

    int64_t authored_start_nanoseconds = 0;
    error = fixed_precision_time_nanoseconds(start_seconds,
                                             &authored_start_nanoseconds);
    if (error != ScheduleError::kNone) return error;
    int64_t tick_interval_nanoseconds = 0;
    error = fixed_precision_time_nanoseconds(1.0 / frame_rate_hz,
                                             &tick_interval_nanoseconds);
    if (error != ScheduleError::kNone) return error;
    int64_t capture_duration_nanoseconds = 0;
    error = fixed_precision_time_nanoseconds(capture_duration_seconds,
                                             &capture_duration_nanoseconds);
    if (error != ScheduleError::kNone) return error;

    // A duration that rounds to zero follows OVRTX's instant path and must be
    // sent to schedule_interval. This API models only continuous exposure.
    if (authored_start_nanoseconds < 0 || tick_interval_nanoseconds <= 0 ||
        capture_duration_nanoseconds <= 0)
        return ScheduleError::kInvalidDefinition;
    if (authored_start_nanoseconds >
        std::numeric_limits<int64_t>::max() -
            capture_duration_nanoseconds)
        return ScheduleError::kTimelinePrecision;

    ContinuousHistory next;
    next.definition = definition;
    next.period_seconds = period_seconds;
    next.authored_start_seconds = start_seconds;
    next.capture_duration_seconds = capture_duration_seconds;
    next.authored_start_nanoseconds = authored_start_nanoseconds;
    next.tick_interval_nanoseconds = tick_interval_nanoseconds;
    next.capture_duration_nanoseconds = capture_duration_nanoseconds;
    next.completed_frame_count = 0;
    next.frame_split_index = 0;
    next.full_frame_start_nanoseconds = 0;
    next.full_frame_start_time = 0.0;
    next.initialized = true;
    *out_history = next;
    return ScheduleError::kNone;
}

inline ScheduleError continuous_timestamp_ns_at(
    const ContinuousHistory& history, uint64_t tick_index,
    int64_t* out_timestamp_nanoseconds) noexcept {
    if (!history.initialized || !out_timestamp_nanoseconds ||
        tick_index >
            static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
        return ScheduleError::kIndexExhausted;
    double frame_rate_hz = 0.0;
    if (!rational_value(history.definition.cadence.frame_rate,
                        &frame_rate_hz) ||
        !(frame_rate_hz > 0.0))
        return ScheduleError::kInvalidDefinition;

    // Keep the source-significant operation order from
    // callForEachTickTimeInWindow: double(tick) / collapsed-double-rate,
    // FixedPrecisionTime(offset), then integer addition to fixed startTime.
    const double offset_seconds =
        static_cast<double>(tick_index) / frame_rate_hz;
    int64_t offset_nanoseconds = 0;
    const ScheduleError error = fixed_precision_time_nanoseconds(
        offset_seconds, &offset_nanoseconds);
    if (error != ScheduleError::kNone) return error;
    if (offset_nanoseconds < 0 ||
        history.authored_start_nanoseconds >
            std::numeric_limits<int64_t>::max() - offset_nanoseconds)
        return ScheduleError::kTimelinePrecision;
    *out_timestamp_nanoseconds =
        history.authored_start_nanoseconds + offset_nanoseconds;
    return ScheduleError::kNone;
}

inline ScheduleError first_continuous_index_strictly_after_ns(
    const ContinuousHistory& history, int64_t boundary_nanoseconds,
    uint64_t* out_index) noexcept {
    if (!out_index || !history.initialized)
        return ScheduleError::kInvalidInterval;

    double frame_rate_hz = 0.0;
    if (!rational_value(history.definition.cadence.frame_rate,
                        &frame_rate_hz) ||
        !(frame_rate_hz > 0.0))
        return ScheduleError::kInvalidDefinition;

    // Estimate on the same collapsed-double rate consumed by
    // continuous_timestamp_ns_at, then let exact component-rounded timestamps
    // decide the boundary. Using tick_interval_nanoseconds here is incorrect:
    // its sub-nanosecond rounding error accumulates over the index and can put
    // this lower bound one or many ticks too late (30 Hz crosses one tick after
    // roughly 38 days). Starting one index below floor(position) keeps the
    // exact correction bounded even where long double == double.
    const long double position =
        (static_cast<long double>(boundary_nanoseconds) + 0.5L -
         static_cast<long double>(history.authored_start_nanoseconds)) *
        static_cast<long double>(frame_rate_hz) /
        static_cast<long double>(kNanosecondsPerSecond);
    if (!std::isfinite(position)) return ScheduleError::kIndexExhausted;

    uint64_t candidate = 0;
    if (position >= 0.0L) {
        const long double floored = std::floor(position);
        if (floored > static_cast<long double>(
                          std::numeric_limits<int64_t>::max()))
            return ScheduleError::kIndexExhausted;
        const uint64_t estimated = static_cast<uint64_t>(floored);
        candidate = estimated > 0 ? estimated - 1 : 0;
    }

    while (candidate > 0) {
        int64_t previous_nanoseconds = 0;
        const ScheduleError error = continuous_timestamp_ns_at(
            history, candidate - 1, &previous_nanoseconds);
        if (error != ScheduleError::kNone) return error;
        if (previous_nanoseconds <= boundary_nanoseconds) break;
        --candidate;
    }

    for (;;) {
        int64_t timestamp_nanoseconds = 0;
        ScheduleError error = continuous_timestamp_ns_at(
            history, candidate, &timestamp_nanoseconds);
        if (error != ScheduleError::kNone) return error;
        if (timestamp_nanoseconds > boundary_nanoseconds) {
            *out_index = candidate;
            return ScheduleError::kNone;
        }
        if (candidate == static_cast<uint64_t>(
                             std::numeric_limits<int64_t>::max()))
            return ScheduleError::kIndexExhausted;
        int64_t next_nanoseconds = 0;
        error = continuous_timestamp_ns_at(
            history, candidate + 1, &next_nanoseconds);
        if (error != ScheduleError::kNone) return error;
        if (!(next_nanoseconds > timestamp_nanoseconds))
            return ScheduleError::kTimelinePrecision;
        ++candidate;
    }
}

// Schedule official OVRTX 0.4 continuous exposure callbacks for the exact
// fixed-nanosecond simulation window. Both outputs are transactional: on any
// error (including callback budget exhaustion), neither caller-owned object
// is modified.
inline ScheduleError schedule_continuous_interval(
    const ContinuousHistory& history, double step_start, double step_end,
    size_t max_callbacks, std::vector<ExposureSlice>* out_slices,
    ContinuousHistory* out_history) {
    if (!out_slices || !out_history || !history.initialized ||
        !std::isfinite(step_start) || !std::isfinite(step_end) ||
        step_start < 0.0 || step_end < step_start ||
        history.authored_start_nanoseconds < 0 ||
        history.tick_interval_nanoseconds <= 0 ||
        history.capture_duration_nanoseconds <= 0)
        return ScheduleError::kInvalidInterval;

    int64_t step_start_nanoseconds = 0;
    int64_t step_end_nanoseconds = 0;
    ScheduleError error = fixed_precision_time_nanoseconds(
        step_start, &step_start_nanoseconds);
    if (error != ScheduleError::kNone) return error;
    error = fixed_precision_time_nanoseconds(step_end,
                                             &step_end_nanoseconds);
    if (error != ScheduleError::kNone) return error;
    if (step_start_nanoseconds < 0 ||
        step_end_nanoseconds < step_start_nanoseconds)
        return ScheduleError::kInvalidInterval;

    std::vector<ExposureSlice> planned;
    ContinuousHistory next = history;
    // Every continuous intersection is bounded by both the authored exposure
    // duration and this simulation-window duration. If either is below the
    // source's filter threshold, no candidate can reach scheduleSensor's
    // callback/state/budget path. Avoid enumerating an otherwise unbounded
    // number of guaranteed-filtered high-rate ticks.
    const int64_t step_duration_nanoseconds =
        step_end_nanoseconds - step_start_nanoseconds;
    if (next.capture_duration_nanoseconds <
            kDefaultMinimumContinuousRenderDurationNanoseconds ||
        step_duration_nanoseconds <
            kDefaultMinimumContinuousRenderDurationNanoseconds) {
        *out_slices = std::move(planned);
        *out_history = next;
        return ScheduleError::kNone;
    }
    if (next.authored_start_nanoseconds >
        std::numeric_limits<int64_t>::max() -
            next.capture_duration_nanoseconds)
        return ScheduleError::kTimelinePrecision;
    // Strict intersection requires exposure_start + duration > step_start,
    // equivalently exposure_start > step_start - duration. Lower-bound the
    // actual direct-index timestamps; a repeatedly rounded integer period is
    // only useful for duplicate-callback cardinality, never cadence phase.
    const int64_t active_start_boundary =
        step_start_nanoseconds - next.capture_duration_nanoseconds;
    uint64_t tick_index = 0;
    error = first_continuous_index_strictly_after_ns(
        next, active_start_boundary, &tick_index);
    if (error != ScheduleError::kNone) return error;
    int64_t previous_tick_nanoseconds = 0;
    bool have_previous_tick = false;

    for (;;) {
        int64_t exposure_start_nanoseconds = 0;
        error = continuous_timestamp_ns_at(
            next, tick_index, &exposure_start_nanoseconds);
        if (error != ScheduleError::kNone) return error;
        if (have_previous_tick &&
            exposure_start_nanoseconds <= previous_tick_nanoseconds)
            return ScheduleError::kTimelinePrecision;
        if (exposure_start_nanoseconds > step_end_nanoseconds) break;
        if (exposure_start_nanoseconds >
            std::numeric_limits<int64_t>::max() -
                next.capture_duration_nanoseconds)
            return ScheduleError::kTimelinePrecision;
        const int64_t exposure_end_nanoseconds =
            exposure_start_nanoseconds +
            next.capture_duration_nanoseconds;

        // The source uses strict window intersection for continuous sensors.
        if (step_start_nanoseconds < exposure_end_nanoseconds &&
            exposure_start_nanoseconds < step_end_nanoseconds) {
            const int64_t render_start_nanoseconds = std::max(
                step_start_nanoseconds, exposure_start_nanoseconds);
            const int64_t render_end_nanoseconds = std::min(
                step_end_nanoseconds, exposure_end_nanoseconds);
            const int64_t render_duration_nanoseconds =
                render_end_nanoseconds - render_start_nanoseconds;

            const bool completes =
                exposure_end_nanoseconds <= step_end_nanoseconds;
            // shouldIgnoreRender runs before callback bookkeeping and budget.
            // As in OVRTX, a blocked or dropped exposure still counts when it
            // completes, so a limit raised later admits none that passed.
            const bool blocked = next.completed_frame_count >=
                                 next.definition.cadence.frame_limit;
            if (render_duration_nanoseconds >=
                    kDefaultMinimumContinuousRenderDurationNanoseconds &&
                (blocked || next.dropping)) {
                if (completes) {
                    if (next.completed_frame_count ==
                        std::numeric_limits<uint64_t>::max())
                        return ScheduleError::kIndexExhausted;
                    next.frame_split_index = 0;
                    ++next.completed_frame_count;
                } else if (blocked && !next.dropping) {
                    next.dropping = true;
                    next.dropping_until_tick = tick_index;
                }
            } else if (render_duration_nanoseconds >=
                       kDefaultMinimumContinuousRenderDurationNanoseconds) {
                const double public_render_start_time = std::clamp(
                    nanoseconds_to_seconds(render_start_nanoseconds),
                    step_start, step_end);
                const double public_render_end_time = std::clamp(
                    nanoseconds_to_seconds(render_end_nanoseconds),
                    step_start, step_end);
                const int64_t quotient =
                    render_duration_nanoseconds /
                    next.tick_interval_nanoseconds;
                const int64_t remainder =
                    render_duration_nanoseconds %
                    next.tick_interval_nanoseconds;
                const int64_t sample_count = std::max<int64_t>(
                    INT64_C(1), quotient +
                        static_cast<int64_t>(remainder != 0));

                // generateSamplesInWindow computes distinct sample times but
                // callForEachSampleInWindow intentionally discards them. Thus
                // every callback repeats the complete intersection, and only
                // its last duplicate can complete the authored exposure.
                for (int64_t sample = 0; sample < sample_count; ++sample) {
                    if (planned.size() >= max_callbacks)
                        return ScheduleError::kTooManyFrames;

                    const bool is_last_exposure_sample =
                        sample + 1 == sample_count && completes;
                    if (next.frame_split_index == 0)
                        next.full_frame_start_nanoseconds =
                            render_start_nanoseconds;
                    if (next.frame_split_index == 0)
                        next.full_frame_start_time =
                            public_render_start_time;

                    ExposureSlice slice;
                    slice.tick_index = tick_index;
                    slice.authored_exposure_start_nanoseconds =
                        exposure_start_nanoseconds;
                    slice.authored_exposure_end_nanoseconds =
                        exposure_end_nanoseconds;
                    slice.render_start_nanoseconds =
                        render_start_nanoseconds;
                    slice.render_end_nanoseconds = render_end_nanoseconds;
                    slice.full_frame_start_nanoseconds =
                        next.full_frame_start_nanoseconds;
                    slice.render_start_time = public_render_start_time;
                    slice.render_end_time = public_render_end_time;
                    slice.full_frame_start_time =
                        next.full_frame_start_time;
                    slice.frame_number = next.completed_frame_count;
                    slice.frame_split_index = next.frame_split_index;
                    slice.is_full_frame = is_last_exposure_sample;
                    planned.push_back(slice);

                    if (is_last_exposure_sample) {
                        if (next.completed_frame_count ==
                            std::numeric_limits<uint64_t>::max())
                            return ScheduleError::kIndexExhausted;
                        next.frame_split_index = 0;
                        ++next.completed_frame_count;
                    } else {
                        if (next.frame_split_index ==
                            std::numeric_limits<uint64_t>::max())
                            return ScheduleError::kIndexExhausted;
                        ++next.frame_split_index;
                    }
                }
            }
            // The drop ends when the interrupted exposure ends, even when its
            // last slice is too short to render, as in OVRTX.
            if (next.dropping && tick_index == next.dropping_until_tick &&
                completes)
                next.dropping = false;
        }

        if (tick_index ==
            static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
            return ScheduleError::kIndexExhausted;
        previous_tick_nanoseconds = exposure_start_nanoseconds;
        have_previous_tick = true;
        ++tick_index;
    }

    *out_slices = std::move(planned);
    *out_history = next;
    return ScheduleError::kNone;
}

// Integer-nanosecond simulation clock with a compensated exact accumulator.
// The accumulator makes equivalent split and large steps reach the same
// half-up endpoint. `nanoseconds` is the canonical boundary used for cadence
// and `value()` is only its double ABI serialization.
struct CompensatedClock {
    int64_t nanoseconds = 0;
    // Exact delta remainder relative to `nanoseconds`, maintained as a
    // two-double value in nanoseconds. Keeping this small avoids losing the
    // residual when the absolute simulation epoch is large (notably on
    // Apple platforms where long double has double precision).
    double residual_high_nanoseconds = 0.0;
    double residual_low_nanoseconds = 0.0;

    double value() const noexcept {
        return nanoseconds_to_seconds(nanoseconds);
    }

    ClockError reset(double time) noexcept {
        if (!std::isfinite(time) || time < 0.0)
            return ClockError::kInvalidTime;
        int64_t reset_nanoseconds = 0;
        if (seconds_to_nanoseconds(time, &reset_nanoseconds) !=
            ScheduleError::kNone)
            return ClockError::kOutOfRange;
        const double public_time =
            nanoseconds_to_seconds(reset_nanoseconds);
        int64_t round_trip_nanoseconds = 0;
        if (!std::isfinite(public_time) ||
            seconds_to_nanoseconds(public_time, &round_trip_nanoseconds) !=
                ScheduleError::kNone ||
            round_trip_nanoseconds != reset_nanoseconds)
            return ClockError::kOutOfRange;
        // Reset enters the fixed clock exactly at its serialized boundary;
        // sub-nanosecond input is intentionally discarded once, half-up.
        nanoseconds = reset_nanoseconds;
        residual_high_nanoseconds = 0.0;
        residual_low_nanoseconds = 0.0;
        return ClockError::kNone;
    }

    ClockError advanced(double delta, CompensatedClock* out) const noexcept {
        if (!out || !std::isfinite(delta) || delta < 0.0)
            return ClockError::kInvalidTime;
        if (delta == 0.0) {
            *out = *this;
            return ClockError::kNone;
        }
        double integral_seconds = 0.0;
        const double fractional_seconds =
            std::modf(delta, &integral_seconds);
        constexpr int64_t kMaximumWholeSeconds =
            std::numeric_limits<int64_t>::max() / kNanosecondsPerSecond;
        if (integral_seconds < 0.0 ||
            integral_seconds > static_cast<double>(kMaximumWholeSeconds))
            return ClockError::kOutOfRange;
        const int64_t whole_seconds = static_cast<int64_t>(integral_seconds);
        const int64_t whole_second_nanoseconds =
            whole_seconds * kNanosecondsPerSecond;

        const double fractional_nanoseconds_exact =
            fractional_seconds * static_cast<double>(kNanosecondsPerSecond);
        if (!std::isfinite(fractional_nanoseconds_exact))
            return ClockError::kOutOfRange;
        // Recover the exact multiplication residue. This matters on Apple
        // Silicon, where long double cannot retain it for us.
        const double multiplication_error = std::fma(
            fractional_seconds,
            static_cast<double>(kNanosecondsPerSecond),
            -fractional_nanoseconds_exact);
        double integral_fractional_nanoseconds = 0.0;
        const double fractional_nanoseconds =
            std::modf(fractional_nanoseconds_exact,
                      &integral_fractional_nanoseconds);
        if (integral_fractional_nanoseconds < 0.0 ||
            integral_fractional_nanoseconds >
                static_cast<double>(kNanosecondsPerSecond))
            return ClockError::kOutOfRange;

        // Compensated addition of the fractional delta to the existing small
        // residual. The exact sum remains in [-0.5, 1.5) ns after every
        // successful step, so deciding the half-up carry does not depend on
        // the magnitude of the absolute epoch.
        const double sum =
            residual_high_nanoseconds + fractional_nanoseconds;
        const double virtual_delta = sum - residual_high_nanoseconds;
        const double error =
            (residual_high_nanoseconds - (sum - virtual_delta)) +
            (fractional_nanoseconds - virtual_delta);
        const double residual = residual_low_nanoseconds + error;
        const double first_normalized = sum + residual;
        const double virtual_residual = first_normalized - sum;
        const double first_normalized_low =
            (sum - (first_normalized - virtual_residual)) +
            (residual - virtual_residual);
        const double corrected_sum = first_normalized + multiplication_error;
        const double virtual_correction = corrected_sum - first_normalized;
        const double correction_error =
            (first_normalized - (corrected_sum - virtual_correction)) +
            (multiplication_error - virtual_correction);
        const double corrected_residual =
            first_normalized_low + correction_error;
        const double normalized = corrected_sum + corrected_residual;
        const double virtual_corrected_residual = normalized - corrected_sum;
        const double normalized_low =
            (corrected_sum - (normalized - virtual_corrected_residual)) +
            (corrected_residual - virtual_corrected_residual);
        if (!std::isfinite(normalized) || !std::isfinite(normalized_low))
            return ClockError::kOutOfRange;
        int64_t carry = 0;
        if (normalized < -0.5 ||
            (normalized == -0.5 && normalized_low < 0.0)) {
            carry = -1;
        } else if (normalized > 0.5 ||
                   (normalized == 0.5 && normalized_low >= 0.0)) {
            carry = 1;
        }

        const int64_t fractional_whole_nanoseconds =
            static_cast<int64_t>(integral_fractional_nanoseconds);
        if (whole_second_nanoseconds >
            std::numeric_limits<int64_t>::max() -
                fractional_whole_nanoseconds)
            return ClockError::kOutOfRange;
        const int64_t whole_nanoseconds =
            whole_second_nanoseconds + fractional_whole_nanoseconds;
        if (carry > 0 && whole_nanoseconds >
            std::numeric_limits<int64_t>::max() - carry)
            return ClockError::kOutOfRange;
        const int64_t advance_nanoseconds = whole_nanoseconds + carry;
        if (advance_nanoseconds < 0)
            return ClockError::kOutOfRange;
        if (nanoseconds >
            std::numeric_limits<int64_t>::max() - advance_nanoseconds)
            return ClockError::kOutOfRange;
        const int64_t next_nanoseconds = nanoseconds + advance_nanoseconds;
        const double public_time = nanoseconds_to_seconds(next_nanoseconds);
        // A positive public step must advance both the fixed clock and its
        // double representation. Otherwise an open/closed interval and the
        // returned StepResult would disagree about whether time advanced.
        if (next_nanoseconds <= nanoseconds || !(public_time > value()))
            return ClockError::kCollapsedDelta;
        int64_t round_trip_nanoseconds = 0;
        if (!std::isfinite(public_time) ||
            seconds_to_nanoseconds(public_time, &round_trip_nanoseconds) !=
                ScheduleError::kNone ||
            round_trip_nanoseconds != next_nanoseconds)
            return ClockError::kOutOfRange;
        out->nanoseconds = next_nanoseconds;
        out->residual_high_nanoseconds = normalized - carry;
        out->residual_low_nanoseconds = normalized_low;
        return ClockError::kNone;
    }
};

}  // namespace ovrtx_ovgl_cadence
