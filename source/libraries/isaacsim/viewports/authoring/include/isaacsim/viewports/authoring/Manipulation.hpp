// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <isaacsim/viewports/authoring/Export.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>
namespace isaacsim
{
namespace viewports
{
namespace authoring
{
/** @brief World-space rigid pose, using an xyzw unit quaternion. */
struct Pose
{
    /** @brief World position x, y, z. */
    std::array<float, 3> position{};
    /** @brief World orientation as an x, y, z, w unit quaternion. */
    std::array<float, 4> orientation{ 0, 0, 0, 1 };
};
/**
 * @brief Validate a pose and renormalize its orientation.
 * @param[in] pose Pose to validate.
 * @return @p pose with its orientation scaled to unit length.
 * @throws std::invalid_argument If a component is not finite, or the orientation's length differs from 1 by more
 *         than 0.001.
 */
ISAACSIM_VIEWPORTS_AUTHORING_API Pose validatePose(Pose pose);
/** @brief Adapter state retained for cancelling a gesture, including optional velocities. */
struct CapturedPose
{
    /** @brief Pose of the object when the gesture began. */
    Pose pose;
    /** @brief Adapter-defined state that @ref PoseBackend::restore receives back, or null. */
    std::shared_ptr<void> state;
};
/** @brief Borrowed activation context; only the adapter interprets context. */
struct Activation
{
    /**
     * @brief Identifier of the participant activation, such as the simulation time in nanoseconds.
     * @details @ref LiveManipulation::tick holds a pose at most once per distinct value.
     */
    int64_t time = 0;
    /** @brief Adapter-defined context, such as the activation's simulation view; not owned. */
    const void* context = nullptr;
};
/** @brief Backend-independent pose access, invoked exclusively on the participant worker. */
class ISAACSIM_VIEWPORTS_AUTHORING_API PoseBackend
{
public:
    virtual ~PoseBackend() = default;
    /**
     * @brief Capture the initial pose and adapter state for cancellation.
     * @param[in] path Object identifier.
     * @return Current pose of the object and the state that @ref restore needs.
     */
    virtual CapturedPose capture(const std::string& path) = 0;
    /**
     * @brief Apply a world pose, clearing velocity if the backend simulates physics.
     * @param[in] path Object identifier.
     * @param[in] pose Validated pose to hold.
     * @param[in] activation Current participant activation.
     */
    virtual void hold(const std::string& path, const Pose& pose, const Activation& activation) = 0;
    /**
     * @brief Restore pose and optional velocities from the captured state.
     * @param[in] path Object identifier.
     * @param[in] pose Value that @ref capture returned when the gesture began.
     * @param[in] activation Current participant activation.
     */
    virtual void restore(const std::string& path, const CapturedPose& pose, const Activation& activation) = 0;
    /**
     * @brief Publish any pending batched writes at this activation.
     * @param[in] activation Current participant activation.
     */
    virtual void flush(const Activation& activation) = 0;
    /**
     * @brief Release adapter caches when a hold ends or expires, or a captured pose is invalid.
     * @details For end and cancel, it runs immediately after the final @ref hold or @ref restore and before
     *          @ref flush publishes the activation, so batched writes that are still pending must survive it; drop
     *          only per-object caches. A pose that a backend keeps to apply later, such as one held while physics
     *          is suspended, is not a cache and must survive release too: release also runs on lease expiry.
     *          Must not access a simulation view: expiry can run outside an activation.
     * @param[in] path Object identifier.
     */
    virtual void release([[maybe_unused]] const std::string& path) noexcept
    {
    }
};
/** @brief Ordered, leased gesture command. Object identifiers are opaque to the core. */
struct GestureCommand
{
    /** @brief One of begin, update, heartbeat, end or cancel. */
    std::string action;
    /** @brief Non-empty object identifier, interpreted only by the backend. */
    std::string path;
    /** @brief Non-empty gesture identifier, unique per owner. */
    std::string gesture;
    /** @brief Nonnegative sequence that increases within the gesture. */
    int64_t sequence = 0;
    /** @brief Pose to hold; required for update and ignored otherwise. */
    std::optional<Pose> pose;
};
/**
 * @brief Native live gesture state. Single-worker use; leases run on a monotonic clock, independent of simulation
 * time.
 */
class ISAACSIM_VIEWPORTS_AUTHORING_API LiveManipulation
{
public:
    /** @brief Maximum retained started-gesture identifiers for duplicate rejection. */
    static constexpr std::size_t s_kGestureHistoryLimit = 1024;

    /**
     * @brief Create a controller over a pose backend.
     * @param[in] backend Pose backend.
     * @param[in] leaseSeconds Finite, positive lease renewed by each command.
     * @param[in] clock Monotonic clock in seconds that leases are measured with; defaults to
     *            std::chrono::steady_clock. Its exceptions propagate from the calls that read it.
     * @throws std::invalid_argument If @p backend is null or @p leaseSeconds is not finite and positive.
     */
    explicit LiveManipulation(std::shared_ptr<PoseBackend> backend,
                              double leaseSeconds = 3.0,
                              std::function<double()> clock = {});
    ~LiveManipulation();
    /**
     * @brief Apply a command; rejected validation never advances the lease or sequence.
     * @details Exceptions from the backend propagate; a failed hold or restore, or an invalid captured pose,
     *          releases the object.
     * @param[in] owner Non-empty session identifier.
     * @param[in] command Command whose action is begin, update, heartbeat, end or cancel.
     * @param[in] activation Current participant activation.
     * @return Resulting pose of the object.
     * @throws std::invalid_argument If the command is malformed, the gesture already began or the object is already
     *         held, the lease expired or belongs to another gesture, the sequence does not increase, the pose is
     *         invalid, or the clock returns a time that is not finite.
     */
    Pose apply(const std::string& owner, const GestureCommand& command, const Activation& activation);
    /**
     * @brief Release expired leases without holding poses or flushing output.
     * @throws std::invalid_argument If the clock returns a time that is not finite.
     */
    void releaseExpired();
    /**
     * @brief Release expired holds and publish once per activation, then flush the backend.
     * @param[in] activation Current participant activation.
     * @throws std::invalid_argument If the clock returns a time that is not finite.
     */
    void tick(const Activation& activation);
    /**
     * @brief List the objects that are currently held.
     * @return Object identifiers in lexicographic order.
     */
    std::vector<std::string> getHeld() const;

private:
    class State;
    std::unique_ptr<State> m_state;
};
}
}
}
