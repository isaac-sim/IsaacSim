// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/viewports/manager/Export.h>
#include <isaacsim/viewports/manager/Frame.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace manager
{
/** @brief Ownership mismatch; hosts must supply authenticated session identifiers. */
class PermissionError : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};

/** @brief An unknown source, viewport, scene, object, or transaction identifier. */
class ResourceNotFound : public std::out_of_range
{
public:
    using std::out_of_range::out_of_range;
};

/** @brief One borrowed producer subscription, serialized by its viewport manager. */
class ISAACSIM_VIEWPORTS_MANAGER_API ViewportConnection
{
public:
    virtual ~ViewportConnection() = default;
    /** @brief Return a presentation descriptor containing a string type. */
    virtual Metadata describe() const = 0;
    /** @brief Apply visible demand without stopping independently owned acquisition. */
    virtual void setDemand(bool visible, uint32_t width, uint32_t height) = 0;
    /**
     * @brief Return the latest retained image; embedded sources may reject image access.
     * @return Latest frame, or std::nullopt when no frame is available yet.
     * @throws std::logic_error From the default implementation, for sources that provide no image frames.
     */
    virtual std::optional<ViewportFrame> readFrame();
    /**
     * @brief Return supported point/region/multiple_hits/exact_capture/native_events operations.
     * @return JSON object of boolean flags; the default implementation sets every flag to false.
     */
    virtual Metadata pickingCapabilities() const;
    /** @brief Pick a normalized point or region. Hits carry object_id and optional prim_path/position/distance.
     * Unsupported operations must fail explicitly. Providers validate optional capture identity atomically
     * with picking; they must not silently substitute a newer frame when exact_capture is requested.
     * @param[in] request Validated pick request.
     * @return JSON object with a hits array.
     * @throws std::invalid_argument From the default implementation, which does not support picking.
     */
    virtual Metadata pick(const Metadata& request);
    /** @brief Release only this subscription. Called once, including failed or late startup. */
    virtual void close() = 0;
};

/** @brief Discoverable source with a lazy connection factory. */
struct ViewportSource
{
    /** @brief Stable opaque output identifier. */
    std::string sourceId;
    /** @brief Display label. */
    std::string label;
    /** @brief Backend identifier. */
    std::string provider;
    /** @brief Background connection factory; must eventually complete. */
    std::function<std::shared_ptr<ViewportConnection>()> connect;
    /** @brief Supported optional operations. */
    std::vector<std::string> capabilities{};
    /** @brief Declared clock, when available. */
    std::optional<std::string> clock{};
};

/** @brief Shared output lifetimes with independent, owner-scoped viewport subscriptions.
 * Provider callbacks never hold the registry lock. stop() initiates cleanup without blocking;
 * waitStopped() lets native hosts drain callbacks before unloading plugins or their runtime.
 */
class ISAACSIM_VIEWPORTS_MANAGER_API ViewportManager
{
public:
    /** @brief Largest viewport width or height in pixels accepted by update(). */
    static constexpr uint32_t s_kMaxViewportDimension = 8192;
    /** @brief Create an empty manager. */
    ViewportManager();
    ~ViewportManager();
    ViewportManager(const ViewportManager&) = delete;
    ViewportManager& operator=(const ViewportManager&) = delete;
    /**
     * @brief Register a source without starting its producer.
     * @param[in] source Source to register.
     * @throws std::invalid_argument If the id, label, provider or connection factory is empty, or the id is already
     *         registered.
     * @throws std::runtime_error If the manager has stopped.
     */
    void registerSource(ViewportSource source);
    /**
     * @brief Remove a source that has no open subscriptions.
     * @param[in] sourceId Identifier of the source to remove.
     * @throws std::invalid_argument If the source has open viewports.
     * @throws ResourceNotFound If the source is not registered.
     */
    void unregisterSource(const std::string& sourceId);
    /**
     * @brief Describe registered sources without invoking providers.
     * @return JSON array with one describeSource() object per registered source.
     */
    Metadata listSources() const;
    /**
     * @brief Open a viewport subscription; the source connects in the background.
     * @details Opening an existing viewport identifier with the same owner and source returns its current state.
     * @param[in] sourceId Registered source to display.
     * @param[in] owner Non-empty session identifier that owns the subscription.
     * @param[in] viewportId Optional identifier of at most 128 characters; a unique one is generated when empty.
     * @return JSON state of the viewport.
     * @throws std::invalid_argument If the owner is empty, the identifier is too long or bound to another source, or
     *         the manager already has 1024 subscriptions or the owner has 128.
     * @throws std::runtime_error If the manager has stopped.
     * @throws PermissionError If the identifier belongs to another owner.
     * @throws ResourceNotFound If the source is not registered.
     */
    Metadata open(const std::string& sourceId, const std::string& owner, std::string viewportId = {});
    /**
     * @brief Read state and renew the owner's inactivity lease.
     * @param[in] viewportId Viewport to read.
     * @param[in] owner Owner of the viewport.
     * @return JSON state of the viewport.
     * @throws ResourceNotFound If the viewport does not exist.
     * @throws PermissionError If the viewport belongs to another owner.
     */
    Metadata getState(const std::string& viewportId, const std::string& owner);
    /**
     * @brief List and renew only the caller's subscriptions.
     * @param[in] owner Owner whose viewports to list.
     * @return JSON array with the state of each of the owner's viewports; empty when the owner has none.
     */
    Metadata listStates(const std::string& owner);
    /**
     * @brief Check a subscription without renewing its inactivity lease.
     * @param[in] viewportId Viewport to check.
     * @param[in] owner Expected owner of the viewport.
     * @param[in] sourceId Expected source of the viewport.
     * @return True if the viewport exists and matches both owner and source, even when hidden.
     */
    bool hasSubscription(const std::string& viewportId, const std::string& owner, const std::string& sourceId) const;
    /**
     * @brief Whether any open, visible pane displays this source; never changes the producer.
     * @param[in] sourceId Source to query.
     * @return True when a visible viewport displays the source; false otherwise, including for an unknown source.
     */
    bool isVisible(const std::string& sourceId) const;
    /**
     * @brief Set a viewport's visibility and size, and renew the owner's lease.
     * @details The source receives the aggregate demand of its viewports in the background: visible when any viewport
     * is visible, with the dimensions of the largest visible area.
     * @param[in] viewportId Viewport to update.
     * @param[in] owner Owner of the viewport.
     * @param[in] visible Whether the viewport is visible.
     * @param[in] width Width in pixels, from 1 to 8192.
     * @param[in] height Height in pixels, from 1 to 8192.
     * @return JSON state of the viewport.
     * @throws std::invalid_argument If a dimension is outside [1, 8192].
     * @throws ResourceNotFound If the viewport does not exist.
     * @throws PermissionError If the viewport belongs to another owner.
     */
    Metadata update(const std::string& viewportId, const std::string& owner, bool visible, uint32_t width, uint32_t height);
    /**
     * @brief Read a retained frame and assign the manager's source/generation identity.
     * @param[in] viewportId Viewport to read.
     * @param[in] owner Owner of the viewport.
     * @return Latest frame, or std::nullopt before the source connects or while it has no frame.
     * @throws ResourceNotFound If the viewport does not exist, or it is closed or replaced during the read.
     * @throws PermissionError If the viewport belongs to another owner.
     * @throws std::invalid_argument If validateFrame() rejects the provider's frame.
     * @note Exceptions from the source's ViewportConnection::readFrame() propagate unchanged.
     */
    std::optional<ViewportFrame> readFrame(const std::string& viewportId, const std::string& owner);
    /**
     * @brief Return a connected source's optional picking capabilities under its owner's lease.
     * @param[in] viewportId Viewport to query.
     * @param[in] owner Owner of the viewport.
     * @return JSON object of capability flags, or an empty JSON object before the source connects.
     * @throws ResourceNotFound If the viewport does not exist.
     * @throws PermissionError If the viewport belongs to another owner.
     */
    Metadata pickingCapabilities(const std::string& viewportId, const std::string& owner);
    /**
     * @brief Route a pick to the source; serialize it with demand updates and close, without the registry lock.
     * @param[in] viewportId Viewport to pick in.
     * @param[in] owner Owner of the viewport.
     * @param[in] request JSON object with normalized x/y for a point or left/top/right/bottom for a region, an
     *            optional maximum_hits from 1 to 4096, and an optional capture identity.
     * @return JSON object whose hits array contains objects with a string object_id.
     * @throws std::invalid_argument If the request is malformed, mixes a point and a region, has coordinates outside
     *         [0, 1] or an empty region, asks for an operation the source does not support, names an obsolete capture
     *         generation, or the source returns an invalid result.
     * @throws ResourceNotFound If the viewport does not exist, the source is not connected yet, or the viewport is
     *         closed or replaced during the pick.
     * @throws PermissionError If the viewport belongs to another owner.
     * @note Exceptions from the source's ViewportConnection::pick() propagate unchanged.
     */
    Metadata pick(const std::string& viewportId, const std::string& owner, const Metadata& request);
    /**
     * @brief Release a subscription; closing an unknown or already closed viewport does nothing.
     * @details The source is released in the background when its last viewport closes.
     * @param[in] viewportId Viewport to close.
     * @param[in] owner Owner of the viewport.
     * @throws PermissionError If the viewport belongs to another owner.
     */
    void close(const std::string& viewportId, const std::string& owner);
    /**
     * @brief Close every subscription whose owner has not renewed it for at least idleSeconds.
     * @details Activity uses a monotonic clock. The manager also runs this every 5 seconds with a 60 second interval
     * until stop() is called.
     * @param[in] idleSeconds Inactivity interval in seconds.
     * @throws std::invalid_argument If idleSeconds is negative or not finite.
     */
    void expire(double idleSeconds = 60.0);
    /**
     * @brief Stop the manager without blocking.
     * @details Closes every viewport, unregisters every source, schedules the release of every connected source in the
     * background, and stops the inactivity timer. Later registerSource() and open() calls throw std::runtime_error.
     * The destructor calls this method. Call waitStopped() before unloading anything that callbacks use.
     */
    void stop();
    /**
     * @brief Wait up to timeout for scheduled callbacks to finish; call stop first.
     * @details After a timeout, callbacks can still run: keep everything they use loaded and call this method again.
     * @param[in] timeout Maximum time to block the calling thread.
     * @return True when the manager has stopped and no background work remains, false on timeout.
     */
    bool waitStopped(std::chrono::milliseconds timeout);

private:
    class State;
    std::shared_ptr<State> m_state;
};

/**
 * @brief Return discovery metadata without exposing the connection factory.
 * @param[in] source Source to describe.
 * @return JSON object with the source's id, label, provider, capabilities and clock (null when undeclared).
 */
ISAACSIM_VIEWPORTS_MANAGER_API Metadata describeSource(const ViewportSource& source);
}
}
}
