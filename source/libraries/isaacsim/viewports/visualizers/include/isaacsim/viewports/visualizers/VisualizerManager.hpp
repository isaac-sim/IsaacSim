// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/viewports/manager/ViewportManager.hpp>
#include <isaacsim/viewports/visualizers/Export.h>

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
namespace visualizers
{
/**
 * @brief A native or composited visualizer, independent of scene ownership.
 * @details Like any manager::ViewportConnection, a backend may also override readFrame(), pickingCapabilities() and
 * pick(); the defaults provide no image frames and support no picking operation.
 */
class ISAACSIM_VIEWPORTS_VISUALIZERS_API VisualizerBackend : public manager::ViewportConnection
{
public:
    /** @brief Publish the complete authoritative debug scene, keyed by stable object identifiers. */
    virtual void replaceScene(const manager::Metadata& objects) = 0;
};

/**
 * @brief Transactional debug scenes and authoring shared by all visualizer adapters.
 * @details Drag updates are private previews. A bound edit commits through the scene owner's generation-checked
 * writer. Backend calls other than describe() are serialized per visualizer, separately from scene-state access.
 * Deriving from enable_shared_from_this lets the Python bindings pass the manager's own shared ownership to native
 * code, so a std::weak_ptr to a manager created in Python stays valid while the Python object lives.
 */
class ISAACSIM_VIEWPORTS_VISUALIZERS_API VisualizerManager : public std::enable_shared_from_this<VisualizerManager>
{
public:
    /** @brief Callback returning the current scene generation. */
    using GenerationReader = std::function<uint64_t()>;
    /**
     * @brief Apply a bound edit and return its authoritative receipt, a JSON object with a boolean "applied".
     * @details The arguments are the bound absolute prim path, the attribute name, the edit's value, and the scene
     * generation in which the edit began. The writer must apply the value only while that generation is current.
     */
    using PropertyWriter =
        std::function<manager::Metadata(const std::string&, const std::string&, const manager::Metadata&, uint64_t)>;
    /** @brief Construct with a registry, authoring callbacks, and optional monotonic seconds clock for lease control.
     * An omitted generation reader returns zero for scenes that are never replaced.
     * @param[in] viewports Manager that receives one viewport source per visualizer.
     * @param[in] generation Callback returning the current scene generation.
     * @param[in] writeProperty Writer for bound edits; bindProperty() requires it.
     * @param[in] clock Monotonic clock in seconds; defaults to std::chrono::steady_clock.
     * @throws std::invalid_argument If @p viewports is null.
     */
    explicit VisualizerManager(std::shared_ptr<manager::ViewportManager> viewports,
                               GenerationReader generation = {},
                               PropertyWriter writeProperty = {},
                               std::function<double()> clock = {});
    ~VisualizerManager();
    VisualizerManager(const VisualizerManager&) = delete;
    VisualizerManager& operator=(const VisualizerManager&) = delete;
    /**
     * @brief Register a lazy visualizer and return its viewport source identifier.
     * @details The factory runs each time the source connects, that is, when its first viewport opens after all
     * earlier viewports closed. The new backend then receives the current scene, and later scenes as they change,
     * except one that another backend replaced from inside replaceScene() before the delivery reached it. A reopened
     * viewport can connect before the previous connection is released, so two backends can be connected for a while. A
     * factory that returns the same backend each time gets each scene delivery and close() once per connection, and
     * must stay usable after close() while another connection holds it.
     * @param[in] name Non-empty visualizer name.
     * @param[in] factory Callback that creates the backend.
     * @param[in] label Display label of the viewport source.
     * @param[in] provider Backend identifier of the viewport source.
     * @param[in] capabilities Supported optional operations of the viewport source.
     * @param[in] clock Declared clock of the viewport source.
     * @return Viewport source identifier, "visualizer:" followed by @p name.
     * @throws std::invalid_argument If @p name or @p factory is empty, the name is already registered, or
     *         manager::ViewportManager::registerSource() rejects the source.
     * @throws std::runtime_error If the viewport manager has stopped.
     */
    std::string registerVisualizer(const std::string& name,
                                   std::function<std::shared_ptr<VisualizerBackend>()> factory,
                                   const std::string& label,
                                   const std::string& provider,
                                   std::vector<std::string> capabilities = { "embedded-interaction" },
                                   std::optional<std::string> clock = std::nullopt);
    /**
     * @brief Remove a visualizer only when it has no open viewports.
     * @param[in] name Visualizer name.
     * @throws std::invalid_argument If the visualizer has open viewports.
     * @throws manager::ResourceNotFound If no visualizer named @p name is registered.
     */
    void unregisterVisualizer(const std::string& name);
    /**
     * @brief Create or replace an unbound debug object with finite JSON data.
     * @details Every connected backend has received this scene or a newer one when this method returns.
     * @param[in] name Visualizer name.
     * @param[in] objectId Non-empty object identifier.
     * @param[in] value JSON object whose numbers are finite.
     * @throws std::invalid_argument If @p objectId is empty, @p value is not a JSON object or contains a non-finite
     *         number, the object is bound to a scene property, or a commit for it is in progress.
     * @throws manager::ResourceNotFound If no visualizer named @p name is registered.
     * @note The change is kept when a backend's replaceScene() throws. The other backends still receive the scene,
     *       and the first exception propagates unchanged. When a backend changes the scene from inside
     *       replaceScene(), the backends after it receive only the newer scene, and the first exception of all the
     *       nested deliveries propagates.
     */
    void putObject(const std::string& name, const std::string& objectId, manager::Metadata value);
    /**
     * @brief Remove a debug object, its binding, and its pending edits.
     * @details Every connected backend has received this scene or a newer one when this method returns.
     * @param[in] name Visualizer name.
     * @param[in] objectId Object identifier.
     * @throws std::invalid_argument If a commit for the object is in progress.
     * @throws manager::ResourceNotFound If the visualizer or the object does not exist.
     * @note The change is kept when a backend's replaceScene() throws. The other backends still receive the scene,
     *       and the first exception propagates unchanged. When a backend changes the scene from inside
     *       replaceScene(), the backends after it receive only the newer scene, and the first exception of all the
     *       nested deliveries propagates.
     */
    void removeObject(const std::string& name, const std::string& objectId);
    /**
     * @brief Bind an existing object's value to a scene property in the current generation.
     * @param[in] name Visualizer name.
     * @param[in] objectId Object identifier.
     * @param[in] path Absolute prim path.
     * @param[in] attribute Non-empty attribute name.
     * @throws std::invalid_argument If the manager has no property writer, @p path is not absolute, @p attribute is
     *         empty, or a commit for the object is in progress.
     * @throws manager::ResourceNotFound If the visualizer or the object does not exist.
     */
    void bindProperty(const std::string& name,
                      const std::string& objectId,
                      const std::string& path,
                      const std::string& attribute);
    /**
     * @brief Read authoritative debug objects and scene identity.
     * @param[in] name Visualizer name.
     * @return JSON object with the name, revision, generation and objects.
     * @throws manager::ResourceNotFound If no visualizer named @p name is registered.
     */
    manager::Metadata snapshot(const std::string& name) const;
    /**
     * @brief Begin an owner-scoped edit with a bounded inactivity lease.
     * @details An edit expires after 60 seconds on the manager's clock without an update. Expired edits are discarded
     * first.
     * @param[in] name Visualizer name.
     * @param[in] objectId Object to edit.
     * @param[in] owner Non-empty session identifier.
     * @return Edit identifier.
     * @throws std::invalid_argument If @p owner is empty, the visualizer already has 128 live edits or the owner has
     *         16, or the object is bound in an older scene generation.
     * @throws manager::ResourceNotFound If the visualizer or the object does not exist.
     */
    std::string beginEdit(const std::string& name, const std::string& objectId, const std::string& owner);
    /**
     * @brief Replace a private preview without writing to the scene, and renew the edit's lease.
     * @param[in] name Visualizer name.
     * @param[in] editId Edit identifier.
     * @param[in] value Preview value whose numbers are finite.
     * @param[in] owner Owner of the edit.
     * @throws std::invalid_argument If @p value contains a non-finite number, or the edit expired or its scene
     *         generation or object changed. An expired edit is discarded; a changed one stays until it expires or is
     *         canceled.
     * @throws manager::PermissionError If the edit belongs to another owner.
     * @throws manager::ResourceNotFound If the visualizer or the edit does not exist.
     */
    void updateEdit(const std::string& name, const std::string& editId, manager::Metadata value, const std::string& owner);
    /**
     * @brief Cancel a preview; canceling an unknown, expired or removed edit does nothing.
     * @param[in] name Visualizer name.
     * @param[in] editId Edit identifier.
     * @param[in] owner Owner of the edit.
     * @throws manager::PermissionError If the edit belongs to another owner.
     * @throws manager::ResourceNotFound If no visualizer named @p name is registered.
     */
    void cancelEdit(const std::string& name, const std::string& editId, const std::string& owner);
    /**
     * @brief Consume and commit an edit once, preserving the authoritative writer receipt.
     * @details A bound object is written through the property writer; an unbound object is updated directly. When the
     * receipt reports applied, the object's value is updated and every connected backend receives that scene or a newer
     * one. A backend failure is reported in the receipt's presentation_error entry instead of being thrown.
     * @param[in] name Visualizer name.
     * @param[in] editId Edit identifier.
     * @param[in] owner Owner of the edit.
     * @return Writer receipt, or {"applied": true, "target": "debug"} for an unbound object.
     * @throws std::invalid_argument If the edit expired, its scene generation or object changed, or a commit for the
     *         object is in progress. An expired edit is discarded; otherwise the edit stays until it expires or is
     *         canceled.
     * @throws manager::PermissionError If the edit belongs to another owner.
     * @throws manager::ResourceNotFound If the visualizer or the edit does not exist.
     * @note Exceptions from the property writer propagate unchanged, and the edit is consumed.
     */
    manager::Metadata commitEdit(const std::string& name, const std::string& editId, const std::string& owner);
    /**
     * @brief Read only the requesting owner's live previews.
     * @param[in] name Visualizer name.
     * @param[in] owner Owner whose edits to read.
     * @return JSON object mapping each live edit identifier to its object_id and value.
     * @throws manager::ResourceNotFound If no visualizer named @p name is registered.
     */
    manager::Metadata previews(const std::string& name, const std::string& owner) const;

private:
    class State;
    std::unique_ptr<State> m_state;
};
}
}
}
