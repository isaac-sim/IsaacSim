// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "isaacsim/viewports/visualizers/VisualizerManager.hpp"

#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/ViewportManager.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace visualizers
{
namespace
{
using Metadata = manager::Metadata;
using Clock = std::chrono::steady_clock;
constexpr double g_kEditLifetime = 60.0;
constexpr size_t g_kMaxEdits = 128;
constexpr size_t g_kMaxEditsPerOwner = 16;
std::string quote(const std::string& value)
{
    return "'" + value + "'";
}
manager::ResourceNotFound notFound(const char* kind, const std::string& key, const std::string& visualizer = {})
{
    auto message = std::string("Unknown ") + kind + " " + quote(key);
    if (!visualizer.empty())
    {
        message += " in visualizer " + quote(visualizer);
    }
    return manager::ResourceNotFound(message);
}
void validateValue(const Metadata& value)
{
    if (value.is_number_float() && !std::isfinite(value.get<double>()))
    {
        throw std::invalid_argument("Visualizer values must be finite JSON data");
    }
    if (value.is_structured())
    {
        for (const auto& item : value)
        {
            validateValue(item);
        }
    }
}
struct Binding
{
    std::string path;
    std::string attribute;
    uint64_t generation;
};
struct Edit
{
    std::string owner;
    std::string objectId;
    Metadata value;
    uint64_t generation;
    uint64_t revision;
    double lastSeen = 0;
};
struct Scene
{
    std::string name;
    std::function<std::shared_ptr<VisualizerBackend>()> factory;
    Metadata objects = Metadata::object();
    std::map<std::string, Binding> bindings;
    std::map<std::string, Edit> edits;
    // A viewport manager can connect a source again before the previous connection is released, so several backends
    // can be connected at once; each receives every scene until its connection closes, except a scene that a backend
    // replaced from inside replaceScene() before the delivery reached it. There is one entry per connection, even
    // when the factory returns the same backend for several connections.
    std::vector<std::shared_ptr<VisualizerBackend>> backends;
    // Counts deliveries to every backend. deliveryLock serializes deliveries, so one that starts while another runs was
    // started by a backend from inside replaceScene() on the delivering thread, and sends the newer scene to them all.
    uint64_t deliveries = 0;
    // Guarded by deliveryLock, not lock. While a delivery to every backend runs, points to its first error, which the
    // deliveries nested in it fill as well, so a backend that swallows a nested error cannot hide it.
    std::exception_ptr* firstError = nullptr;
    uint64_t revision = 0;
    // Exactly the current objects have a version: publish() creates it when an object is put, and removeObject() erases
    // it together with the object's edits, so an existing object and the object of every edit have one.
    std::map<std::string, uint64_t> versions;
    std::set<std::string> committing;
    std::recursive_mutex lock;
    std::recursive_mutex deliveryLock;
};
Metadata& findObject(Scene& scene, const std::string& id)
{
    const auto found = scene.objects.find(id);
    if (found == scene.objects.end())
    {
        throw notFound("object", id, scene.name);
    }
    return *found;
}
// Deliver the current scene to @p only, or to every connected backend. Every backend receives the scene even when
// another one throws; the first exception is rethrown afterwards. When a backend changes the scene from inside
// replaceScene(), the nested delivery sends the newer scene to every backend, and this one stops so it cannot send the
// older scene after it. The outermost delivery to every backend rethrows the first error of all of them.
void notify(const std::shared_ptr<Scene>& scene, const std::shared_ptr<VisualizerBackend>& only = nullptr)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.visualizers");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "VisualizerManager.deliverScene");

    std::lock_guard<std::recursive_mutex> deliveryGuard(scene->deliveryLock);
    std::vector<std::shared_ptr<VisualizerBackend>> backends;
    Metadata objects;
    uint64_t delivery = 0;
    {
        std::lock_guard<std::recursive_mutex> guard(scene->lock);
        backends = only ? std::vector{ only } : scene->backends;
        objects = scene->objects;
        delivery = only ? scene->deliveries : ++scene->deliveries;
    }
    std::exception_ptr error;
    const bool outermost = !only && !scene->firstError;
    if (outermost)
    {
        scene->firstError = &error;
    }
    // Clear the pointer to `error` before it goes out of scope, however this delivery ends.
    const std::unique_ptr<Scene, void (*)(Scene*)> clearFirstError(
        outermost ? scene.get() : nullptr, [](Scene* owner) { owner->firstError = nullptr; });
    for (const auto& backend : backends)
    {
        try
        {
            backend->replaceScene(objects);
        }
        catch (...)
        {
            if (!error)
            {
                error = std::current_exception();
            }
            if (!only && !*scene->firstError)
            {
                *scene->firstError = std::current_exception();
            }
        }
        std::lock_guard<std::recursive_mutex> guard(scene->lock);
        if (scene->deliveries != delivery)
        {
            break;
        }
    }
    if (error)
    {
        std::rethrow_exception(error);
    }
}
// Remove one connection's entry; a factory that returns the same backend for several connections has one entry each.
void detach(Scene& scene, const std::shared_ptr<VisualizerBackend>& backend)
{
    std::lock_guard<std::recursive_mutex> guard(scene.lock);
    if (const auto found = std::find(scene.backends.begin(), scene.backends.end(), backend);
        found != scene.backends.end())
    {
        scene.backends.erase(found);
    }
}
void publish(Scene& scene, Metadata objects, const std::string& id)
{
    scene.objects = std::move(objects);
    ++scene.revision;
    ++scene.versions[id];
}
void checkCommitting(const Scene& scene, const std::string& id)
{
    if (scene.committing.count(id))
    {
        throw std::invalid_argument("Object " + quote(id) + " has a commit in progress");
    }
}
class Connection final : public manager::ViewportConnection
{
public:
    Connection(std::shared_ptr<Scene> scene, std::shared_ptr<VisualizerBackend> backend)
        : m_scene(std::move(scene)), m_backend(std::move(backend))
    {
    }
    Metadata describe() const override
    {
        return m_backend->describe();
    }
    void setDemand(bool visible, uint32_t width, uint32_t height) override
    {
        std::lock_guard<std::recursive_mutex> guard(m_scene->deliveryLock);
        m_backend->setDemand(visible, width, height);
    }
    std::optional<manager::ViewportFrame> readFrame() override
    {
        std::lock_guard<std::recursive_mutex> guard(m_scene->deliveryLock);
        return m_backend->readFrame();
    }
    Metadata pickingCapabilities() const override
    {
        std::lock_guard<std::recursive_mutex> guard(m_scene->deliveryLock);
        return m_backend->pickingCapabilities();
    }
    Metadata pick(const Metadata& request) override
    {
        std::lock_guard<std::recursive_mutex> guard(m_scene->deliveryLock);
        return m_backend->pick(request);
    }
    void close() override
    {
        std::lock_guard<std::recursive_mutex> deliveryGuard(m_scene->deliveryLock);
        detach(*m_scene, m_backend);
        m_backend->close();
    }

private:
    std::shared_ptr<Scene> m_scene;
    std::shared_ptr<VisualizerBackend> m_backend;
};
}

class VisualizerManager::State
{
public:
    std::shared_ptr<manager::ViewportManager> viewports;
    GenerationReader generation;
    PropertyWriter writeProperty;
    std::function<double()> clock;
    mutable std::recursive_mutex lock;
    std::map<std::string, std::shared_ptr<Scene>> scenes;
    std::shared_ptr<Scene> getScene(const std::string& name) const
    {
        std::lock_guard<std::recursive_mutex> guard(lock);
        const auto found = scenes.find(name);
        if (found == scenes.end())
        {
            throw notFound("visualizer", name);
        }
        return found->second;
    }
    Edit& getEdit(Scene& scene, const std::string& id, const std::string& owner)
    {
        const auto found = scene.edits.find(id);
        if (found == scene.edits.end())
        {
            throw notFound("edit", id, scene.name);
        }
        auto& edit = found->second;
        if (edit.owner != owner)
        {
            throw manager::PermissionError("Edit " + quote(id) + " belongs to another owner");
        }
        if (clock() - edit.lastSeen >= g_kEditLifetime)
        {
            scene.edits.erase(id);
            throw std::invalid_argument("Edit " + quote(id) + " expired after " +
                                        std::to_string(static_cast<int>(g_kEditLifetime)) +
                                        " seconds without an update; start a new edit");
        }
        if (edit.generation != generation() || edit.revision != scene.versions.at(edit.objectId))
        {
            throw std::invalid_argument("The scene or object " + quote(edit.objectId) + " changed during edit " +
                                        quote(id) + "; start a new edit");
        }
        edit.lastSeen = clock();
        return edit;
    }
};
VisualizerManager::VisualizerManager(std::shared_ptr<manager::ViewportManager> viewports,
                                     GenerationReader generation,
                                     PropertyWriter writer,
                                     std::function<double()> clock)
    : m_state(std::make_unique<State>())
{
    if (!viewports)
    {
        throw std::invalid_argument("A visualizer manager requires viewports");
    }
    m_state->clock = clock ? std::move(clock) :
                             [] { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); };
    m_state->viewports = std::move(viewports);
    m_state->generation = generation ? std::move(generation) : [] { return uint64_t{ 0 }; };
    m_state->writeProperty = std::move(writer);
}
VisualizerManager::~VisualizerManager() = default;
std::string VisualizerManager::registerVisualizer(const std::string& name,
                                                  std::function<std::shared_ptr<VisualizerBackend>()> factory,
                                                  const std::string& label,
                                                  const std::string& provider,
                                                  std::vector<std::string> capabilities,
                                                  std::optional<std::string> clock)
{
    if (name.empty() || !factory)
    {
        throw std::invalid_argument("A visualizer requires a name and backend factory");
    }
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (m_state->scenes.count(name))
    {
        throw std::invalid_argument("Visualizer " + quote(name) + " is already registered");
    }
    auto scene = std::make_shared<Scene>();
    scene->name = name;
    scene->factory = std::move(factory);
    std::string id = "visualizer:" + name;
    m_state->viewports->registerSource({ id, label, provider,
                                         [scene]
                                         {
                                             std::lock_guard<std::recursive_mutex> deliveryGuard(scene->deliveryLock);
                                             auto backend = scene->factory();
                                             if (!backend)
                                             {
                                                 throw std::invalid_argument("The factory of visualizer " +
                                                                             quote(scene->name) + " returned no backend");
                                             }
                                             {
                                                 std::lock_guard<std::recursive_mutex> guard(scene->lock);
                                                 scene->backends.push_back(backend);
                                             }
                                             try
                                             {
                                                 notify(scene, backend);
                                             }
                                             catch (...)
                                             {
                                                 detach(*scene, backend);
                                                 backend->close();
                                                 throw;
                                             }
                                             return std::make_shared<Connection>(scene, backend);
                                         },
                                         std::move(capabilities), std::move(clock) });
    m_state->scenes.emplace(name, std::move(scene));
    return id;
}
void VisualizerManager::unregisterVisualizer(const std::string& name)
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    m_state->getScene(name);
    m_state->viewports->unregisterSource("visualizer:" + name);
    m_state->scenes.erase(name);
}
void VisualizerManager::putObject(const std::string& name, const std::string& id, Metadata value)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.visualizers");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "VisualizerManager.putObject");

    if (id.empty())
    {
        throw std::invalid_argument("A debug object requires a non-empty id");
    }
    if (!value.is_object())
    {
        throw std::invalid_argument("Debug object " + quote(id) + " must be a JSON object, got " +
                                    std::string(value.type_name()));
    }
    validateValue(value);
    auto scene = m_state->getScene(name);
    {
        std::lock_guard<std::recursive_mutex> guard(scene->lock);
        checkCommitting(*scene, id);
        if (scene->bindings.count(id))
        {
            throw std::invalid_argument("Object " + quote(id) + " is bound to a scene property; change it with an edit");
        }
        auto objects = scene->objects;
        objects[id] = std::move(value);
        publish(*scene, std::move(objects), id);
    }
    notify(scene);
}
void VisualizerManager::removeObject(const std::string& name, const std::string& id)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.visualizers");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "VisualizerManager.removeObject");

    auto scene = m_state->getScene(name);
    {
        std::lock_guard<std::recursive_mutex> guard(scene->lock);
        findObject(*scene, id);
        checkCommitting(*scene, id);
        auto objects = scene->objects;
        objects.erase(id);
        scene->objects = std::move(objects);
        ++scene->revision;
        // Removal is refused while a commit of the object runs, and erases every edit of it, so nothing still holds
        // this version; a later object with the same id starts a new one.
        scene->versions.erase(id);
        scene->bindings.erase(id);
        for (auto item = scene->edits.begin(); item != scene->edits.end();)
        {
            item = item->second.objectId == id ? scene->edits.erase(item) : std::next(item);
        }
    }
    notify(scene);
}
void VisualizerManager::bindProperty(const std::string& name,
                                     const std::string& id,
                                     const std::string& path,
                                     const std::string& attribute)
{
    if (!m_state->writeProperty)
    {
        throw std::invalid_argument("This visualizer manager has no scene writer");
    }
    if (path.empty() || path.front() != '/' || attribute.empty())
    {
        throw std::invalid_argument("A binding requires an absolute prim path and a non-empty attribute, got path " +
                                    quote(path) + " and attribute " + quote(attribute));
    }
    auto scene = m_state->getScene(name);
    std::lock_guard<std::recursive_mutex> guard(scene->lock);
    findObject(*scene, id);
    checkCommitting(*scene, id);
    scene->bindings.insert_or_assign(id, Binding{ path, attribute, m_state->generation() });
    ++scene->revision;
    ++scene->versions[id];
}
Metadata VisualizerManager::snapshot(const std::string& name) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.visualizers");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "VisualizerManager.snapshot");

    auto scene = m_state->getScene(name);
    std::lock_guard<std::recursive_mutex> guard(scene->lock);
    return { { "name", name },
             { "revision", scene->revision },
             { "generation", m_state->generation() },
             { "objects", scene->objects } };
}
std::string VisualizerManager::beginEdit(const std::string& name, const std::string& id, const std::string& owner)
{
    if (owner.empty())
    {
        throw std::invalid_argument("An edit requires an owner");
    }
    auto scene = m_state->getScene(name);
    std::lock_guard<std::recursive_mutex> guard(scene->lock);
    size_t owned = 0;
    for (auto item = scene->edits.begin(); item != scene->edits.end();)
    {
        if (m_state->clock() - item->second.lastSeen >= g_kEditLifetime)
        {
            item = scene->edits.erase(item);
        }
        else
        {
            owned += item->second.owner == owner;
            ++item;
        }
    }
    if (scene->edits.size() >= g_kMaxEdits || owned >= g_kMaxEditsPerOwner)
    {
        throw std::invalid_argument("Too many pending edits in visualizer " + quote(name) +
                                    ": a visualizer holds at most " + std::to_string(g_kMaxEdits) +
                                    " and an owner at most " + std::to_string(g_kMaxEditsPerOwner));
    }
    auto value = findObject(*scene, id).value("value", Metadata(nullptr));
    auto binding = scene->bindings.find(id);
    auto generation = m_state->generation();
    if (binding != scene->bindings.end() && binding->second.generation != generation)
    {
        throw std::invalid_argument("Object " + quote(id) + " was bound in scene generation " +
                                    std::to_string(binding->second.generation) + ", and the scene is now at generation " +
                                    std::to_string(generation) + "; rebind it before editing");
    }
    static std::atomic<uint64_t> s_editSequence{ 0 };
    auto editId = std::to_string(Clock::now().time_since_epoch().count()) + "-" + std::to_string(++s_editSequence);
    scene->edits.emplace(
        editId, Edit{ owner, id, std::move(value), generation, scene->versions.at(id), m_state->clock() });
    return editId;
}
void VisualizerManager::updateEdit(const std::string& name, const std::string& id, Metadata value, const std::string& owner)
{
    validateValue(value);
    auto scene = m_state->getScene(name);
    std::lock_guard<std::recursive_mutex> guard(scene->lock);
    m_state->getEdit(*scene, id, owner).value = std::move(value);
}
void VisualizerManager::cancelEdit(const std::string& name, const std::string& id, const std::string& owner)
{
    auto scene = m_state->getScene(name);
    std::lock_guard<std::recursive_mutex> guard(scene->lock);
    auto item = scene->edits.find(id);
    if (item == scene->edits.end())
    {
        return;
    }
    if (item->second.owner != owner)
    {
        throw manager::PermissionError("Edit " + quote(id) + " belongs to another owner");
    }
    scene->edits.erase(item);
}
Metadata VisualizerManager::commitEdit(const std::string& name, const std::string& id, const std::string& owner)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.visualizers");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "VisualizerManager.commitEdit");

    auto scene = m_state->getScene(name);
    Edit edit;
    std::optional<Binding> binding;
    {
        std::lock_guard<std::recursive_mutex> guard(scene->lock);
        edit = m_state->getEdit(*scene, id, owner);
        checkCommitting(*scene, edit.objectId);
        auto found = scene->bindings.find(edit.objectId);
        if (found != scene->bindings.end())
        {
            binding = found->second;
        }
        scene->committing.insert(edit.objectId);
        scene->edits.erase(id);
    }
    Metadata receipt = { { "applied", true }, { "target", "debug" } };
    try
    {
        if (binding)
        {
            receipt = m_state->writeProperty(binding->path, binding->attribute, edit.value, edit.generation);
        }
        std::lock_guard<std::recursive_mutex> guard(scene->lock);
        if (receipt.value("applied", false))
        {
            auto objects = scene->objects;
            // The committing mark keeps the object from being removed while the writer runs.
            objects[edit.objectId]["value"] = edit.value;
            publish(*scene, std::move(objects), edit.objectId);
        }
        scene->committing.erase(edit.objectId);
    }
    catch (...)
    {
        std::lock_guard<std::recursive_mutex> guard(scene->lock);
        scene->committing.erase(edit.objectId);
        throw;
    }
    if (receipt.value("applied", false))
    {
        try
        {
            notify(scene);
        }
        catch (const std::exception& error)
        {
            receipt["presentation_error"] = error.what();
        }
    }
    return receipt;
}
Metadata VisualizerManager::previews(const std::string& name, const std::string& owner) const
{
    auto scene = m_state->getScene(name);
    std::lock_guard<std::recursive_mutex> guard(scene->lock);
    Metadata result = Metadata::object();
    for (const auto& item : scene->edits)
    {
        const auto& edit = item.second;
        if (edit.owner == owner && m_state->clock() - edit.lastSeen < g_kEditLifetime)
        {
            result[item.first] = { { "object_id", edit.objectId }, { "value", edit.value } };
        }
    }
    return result;
}

}
}
}
