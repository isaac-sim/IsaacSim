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

#include <ovstage/ovstage.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace ovr::source
{
class SceneReadContext;
} // namespace ovr::source

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{
namespace adapter
{

/** @brief What a mirror update wrote into the private stage and what lite.gl must do to show it. */
struct MirrorUpdate
{
    /** @brief The private ordinal that holds the update; the last sealed ordinal when nothing was written. */
    ovstage_ordinal_t ordinal = 0;
    /** @brief Whether the update wrote or deleted anything. */
    bool written = false;
    /** @brief Whether shader or material inputs changed, which lite.gl's material refresh re-reads. */
    bool materials = false;
    /** @brief Whether values changed that lite.gl reads only when it builds its scene, so it must rebuild. */
    bool geometry = false;
    /** @brief Number of world matrices the update wrote. */
    size_t worlds = 0;
    /** @brief Number of non-transform columns the update wrote. */
    size_t columns = 0;
    /** @brief Meshes whose displayColor changed, which a material refresh of those meshes re-reads. */
    std::vector<std::string> colorPaths;
    /** @brief Set by a refresh that found a change it cannot apply in place; the scene must be mirrored whole. */
    bool rebuild = false;
    /** @brief Why a refresh asks for a rebuild. */
    std::string reason;
};

/** @brief Which mirrored prims a refresh compares besides the paths it is given. */
enum class RefreshScope
{
    ePaths, ///< Only the given paths.
    eMaterials, ///< Every shader, material and node graph.
    eLightsAndInstancers, ///< Every light, dome and point instancer, whose values a transform refresh re-reads.
};

/**
 * @brief lite.gl's private OVStage instance, kept equal to the scene the provider core reads.
 * @details The provider core validates the attached stage and hands renderers its snapshot as a
 * ovr::source::SceneReadContext; it does not copy values into a stage. lite.gl's GL renderer reads an OVStage instance,
 * so this mirror writes the context's non-transform columns into a private instance, with each prim's world matrix
 * as an absolute local transform. It keeps the values it wrote, so an update writes only what changed and reports
 * whether lite.gl can refresh in place or must rebuild its scene. Not thread safe: call it from one thread.
 */
class SceneMirror
{
public:
    /** @brief One mirrored column: its bytes, as the source dictionary interns them, and its layout. */
    struct Column
    {
        std::vector<uint8_t> bytes; ///< The value's bytes.
        DLDataType dtype{}; ///< The element type.
        ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE; ///< How OVStage interprets the bytes.
        bool isArray = false; ///< Whether the value is an array.
    };
    /** @brief Mirrored columns by prim path, then attribute name. */
    using View = std::map<std::string, std::map<std::string, Column>>;
    /** @brief A row-major 4x4 world matrix, as USD stores it. */
    using Matrix = std::array<double, 16>;
    /** @brief Where a logical path below a native instance without a world of its own takes its transform from. */
    struct Placement
    {
        std::string instance; ///< The instance root.
        std::string backing; ///< The prototype prim the logical path mirrors.
        std::string prototype; ///< The prototype root.
    };

    SceneMirror() = default;
    SceneMirror(const SceneMirror&) = delete;
    SceneMirror& operator=(const SceneMirror&) = delete;
    ~SceneMirror();

    /**
     * @brief Create the private stage.
     * @param[in] name Name of the OVStage instance.
     * @throws std::runtime_error When OVStage cannot create the instance.
     */
    void create(const char* name);

    /**
     * @brief Replace the private stage with an empty one and forget everything mirrored.
     * @details For recovery after a failed write, whose partial result the mirror cannot describe.
     * @return The previous instance, which the caller destroys with destroyInstance() once no renderer reads it.
     * @throws std::runtime_error When OVStage cannot create the instance.
     */
    ovstage_instance_t* recreate();

    /** @brief Destroy an instance recreate() returned; null is ignored. */
    static void destroyInstance(ovstage_instance_t* instance) noexcept;

    /** @brief Destroy the private stage. */
    void destroy() noexcept;

    /** @brief The private stage, or null before create(). */
    ovstage_instance_t* getStage() const
    {
        return m_stage;
    }

    /** @brief Whether a failed update left rows the mirror does not record; recreate() the stage before updating. */
    bool isUndescribed() const
    {
        return m_undescribed;
    }

    /**
     * @brief Whether lite.gl's resident scene of this mirror can take world matrices directly from the core.
     * @details False for curves and point instancers, and while the mirror is not synchronized.
     */
    bool supportsDirectTransforms() const;

    /** @brief The mirrored lights and domes. */
    std::vector<std::string> getLightPaths() const;

    /** @brief The placement of each mirrored logical path below a native instance. */
    const std::map<std::string, Placement>& getPlacements() const
    {
        return m_placements;
    }

    /** @brief The world matrix the private stage holds for @p path, or null when it holds none. */
    const Matrix* findWorld(const std::string& path) const;

    /** @brief The last private ordinal the mirror sealed; 0 before its first write. */
    ovstage_ordinal_t getOrdinal() const
    {
        return m_ordinal;
    }

    /**
     * @brief Forget the mirrored values, so the next mirrorScene() writes every value again.
     * @details Rows already in the private stage stay recorded, so that update deletes those the scene lacks.
     */
    void reset();

    /**
     * @brief Mirror the complete snapshot of @p context.
     * @details Writes changed columns and worlds at a new private ordinal, deletes columns and prims the snapshot
     * lacks, and seals that ordinal. Writes nothing when the mirror already equals the snapshot.
     * @param[in] context The core's scene inputs; must hold a complete snapshot.
     * @return What was written. rebuild is never set.
     * @throws std::runtime_error When reading the context or writing the private stage fails; the mirror then
     * describes the stage only after recreate().
     */
    MirrorUpdate mirrorScene(const ovr::source::SceneReadContext& context);

    /**
     * @brief Apply the changes of one core step in place.
     * @details Rewrites every mirrored world matrix that changed, and the non-transform columns that changed on
     * @p paths and on the prims @p scope names. A change the mirror cannot
     * apply in place, such as a new or removed prim or column, sets rebuild and writes nothing.
     * @param[in] context The core's scene inputs; must hold a complete snapshot.
     * @param[in] paths The prims the step changed, or null for none.
     * @param[in] count Number of @p paths.
     * @param[in] scope Which mirrored prims to compare besides @p paths.
     * @return What was written, or rebuild with a reason.
     * @throws std::runtime_error When writing the private stage fails; the next mirrorScene() rewrites every value.
     */
    MirrorUpdate refresh(const ovr::source::SceneReadContext& context,
                         const char* const* paths,
                         size_t count,
                         RefreshScope scope);

private:
    /** @brief How lite.gl consumes a prim's non-transform values. */
    enum class PrimKind
    {
        eOther, ///< Read only by a scene build.
        eLight, ///< Lights and domes, whose inputs a transform refresh re-reads.
        eMaterial, ///< Shaders, materials and node graphs, whose inputs a material refresh re-reads.
        eInstancer, ///< Point instancers, whose poses only a scene build reads.
        eCurves, ///< Curves, which only a scene build places.
        ePassive, ///< Cameras and render settings, which lite.gl does not read from the stage.
    };

    /** @brief Classify a prim by the usd-prim-type column of its mirrored values. */
    PrimKind _kindOf(const std::map<std::string, Column>& columns, path_dictionary_instance_t* dictionary) const;
    /** @brief Note @p kind changing @p attribute in @p update. */
    static void _classifyChange(PrimKind kind, const std::string& path, const std::string& name, MirrorUpdate* update);
    /** @brief The retained prims that hold mirrored columns. */
    static size_t _countMirroredPrims(const View& view);
    /**
     * @brief Apply a snapshot whose prims and column layouts equal the retained ones, writing only changed values.
     * @return False, having written nothing, when a prim or column appeared, disappeared or changed its layout.
     */
    bool _patchScene(const ovr::source::SceneReadContext& context,
                     path_dictionary_instance_t* dictionary,
                     path_dictionary_instance_t* mirrorDictionary,
                     MirrorUpdate* update);
    /** @brief Write @p changed columns and @p worlds at a new private ordinal and retain them; no-op when empty. */
    void _commit(View& changed,
                 const std::vector<std::pair<std::string, Matrix>>& worlds,
                 path_dictionary_instance_t* dictionary,
                 path_dictionary_instance_t* mirrorDictionary,
                 MirrorUpdate* update);
    /** @brief The next private ordinal to write. */
    ovstage_ordinal_t _nextOrdinal();
    /** @brief Advance the private stage's write floor to @p ordinal. */
    void _seal(ovstage_ordinal_t ordinal);

    std::string m_name;
    ovstage_instance_t* m_stage = nullptr;
    ovstage_ordinal_t m_ordinal = 0;
    /** @brief The source stage whose dictionary m_view interns; null when m_view describes nothing. */
    ovstage_instance_t* m_source = nullptr;
    /** @brief Whether a failed mirrorScene() left rows m_columns does not record. */
    bool m_undescribed = false;
    /** @brief Whether m_view and m_worlds equal the private stage's latest values. */
    bool m_valid = false;
    View m_view;
    std::map<std::string, Matrix> m_worlds;
    std::map<std::string, PrimKind> m_kinds;
    /** @brief The placement of each mirrored logical instance path. */
    std::map<std::string, Placement> m_placements;
    /** @brief _countMirroredPrims() of m_view. */
    size_t m_mirroredPrims = 0;
    /** @brief Column names the private stage holds for each prim it holds; kept across reset(). */
    std::map<std::string, std::set<std::string>> m_columns;
};

/**
 * @brief The world of a logical path below a native instance that has no world of its own, such as a light: its
 * backing prim's world relative to the prototype root, applied in the instance's world.
 * @param[in] backing World of the prototype prim the path mirrors.
 * @param[in] prototype World of the prototype root.
 * @param[in] instance World of the instance root.
 * @return The world, or no value when @p prototype is singular and so places nothing relative to it.
 */
std::optional<SceneMirror::Matrix> placeInstance(const SceneMirror::Matrix& backing,
                                                 const SceneMirror::Matrix& prototype,
                                                 const SceneMirror::Matrix& instance);

} // namespace adapter
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
