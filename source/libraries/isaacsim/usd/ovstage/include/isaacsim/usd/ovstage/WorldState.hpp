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
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/usd/ovstage/Export.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

struct ovstage_instance_t;

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

/// @cond INTERNAL
namespace details
{
/** @brief Test seam of WorldState::readCurrentColumns(), defined only by the library's tests. */
struct CurrentColumnsAccess;
} // namespace details
/// @endcond

/**
 * @brief The rows of one attribute in a WorldState::readAttributes() result.
 */
struct AttributeRows
{
    /** @brief Attribute name. */
    std::string attribute;
    /** @brief Prims that hold the attribute, in the order the read selected them; each prim appears once. */
    std::vector<std::string> paths;
    /** @brief One value row per path, naming its declared type as WorldState::read() does. */
    common::interfaces::Values values{ common::interfaces::Values::StringList{} };
    /** @brief Publication ordinal of each row: the ordinal the native read reports for the attribute's column, at or
     * after the row's own publication; read() reports each prim's own. */
    std::vector<uint64_t> publicationOrdinals;
    /** @brief For a change read, prims whose attribute was removed in the change range and holds no value now. */
    std::vector<std::string> removedFrom;
};

/**
 * @brief The rows of one attribute in a WorldState::readAttributeArrays() result: one array per prim, each with its
 * own shape.
 */
struct AttributeArrays
{
    /** @brief Attribute name. */
    std::string attribute;
    /** @brief Prims that hold the attribute, in the order the read selected them; each prim appears once. */
    std::vector<std::string> paths;
    /** @brief One owned CPU array per path, in its stored element type, with the row's own shape; a scalar is `[1]`. */
    std::vector<common::array::Array> rows;
    /** @brief The declared type that every row shares, as WorldState::read() names it, or no value. */
    std::optional<std::string> typeName;
    /** @brief Publication ordinal of each row: the ordinal the native read reports for the attribute's column, at or
     * after the row's own publication; read() reports each prim's own. */
    std::vector<uint64_t> publicationOrdinals;
};

/**
 * @brief The rows of one attribute in a WorldState::readCurrentColumns() result: one row per prim, as reads of each
 * prim alone give them. On OVStage, a read that selects prims storing the attribute together with prims that show an
 * unauthored schema fallback of another type can return the fallback's bytes read as the stored type, or read that prim
 * as if it had no value. Read such prims separately.
 */
struct CurrentColumn
{
    /** @brief Attribute name. */
    std::string attribute;
    /**
     * @brief One row per path, in the order of the paths: an owned CPU array in its stored element type, of shape
     * `(components,)` for a fixed value and `(length, components)` for an array, as a stage read of the prim alone lays
     * it out (getPrimAttributeValues()), or no value for a prim without a value. On OVStage, a read that selects prims
     * storing the attribute together with prims that show an unauthored schema fallback of another type can return the
     * fallback's bytes read as the stored type, or read that prim as if it had no value. Read such prims separately.
     */
    std::vector<std::optional<common::array::Array>> rows;
    /**
     * @brief For each path, the USD type name of its row's stored layout, as getPrimAttributeTypeName() gives it for
     * the prim, such as `float3[]`; empty for a layout without a USD name and for a prim without a value. On OVStage, a
     * read that selects prims storing the attribute together with prims that show an unauthored schema fallback of
     * another type can return the fallback's bytes read as the stored type, or read that prim as if it had no value.
     * Read such prims separately.
     */
    std::vector<std::string> typeNames;
};

/**
 * @brief Types and applied API schemas of the prims of a WorldState::readCurrentColumns() result, as the stage
 * functions give them for each prim alone.
 */
struct PrimStructure
{
    /** @brief For each path, its prim type as getTypeName() gives it; empty for a typeless prim. */
    std::vector<std::string> types;
    /** @brief For each path, its applied API schemas as getAppliedSchemas() gives them, in that order. */
    std::vector<std::vector<std::string>> applied;
};

/** @brief A WorldState::readCurrentColumns() result. */
struct CurrentTable
{
    /** @brief One column per attribute, in the order of the attributes. */
    std::vector<CurrentColumn> columns;
    /**
     * @brief The prims' types and applied schemas, read only when the caller asks for them and a column has a prim
     * without a value; no value otherwise, and when the read cannot tell them as the stage functions would give them.
     */
    std::optional<PrimStructure> structure;
};

/**
 * @brief Which writers wrote the ordinals a seal covers, besides the WorldState objects of the stage, whose writes
 * WorldState::read() tracks itself to report publication ordinals.
 */
enum class SealedWrites
{
    /**
     * @brief Any writer may have written any ordinal since the previous seal, and may have updated population, so the
     * seal bounds every value written before it.
     */
    eUnknown,
    /**
     * @brief Only WorldState objects of the stage wrote, and writers recorded with WorldState::recordForeignWrites().
     * The caller guarantees it: a write this seal covers that neither records may make read() report a publication
     * ordinal earlier than the write.
     */
    eWorldStateOnly,
};

/**
 * @brief One attribute's values for a set of prims, as WorldState::write() takes them.
 */
struct AttributeWrite
{
    /** @brief Prims to write; a prim appears once. */
    std::vector<std::string> paths;
    /** @brief Attribute name. */
    std::string attribute;
    /** @brief Values, one row per path. */
    common::interfaces::Values values{ common::interfaces::Values::StringList{} };
};

/**
 * @class WorldState
 * @brief Ordinal-addressed attribute values of a borrowed OVStage stage, for simulation hosts.
 * @details Each value is stored at a native ordinal. A value becomes readable once the write floor, the ordinal
 * through which values are sealed, covers it. The runtime keeps only the latest value of each attribute, so a read
 * at an ordinal older than a retained later value fails with StatusCode::eOutOfRange instead of returning a newer
 * value. Multi-array values additionally retain the latest sealed sample alongside pending writes.
 * Values are numeric arrays, multi-array values, or text: strings, tokens, prim paths, and assets, which read and write
 * as a list of strings, or a list of string lists for arrays. A string value reads as a scalar unless this object wrote
 * it as an array, since native storage does not record the difference; assets read as their authored path and must be
 * written as absolute paths or URIs. A string name that Isaac's schemas declare, which population stores as dictionary
 * ids, reads as text named `string` or `string_array`, and tables refuse it as they refuse tokens; writes still take
 * its ids. Other populated strings read as `uint64` ids without a type name.
 *
 * The read-only attribute s_kChildrenAttribute returns the direct child paths of each prim as one list of strings
 * per prim. The hierarchy is not versioned by ordinal, so it always reflects the latest stage structure.
 *
 * The caller owns the stage, keeps it open for the lifetime of this object, and serializes calls that write or
 * advance the floor with each other and with structural edits of the stage. beginExclusiveUse() blocks further
 * authoring while a simulation runs. WorldState reads and writes of the same stage on other threads wait for each
 * other. Native reads of the stage by anything else, such as stage functions or renderers, must not overlap
 * WorldState writes: OVStage rejects a write that overlaps an outstanding read, and fails a read that overlaps an
 * outstanding write.
 *
 * Writes stay invisible until the floor passes their ordinal; a failed publishExclusive() cancels the arrays this
 * object wrote at its ordinal.
 *
 * The prim `/_IsaacSimStageInputs` and the attribute `_isaacsim:stageInputWatermarks` are reserved for the stage input
 * record that recordStageInputs() writes: write(), writeAttributes(), checkWrite(), clone() and removePrims() refuse
 * them, and so do this library's stage authoring functions. Attribute names that start with `isaacsim:input:` are
 * reserved for simulation input: write(), writeAttributes() and checkWrite() refuse them too; reads do not.
 */
class ISAACSIM_USD_OVSTAGE_API WorldState
{
public:
    /**
     * @brief Get the names of the attributes of a native stage that hold runtime multi-array values.
     * @param[in] stage Native instance of a stage opened by this library.
     * @return An immutable set of attribute names; empty if @p stage is not an open stage of this library.
     */
    static std::shared_ptr<const std::set<std::string, std::less<>>> arrayAttributes(const ovstage_instance_t* stage);

    /**
     * @brief Get the storage identity shared by aliases of an attribute.
     * @param[in] attribute Attribute name.
     * @return A view of the canonical name, or @p attribute if it has no alias.
     */
    static std::string_view getStoredAttributeName(std::string_view attribute) noexcept;

    /** @brief Maximum retained pending publications per attribute. */
    static constexpr size_t s_kPublicationLimit = 4;
    /**
     * @brief Checks that write() would accept a request for explicit paths, without storing anything.
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, one row per path.
     * @return Success, or the failure write() would report for these arguments at an ordinal above the floor.
     */
    common::interfaces::Result<void> checkWrite(const common::interfaces::Paths& paths,
                                                std::string_view attribute,
                                                const common::interfaces::Values& values) const
    {
        return checkWrite(common::interfaces::Query(paths), attribute, values);
    }
    /**
     * @brief Writes one attribute for explicit paths; see the Query overload of write().
     * @param[in] paths Prims to write; a path may appear once.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, one row per path.
     * @param[in] ordinal Ordinal to store the values at.
     * @return Success, or the failure that the Query overload of write() reports.
     */
    common::interfaces::Result<void> write(const common::interfaces::Paths& paths,
                                           std::string_view attribute,
                                           const common::interfaces::Values& values,
                                           uint64_t ordinal)
    {
        return write(common::interfaces::Query(paths), attribute, values, ordinal);
    }

    /**
     * @brief Reads one attribute for explicit paths, in their order; see the Query overload of read().
     * @param[in] paths Prims to read.
     * @param[in] attribute Attribute name.
     * @param[in] ordinal Ordinal to read at; must not exceed the write floor.
     * @return The values, or the failure that the Query overload of read() reports.
     */
    common::interfaces::Result<common::interfaces::Values> read(const common::interfaces::Paths& paths,
                                                                std::string_view attribute,
                                                                uint64_t ordinal) const
    {
        return read(common::interfaces::Query(paths), attribute, ordinal);
    }

    /**
     * @brief Read-only attribute holding the direct child paths of each prim.
     */
    static constexpr std::string_view s_kChildrenAttribute = "usd-children";

    /**
     * @brief Creates world-state access for an open stage.
     *
     * @param[in] stageId Identifier of a stage returned by createStage(), openStage() or importStageFromString().
     *
     * @return The world state, or StatusCode::eInvalidArgument if the stage is not open.
     */
    static common::interfaces::Result<std::unique_ptr<WorldState>> create(int64_t stageId);

    /**
     * @brief Read the local-matrix edits recorded for every ordinal in (after, through].
     * @details The returned matrices are the newest authored values in the interval. Later producers and hierarchy
     * dependencies are not reflected.
     * @param[in] stage Native instance of a stage opened by this library.
     * @param[in] after Exclusive start of the interval.
     * @param[in] through Inclusive end of the interval.
     * @return Local matrices by prim path, or no value if @p stage is not an open stage of this library,
     * @p through is not above @p after, the interval spans more than 64 ordinals, or any ordinal in it has no record
     * (unknown, expired, or not a transform-only publication).
     */
    static std::optional<std::map<std::string, std::array<double, 16>>> readAuthoredTransforms(
        const ovstage_instance_t* stage, uint64_t after, uint64_t through);

    /**
     * @brief Destroys the world-state access; the stage stays open.
     */
    ~WorldState();

    WorldState(const WorldState&) = delete;
    WorldState& operator=(const WorldState&) = delete;

    /**
     * @brief Gets the borrowed stage identifier.
     *
     * @return The stage identifier passed to create().
     */
    int64_t getStageId() const noexcept;
    /**
     * @brief Checks whether any of the given prims holds retained multi-array values of an attribute.
     * @param[in] paths Prims to check.
     * @param[in] attribute Attribute name.
     * @return True if a retained multi-array history exists for @p attribute on at least one of @p paths.
     */
    bool hasArrayValues(const std::vector<std::string>& paths, std::string_view attribute) const;

    /**
     * @brief Reads one attribute, one value per path, as of an ordinal.
     * @details Values follow the path order, including repeated paths. A path without a value fails the whole read
     * as absent, with StatusCode::eInvalidArgument and the absence detail (common::interfaces::details::isAbsent), and
     * an invalid path with StatusCode::eInvalidArgument. The values name their declared type (Values::getTypeName())
     * when every row shares one that native storage identifies. The string names Isaac's schemas declare read as text
     * named `string` (`string_array` for arrays); other populated USD strings share the `uint64` layout of dictionary
     * ids, so they and `uint64` values have no name. Path
     * expressions are named `string` (`string_array` for arrays) and relationship target lists `string_array`. An
     * `extent` that population stores as six doubles, the type the rendering domain pins it in, reads as the
     * `float3[]` USD declares: float32 of shape (paths, 2, 3), named `float3_array`.
     *
     * A selection rather than a list of paths selects the prims that have a type; a selection by type, HAS or no
     * predicate never lists the root. A stage populated from USD and definePrim() give a typeless prim an empty type,
     * stored as the reserved type name `__ovstage_population_untyped__`, so such prims are selected too, and read
     * `usd-prim-type` as an empty string. A type of that reserved name reads as no type, and selecting by it matches
     * typeless prims. A list of paths reads `usd-path` of the root at any ordinal. A `contains`
     * predicate on `usd-schemas` also selects prims without a type that hold the schema, among both the registered and
     * the imported unregistered schemas; reading `usd-prim-type` through such a selection fails as absent for them. HAS
     * and applied-schema predicates select prims by their current membership, also at an earlier ordinal, so such a
     * selection can include prims that gained the attribute or schema later and miss prims that lost it, were removed
     * or were retyped since. List the paths for the exact prims at that ordinal.
     *
     * @param[in] paths Prims to read.
     * @param[in] attribute Attribute name.
     * @param[in] ordinal Ordinal to read at; must not exceed the write floor.
     * @param[out] publicationOrdinals Optional. When not null, it is replaced with one ordinal per returned path: the
     * newest ordinal, at or below @p ordinal, at which that prim's own value of the attribute was published, not the
     * newest write of the attribute on any prim. The WorldState objects of a stage record their writes, so a value they
     * wrote under seals that name only WorldState writers (SealedWrites::eWorldStateOnly) reports its exact ordinal
     * however old it is. Writers outside WorldState keep no such record: their writes recorded with
     * recordForeignWrites(), seals that may cover any writer (SealedWrites::eUnknown) and native floor advances by
     * other writers count as writes of any value at the ordinals they cover. Their writes are found with native
     * change-range reads while the stage still retains which prims changed (ovstage_get_oldest_preserved_ordinal()).
     * Only where such a write may lie before that history, after the value's recorded write, is the value's ordinal
     * unknown: it then reports an upper bound, the newest ordinal such a writer may have written at, at most @p ordinal
     * and the ordinal OVStage reports for the attribute's column (ovstage_read_column_t::ordinal), which OVStage
     * reports as the column's newest change at or below the read, though its contract calls it informational. That is
     * the OV Sim Data API's exception to its specification section 2.8, which keeps every value's latest write time. A
     * write that change-range reads may miss, such as a population update, bounds the same way every value written
     * before it, also within the retained history, including a change that reads find before it within one seal. So do
     * a seal that may cover any writer and any ordinal of a native floor advance that no writer recorded, such as a
     * native seal outside this library, which may hold one; the stage's own authoring functions record their ordinals,
     * populations as such writes. A column OVStage derives itself, such as `omni:fabric:worldMatrix`, is resolved from
     * change-range reads alone, with that bound before the retained history. The derived `usd-path`, `usd-parent` and
     * `usd-children` attributes, of which OVStage records no changes, report @p ordinal, and retained multi-array
     * values the ordinal of the sample read. A write that bypasses both WorldState and these records, such as a direct
     * write during exclusive use that a seal declaring only WorldState writes covers, is not seen, and its value may
     * report an earlier ordinal. A reported ordinal can be older than any state that can still be read: a read at it
     * fails with StatusCode::eOutOfRange once another prim's value changed after it. Asking for ordinals costs a lookup
     * per prim, plus one native change-range read per range where other writers may have written after a prim's
     * recorded write, within the retained history, except ranges whose writes reads may miss, and a few more to place a
     * write found in a range wider than one ordinal. Where more than 64 such ranges lie within that history, as other
     * writers' outputs at many ordinals between two seals leave, the ordinals are found with change-range reads alone,
     * still bounded by the writes they may miss, so a value older than the history then reports the upper bound even if
     * only WorldState objects wrote it. WorldState writers of the stage wait meanwhile, as the read holds the stage's
     * native access shared throughout. A read without ordinals is unchanged. On OVStage, a read that selects prims
     * storing the attribute together with prims that show an unauthored schema fallback of another type can return the
     * fallback's bytes read as the stored type, or read that prim as if it had no value. Read such prims separately.
     *
     * @return The values, StatusCode::eOutOfRange if the ordinal is above the write floor or a retained value is
     * newer than the ordinal, StatusCode::eInvalidArgument with the absence detail for a path without a value,
     * StatusCode::eNotFound for a released multi-array publication, StatusCode::eInvalidArgument if the values mix
     * numbers and text, or another failure.
     */
    common::interfaces::Result<common::interfaces::Values> read(const common::interfaces::Query& paths,
                                                                std::string_view attribute,
                                                                uint64_t ordinal,
                                                                std::vector<uint64_t>* publicationOrdinals = nullptr) const;

    /**
     * @brief Reads several attributes of the given prims together, from one sealed ordinal.
     * @details Every attribute is read by one native read at @p ordinal, so the rows form one consistent state. A
     * prim without an attribute is omitted from that attribute's rows rather than failing the read; correlate rows
     * to prims through AttributeRows::paths. With @p changedAfter, only rows published in (changedAfter, ordinal] are
     * returned, plus the prims whose attribute was removed in that range; the range must still be retained.
     * Runtime multi-array attributes and the derived `usd-path` and `usd-children` attributes are not supported. On
     * OVStage, a read that selects prims storing the attribute together with prims that show an unauthored schema
     * fallback of another type can return the fallback's bytes read as the stored type, or read that prim as if it had
     * no value. Read such prims separately.
     *
     * @param[in] paths Absolute prim paths, each once.
     * @param[in] attributes Attribute names, each once.
     * @param[in] ordinal Sealed ordinal to read at; must not exceed the write floor.
     * @param[in] changedAfter Exclusive start of a change range, below @p ordinal, or no value for every row.
     *
     * @return One AttributeRows per attribute, in order; StatusCode::eInvalidArgument for invalid or repeated paths or
     * attributes, or an empty range; StatusCode::eOutOfRange if the ordinal is above the write floor, a value is newer
     * than it, or the change range is no longer retained; StatusCode::eNotSupported for an unsupported attribute; or
     * another failure.
     */
    common::interfaces::Result<std::vector<AttributeRows>> readAttributes(
        const std::vector<std::string>& paths,
        const std::vector<std::string>& attributes,
        uint64_t ordinal,
        std::optional<uint64_t> changedAfter = std::nullopt) const;

    /**
     * @brief Reads several numeric attributes of the selected prims together, from one sealed ordinal, without joining
     * their rows.
     * @details Like readAttributes(), one native read per call at @p ordinal, so the rows form one consistent state,
     * and a prim without an attribute is omitted from that attribute's rows. Each row is its own array, so rows of
     * different shapes, such as point clouds of different sizes, are read together. A query with filters selects its
     * prims as read() does; the rows follow the order of its explicit paths, or the selection order of the filters.
     * Text, runtime multi-array and the derived `usd-path` and `usd-children` attributes are not supported. On OVStage,
     * a read that selects prims storing the attribute together with prims that show an unauthored schema fallback of
     * another type can return the fallback's bytes read as the stored type, or read that prim as if it had no value.
     * Read such prims separately.
     *
     * @param[in] paths Prims to read: explicit absolute paths, each once, or filters.
     * @param[in] attributes Attribute names, each once.
     * @param[in] ordinal Sealed ordinal to read at; must not exceed the write floor.
     *
     * @return One AttributeArrays per attribute, in order; StatusCode::eInvalidArgument for invalid or repeated paths
     * or attributes; StatusCode::eOutOfRange if the ordinal is above the write floor or a value is newer than it;
     * StatusCode::eNotSupported for a text or unsupported attribute; or another failure.
     */
    common::interfaces::Result<std::vector<AttributeArrays>> readAttributeArrays(
        const common::interfaces::Query& paths, const std::vector<std::string>& attributes, uint64_t ordinal) const;

    /**
     * @brief Reads several numeric attributes of the selected prims together, from one sealed ordinal, as a table with
     * a row for each selected prim.
     * @details As readAttributeArrays(), joined on the selection: the rows follow an explicit path list as given, or
     * the prims that filters select as read() does (`usd-path`), and a prim without an attribute has no value in that
     * column. The table's time is left at zero, for the caller, which maps ordinals to times. On OVStage, a read that
     * selects prims storing the attribute together with prims that show an unauthored schema fallback of another type
     * can return the fallback's bytes read as the stored type, or read that prim as if it had no value. Read such prims
     * separately.
     *
     * @param[in] paths Prims to read: explicit absolute paths, each once, or filters.
     * @param[in] attributes Attribute names, each once.
     * @param[in] ordinal Sealed ordinal to read at; must not exceed the write floor.
     *
     * @return The table; the failures of readAttributeArrays() and of reading the selection.
     */
    common::interfaces::Result<common::interfaces::AttributeTable> readTable(const common::interfaces::Query& paths,
                                                                             const std::vector<std::string>& attributes,
                                                                             uint64_t ordinal) const;

    /**
     * @brief Reads the current numeric values of several attributes of explicit prims in one native read, row for row
     * as the stage functions read each prim alone, or declines.
     * @details One native read at `OVSTAGE_ORDINAL_MAX`, the latest state, as getPrimAttributeValues() reads, of every
     * attribute together with its type record and the prims' paths, which tell the prims that exist, while the stage's
     * native access is held shared. A column with a prim without a value row reads those prims alone once more, one
     * query for the columns that miss the same prims, before any value is copied. When @p structure is set and a column
     * has a prim without a value, a further read gives the prims' types and applied schemas (CurrentTable::structure).
     * Every decline the reads' layout
     * determines is decided before any value is copied. The stage keeps the native selection of the most recently read
     * lists of paths for later reads of the same list. Each row is copied to the CPU in its own stored layout
     * (CurrentColumn::rows), with a pinned extent as the `float3[]` points it reads as. The result is no value, a
     * decline that leaves the read to the stage functions, for: no path or attribute, an invalid, repeated or root
     * path, a repeated attribute, a structural (`usd-`) name, a name with `*`, a name that holds runtime multi-array
     * values on any prim of the stage, a name together with its type record name, a missing prim, a prim with a
     * declared type and no value, a prim without a value row for which a read of the prims without values
     * alone finds a value (a native read of several layouts can leave a stored row out), a native failure such as a
     * selected unsealed change (of a value, or of a prim's type or applied schemas when they are read), a value that is
     * not numeric (text, tokens, assets, relationships), an element type a stage read cannot hold, a value on a device
     * or not laid out compactly in host memory, and a prim that the read returns twice or was not asked for. On
     * OVStage, a read that selects prims storing the attribute together with prims that show an unauthored schema
     * fallback of another type can return the fallback's bytes read as the stored type, or read that prim as if it had
     * no value. Read such prims separately.
     *
     * @param[in] paths Absolute prim paths.
     * @param[in] attributes Attribute names.
     * @param[in] structure Whether to read the prims' structure when a column has a prim without a value.
     *
     * @return The columns, in the order of the attributes, with the prims' structure when it was read, or no value.
     */
    std::optional<CurrentTable> readCurrentColumns(const std::vector<std::string>& paths,
                                                   const std::vector<std::string>& attributes,
                                                   bool structure = false) const;

    /**
     * @brief Lists the attributes of a prim whose names start with a prefix, as of a sealed ordinal.
     * @details One native read selects the names with the pattern `<prefix>*`. Names that start with `_` or `usd-`
     * are hidden: they are listed only when @p prefix starts in the same namespace. OVStage stores `omni:xform` and
     * `omni:resetXformStack` under other names, which the list gives. Removed attributes are not listed.
     *
     * @param[in] path Absolute prim path.
     * @param[in] prefix Prefix of the names to list; empty for every name that is not hidden.
     * @param[in] ordinal Sealed ordinal to list at; must not exceed the write floor.
     *
     * @return The names, sorted, and empty for a prim that does not exist; StatusCode::eInvalidArgument for an invalid
     * path or a prefix that contains `*`; StatusCode::eOutOfRange if the ordinal is above the write floor or a
     * matching name was written or removed after it; or another failure.
     */
    common::interfaces::Result<std::vector<std::string>> listAttributes(const std::string& path,
                                                                        std::string_view prefix,
                                                                        uint64_t ordinal) const;

    /**
     * @brief Reads every attribute value published on any prim in a range of ordinals, without naming them.
     * @details One native range read over every prim, with every attribute that is not hidden (a name starting with
     * `_` or `usd-`). Each changed attribute gives one AttributeRows, sorted by name, with its rows in prim path order,
     * and AttributeRows::removedFrom lists the prims whose attribute was removed in the range. Runtime multi-array
     * attributes are not read. On OVStage, a read that selects prims storing the attribute together with prims that
     * show an unauthored schema fallback of another type can return the fallback's bytes read as the stored type, or
     * read that prim as if it had no value. Read such prims separately.
     *
     * @param[in] after Exclusive start of the range; must still be retained.
     * @param[in] through Inclusive end of the range, above @p after and at or below the write floor.
     * @param[in] skip Attributes not to report, such as derived ones the caller does not need: their values are not
     * converted, and neither their rows nor their removals are returned.
     * @param[in] attributes Attributes to read instead of every attribute, when the caller knows which ones can have
     * changed; the native read then does not fetch the values of any other attribute. A named attribute is read even
     * when hidden, and one that did not change in the range gives no AttributeRows; a name also in @p skip is skipped.
     *
     * @return The changes; StatusCode::eInvalidArgument for an empty range, or an attribute name that is empty or has
     * a `*`; StatusCode::eOutOfRange if @p through is above the write floor or the range is no longer retained; or
     * another failure.
     */
    common::interfaces::Result<std::vector<AttributeRows>> readChanges(
        uint64_t after,
        uint64_t through,
        const std::vector<std::string>& skip = {},
        const std::optional<std::vector<std::string>>& attributes = std::nullopt) const;

    /**
     * @brief Writes several attributes at one ordinal, validating and converting every one before any is stored.
     * @details Each write follows the rules of write(). A failure found while preparing the writes stores nothing.
     * A native failure after storing began leaves the earlier writes stored and carries the detail
     * "mutation_started"; the rows stay unsealed until the floor passes the ordinal, so readers never see them unless
     * the caller seals the publication. Runtime multi-array values are not supported.
     *
     * @param[in] writes Attributes to write; a (prim, attribute) pair appears once across them.
     * @param[in] ordinal Ordinal above the write floor to store every write at.
     *
     * @return Success; StatusCode::eWriteConflict for a repeated pair or, when some row would be stored, an ordinal
     * at or below the write floor; StatusCode::eNotSupported for multi-array values; otherwise the failure write()
     * would report for the first rejected write. Pair and multi-array checks cover every write first.
     */
    common::interfaces::Result<void> writeAttributes(const std::vector<AttributeWrite>& writes, uint64_t ordinal);

    /**
     * @brief Checks that write() would accept a request, without storing anything.
     *
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, one row per path.
     *
     * @return Success, or the failure write() would report for these arguments at an ordinal above the floor,
     * including StatusCode::eInvalidArgument for the reserved stage input record prim or attribute.
     */
    common::interfaces::Result<void> checkWrite(const common::interfaces::Query& paths,
                                                std::string_view attribute,
                                                const common::interfaces::Values& values) const;

    /**
     * @brief Writes one attribute, one value per path, at an ordinal above the write floor.
     * @details Numeric values' leading dimension indexes the paths; text values hold one string, or one list of
     * strings, per path. Existing attributes keep their stored layout and type, and accept a declared type
     * (Values::getTypeName()) only when it is theirs or shares their underlying type, as a role and its plain type do.
     * A new attribute takes the declared type; without one, a numeric attribute takes a scalar from scalar rows or an
     * array from one-dimensional rows, and new text is stored as strings. Prims must already exist. An `extent`
     * stored as six doubles takes the `float3[]` it reads as: floating-point points of shape (paths, 2, 3), float32
     * ones also declared `float3_array`, or its stored rows of shape (paths, 6); it stores them as six doubles and,
     * being a USD array, is not broadcast. The value becomes readable once the floor reaches the ordinal. Paths whose
     * stored layouts differ are written by separate native calls, so a failure can leave some paths written; the error
     * then carries the detail "mutation_started". A failed multi-array write without that detail stored nothing; with
     * it, the caller must cancel the publication with cancelArrays() before retrying at the same ordinal.
     *
     * @param[in] paths Prims to write; a path may appear once.
     * @param[in] attribute Attribute name; read-only attributes are rejected.
     * @param[in] values Values, one row per path.
     * @param[in] ordinal Ordinal to store the values at.
     *
     * @return Success, StatusCode::eInvalidArgument for a row count mismatch, a read-only attribute, the reserved
     * stage input record prim (or a prim under it) or attribute, a value or declared type that does not match the
     * stored one, an unknown declared type, or a rejected token or asset,
     * StatusCode::eNotSupported for a missing prim, which a write does not create, or a declared `opaque` type,
     * StatusCode::eWriteConflict for a repeated path or an ordinal at or below the write floor, or another failure.
     */
    common::interfaces::Result<void> write(const common::interfaces::Query& paths,
                                           std::string_view attribute,
                                           const common::interfaces::Values& values,
                                           uint64_t ordinal);

    /**
     * @brief Release the retained multi-array values that this object wrote, without affecting other writers.
     * @param[in] path Prim to release, or empty for every prim.
     * @param[in] attribute Attribute to release, or empty for every attribute.
     * @return The released values, for the caller to destroy once it holds no lock that their buffers' owners may
     * need, such as a lock that a Python caller waits for while it holds the interpreter lock.
     */
    std::vector<common::interfaces::Values::ArrayList> releaseArrays(const std::string& path,
                                                                     const std::string& attribute);

    /**
     * @brief Take exclusive use, publish at the next ordinal, and seal on success.
     * @details Calls @p publish with the ordinal above the current write floor and, if it succeeds, advances the
     * floor to that ordinal. Once beginExclusiveUse() succeeds, exclusive use ends before return, including
     * exclusive use that this object already held before the call. A failed callback or failed sealing cancels this
     * object's multi-array values at the ordinal and abandons its unsealed writes there. If @p publish throws, the
     * same cleanup runs and the exception propagates. Other authors of the stage, such as its authoring functions and
     * contexts' writes, wait from before the floor is read until the seal, so @p publish must not wait for another
     * thread's authoring of the stage, or for a lock or the Python interpreter lock that such a thread may hold while
     * it waits. Multi-array values this object releases meanwhile are destroyed once the publication ends.
     * @param[in] publish Callback that writes the publication at the given ordinal.
     * @param[in] writes Which writers write inside @p publish, as advanceWriteFloor(uint64_t, SealedWrites) takes it:
     * SealedWrites::eWorldStateOnly when only WorldState objects do, which keeps reads of older values' publication
     * ordinals exact; the default, SealedWrites::eUnknown, when a native writer may write too.
     * @return Success, or the failure of beginExclusiveUse(), getWriteFloor(), @p publish, or advanceWriteFloor().
     */
    common::interfaces::Result<void> publishExclusive(const std::function<common::interfaces::Result<void>(uint64_t)>& publish,
                                                      SealedWrites writes = SealedWrites::eUnknown);

    /**
     * @brief Cancel this object's unsealed multi-array values at an ordinal, preserving their sealed predecessors.
     * @details Does nothing if @p ordinal is at or below the write floor or the floor cannot be read. The caller must
     * own sealing of the ordinal: an ordinal sealed concurrently is not canceled reliably. For the stage input record,
     * cancelling a value of an attribute that holds scene input counts as a removal (hasPresenceChangeSince()), so a
     * later sample of the pair gives it its first value; cancelling only values of names that
     * isaacsim::common::ovstage::isNonSceneStoredName() recognizes changes no watermark.
     * @param[in] path Prim to cancel, or empty for every prim.
     * @param[in] attribute Attribute to cancel, or empty for every attribute.
     * @param[in] ordinal Unsealed ordinal of the values to cancel.
     */
    void cancelArrays(const std::string& path, const std::string& attribute, uint64_t ordinal);

    /** @brief Drop every writer's retained multi-array history for prims, or one attribute of them, whose native
     * removal is already sealed.
     *
     * @param[in] paths Removed prims; descendants are not implied.
     * @param[in] attribute Removed attribute, or empty for every attribute of the prims.
     */
    void discardArrays(const std::vector<std::string>& paths, const std::string& attribute);

    /**
     * @brief Clone a runtime subtree, rebasing internal paths, at an unsealed ordinal.
     * @details Retained multi-array values of the source subtree are carried to each target at @p ordinal, so the
     * targets read no earlier history.
     * @param[in] source Absolute path of the subtree root to clone.
     * @param[in] targets Absolute paths of the new subtree roots.
     * @param[in] ordinal Unsealed ordinal to publish the clones at.
     * @return Success, StatusCode::eInvalidArgument for an invalid absolute prim path or a source or target that is
     * the reserved stage input record prim or a prim under it, or a native failure.
     */
    common::interfaces::Result<void> clone(const std::string& source,
                                           const std::vector<std::string>& targets,
                                           uint64_t ordinal);

    /**
     * @brief Tombstone the listed runtime prims (not implicit descendants) at an unsealed ordinal.
     * @details Their retained multi-array values stay readable below that ordinal until the floor reaches it. A listed
     * prim that does not exist is skipped, so removing only missing prims writes nothing.
     * @param[in] paths Absolute paths of the prims to remove.
     * @param[in] ordinal Unsealed ordinal to publish the removal at.
     * @return Success, StatusCode::eInvalidArgument for an invalid absolute prim path or the reserved stage input
     * record prim or a prim under it, or a native failure.
     */
    common::interfaces::Result<void> removePrims(const std::vector<std::string>& paths, uint64_t ordinal);

    /**
     * @brief Gets the global write floor, the ordinal through which values are sealed.
     *
     * @return The write floor, or the failure.
     */
    common::interfaces::Result<uint64_t> getWriteFloor() const;

    /**
     * @brief Prevent the stage from sealing any further values after a partially stored publication.
     * @details The guard applies to every WorldState for this stage. Reload the stage to resume publication.
     */
    void blockPublication() noexcept;

    /**
     * @brief Seals every value stored at or below an ordinal.
     * @details Advancing to an ordinal at or below the current floor leaves the floor unchanged. After
     * recordStageInputs(), a seal that advances the floor first writes the stage input record at the ordinal.
     *
     * @param[in] ordinal New write floor.
     *
     * @return Success, or the failure.
     */
    common::interfaces::Result<void> advanceWriteFloor(uint64_t ordinal);

    /**
     * @brief Seals every value stored at or below an ordinal, and says which writers wrote the ordinals it covers.
     * @details read() reports a value's publication ordinal from the writes of WorldState objects where no other
     * writer may have written it since. advanceWriteFloor(uint64_t) assumes any writer, which bounds every value
     * written before the seal. SealedWrites::eUnknown also counts as a write that may change anything for the stage
     * input record. After recordStageInputs(), a seal that advances the floor first writes the stage input record at
     * the ordinal; see recordStageInputs() for what a failure does.
     *
     * @param[in] ordinal New write floor.
     * @param[in] writes Which writers wrote the ordinals the seal covers.
     *
     * @return Success, or the failure: of the transform journal, of the floor advance, of rewriting the stage input
     * record at an ordinal this stage already wrote one at, or StatusCode::ePreconditionFailed once publication is
     * blocked.
     */
    common::interfaces::Result<void> advanceWriteFloor(uint64_t ordinal, SealedWrites writes);

    /**
     * @brief Records that a writer outside WorldState wrote, or may have written, the stage at an ordinal, which a
     * later seal covers.
     * @details A seal that says only WorldState objects wrote (SealedWrites::eWorldStateOnly) can then still cover the
     * ordinal, as the seals of a simulation, or of a process that joined a simulation hosted elsewhere, cover the
     * outputs of its native participants. The writer counts as having written every attribute. Record before any
     * seal covers the ordinal; read() takes no value written there as older.
     *
     * For the stage input record, @p kind says which watermarks the writes raise:
     * common::ovstage::ForeignWriteKind::eStructure and common::ovstage::ForeignWriteKind::eRecreatedValues raise the
     * pose and structure watermarks, common::ovstage::ForeignWriteKind::eExistingValues the pose watermark, and
     * common::ovstage::ForeignWriteKind::eContinuedTransformJournal and
     * common::ovstage::ForeignWriteKind::eNoSceneInput none. With @p withoutRangeHistory, every watermark is raised
     * whatever the kind. The record relies on this deadline: a foreign write at ordinal M is submitted only after every
     * ordinal below M that a clone or removal may use has been sealed, since a clone may take a value written at a
     * later ordinal, and a clone sealed before the write's report cannot count that value as its first. A simulation's
     * LocalExecution meets it: a native activation that writes at M starts only after its input M - 1 is sealed, and
     * clones publish under the publication lease. A process that joined a simulation hosted elsewhere meets it on its
     * own stage: it seals each activation's input before executeNative(), and records the participant's
     * initialization or output before it seals that ordinal.
     *
     * @param[in] ordinal Ordinal written at.
     * @param[in] withoutRangeHistory Whether change-range reads may miss some of the writes, as of a population update.
     * @param[in] kind What the writer may have written.
     */
    void recordForeignWrites(uint64_t ordinal, bool withoutRangeHistory, common::ovstage::ForeignWriteKind kind);

    /**
     * @brief Report whether a write that may have removed prims or (prim, attribute) pairs lies at or after an ordinal.
     * @details Counts, as the stage's WorldState objects saw them or were told of them, whether or not any of them
     * records stage inputs, sealed or not: clones and removals through WorldState, authoring, seals that may cover any
     * writer (SealedWrites::eUnknown), native floor advances that no writer recorded, foreign writes recorded as
     * common::ovstage::ForeignWriteKind::eStructure, and foreign writes without range history. Until the first seal
     * after beginExclusiveUse(), whose writes are not known, it is true for every ordinal. A native floor advance that
     * no writer recorded counts once a seal or a read through a WorldState of the stage found it. Writes that only add
     * pairs, such as WorldState writes of first values and foreign writes recorded as
     * common::ovstage::ForeignWriteKind::eRecreatedValues, do not count. A host asks before it records a native output
     * whose writes to existing prims may create a prim again that a write since the participant's previous output
     * that wrote scene input removed.
     * @param[in] ordinal Oldest ordinal to consider.
     * @return True if such a write may lie at or after @p ordinal.
     */
    bool hasPresenceChangeSince(uint64_t ordinal) const;

    /**
     * @brief Write the stage input record at each seal of this object, so renderers of the stage can tell which of
     * their reads a change since their last read can make incomplete.
     * @details From this call on, every advanceWriteFloor() through this object that advances the floor writes, after
     * the transform journal and before the floor advance, the record of the stage's writes through the sealed ordinal:
     * an `int64[5]` of shape [1, 5] in the attribute `_isaacsim:stageInputWatermarks` of the prim
     * `/_IsaacSimStageInputs`, holding {version 1, the sealed ordinal, the range break, the pose break, the structure
     * break}. Each break is the newest ordinal, at most the sealed one, of a write of its kind that the stage's
     * WorldState objects saw or were told of: the range break of writes change-range reads may miss; the structure
     * break of writes that may add or remove a prim, give a prim an attribute's first value, or change a type, schema
     * or parent, which includes every write of a `usd-` attribute; the pose break of every write of these kinds and
     * every other value write, including this object's transform writes and transform journals. A WorldState write
     * counts as giving a first value unless the object knows every written prim holds a value of the attribute, from a
     * sealed value or its own write, and no change of the stage's structure other than its own clones and removals
     * happened since: a foreign write that may remove pairs (one that raises the structure break, except
     * common::ovstage::ForeignWriteKind::eRecreatedValues), authoring, a seal that may cover any writer, a native floor
     * advance that no writer recorded, beginExclusiveUse(), or another WorldState's clone or removal. A
     * clone's targets count as holding no values until written, and a transform journal raises the structure break
     * when it is this object's first, or the first after any clone or removal, or such a change. Until a floor
     * advance covers a clone, a removal, or a foreign write or authoring that may remove pairs, every write
     * at or after its ordinal that raises the pose break raises the structure break too, also one that
     * recordForeignWrites() reports later, since a clone may take a value written at a later ordinal. A write of an
     * attribute that holds no scene input, such as a rendered frame, a sensor output or a viewport pick, raises no
     * break. Writes outside WorldState count by their recordForeignWrites() kind. Authoring counts as a write of pose
     * and structure, and also of range when change-range reads may miss it, as of a population update. Seals that may
     * cover any writer, native floor advances that no writer recorded, and the first seal after beginExclusiveUse()
     * count as writes of every kind. So 0 <= range break <= min(pose break, structure break), and every break is at
     * most the sealed ordinal.
     *
     * A reader that last read the scene at ordinal P and reads it now at N reads the write floor F0, then the record,
     * then the write floor F1, and relies on the record only when it is well formed, F0 <= sealed ordinal <= F1, and
     * sealed ordinal >= N > P. A record above F1 is of no seal that happened, such as one whose floor advance failed.
     * A seal that writes no record, such as one whose record write failed, a seal through a WorldState that did not
     * call this, authoring or a native seal, leaves an older record visible, which says nothing about the ordinals
     * after it and is below F0. The record then shows which reads of the writes in (P, N] stay complete: those whose
     * breaks are at most P. The reader keeps N, the ordinal it read the scene at, as its last read, not the record's
     * sealed ordinal, so its next read checks the record from the point it read the scene at. So if writing the record
     * fails, the seal goes on, unless the record is rewritten at an ordinal this stage already wrote one at: that seal
     * fails, since the record written there before would stay visible at the sealed ordinal. If the floor advance
     * fails after the record was written, the record at the ordinal is written again with version 0; if that fails
     * too, publication is blocked as blockPublication() blocks it, and a seal of any WorldState of the stage, also one
     * waiting to seal, then fails.
     *
     * Only seals create the record: openStage() and importStageFromString() reject a USD source that defines
     * `/_IsaacSimStageInputs`, and stage writes and authoring refuse the prim and the attribute.
     *
     * The record covers a write only if no seal on the stage overlaps it, the same object's own seals included: the
     * caller may let seals overlap each other, but no write may overlap any seal. A simulation's host serializes all
     * writes and seals of its stage, and so does a process that joined a simulation hosted elsewhere on its own stage.
     * During a run on a stage whose seals write the record, every stage write goes through Isaac (WorldState,
     * application publications, or native participants inside activations that report their writes); raw
     * native writes, scoped floor advances, non-default admission policies and selective history on that stage are
     * unsupported and may yield stale images. Calling it again has no further effect.
     */
    void recordStageInputs();

    /**
     * @brief Write a transform journal for the transforms this object writes, so renderers of the stage can take
     * their poses without reading the stage for changes.
     * @details From this call on, each numeric `omni:xform` write through this object is recorded at its ordinal, and
     * advanceWriteFloor() writes the transforms recorded at each ordinal it seals as that ordinal's journal, in the
     * format isaacsim.common.ovstage defines, named by the stage's own path ids. A journal lists only the written
     * prims for which this object last wrote `omni:resetXformStack` true, at or before the ordinal, and whose reset no
     * WorldState object of the stage has written since then; the other transforms of the ordinal stay ordinary
     * writes, and readers must not take a journal as every transform written at its ordinal. The stage input record
     * (recordStageInputs()) of a journal that leaves out a written transform holds a pose break at its ordinal. An
     * ordinal gets no journal if it lists no prim or names a prim twice; removing prims forgets the resets of those
     * prims and their descendants. Consecutive journals of the same prims form one chain. A reset another WorldState
     * writes at a later ordinal than this object's leaves the prim out. The rule cannot see, and does not support,
     * another writer of the reset or structure of a journaled prim in three cases: a reset another WorldState writes
     * at the same ordinal as this object's, a removal and redefinition of the prim, or a clone onto its path. It is
     * conservative otherwise: a reset this object writes at a later, unsealed ordinal also leaves the prim out until
     * that ordinal is sealed. Call it before the first write through
     * this object; calling it again has no further effect.
     */
    void recordTransformJournal();

    /**
     * @brief Takes exclusive use of the stage until endExclusiveUse() or destruction.
     * @details While it lasts, this library's stage authoring functions, such as definePrim() and
     * setPrimAttributeValues(), throw std::logic_error, so authoring cannot take ordinals this object assigns. Other
     * WorldState objects can still write at ordinals it chooses. Nothing else may write the stage directly meanwhile,
     * such as through a borrowed native stage handle, except a writer the holder records with recordForeignWrites(),
     * as a simulation records its native participants' outputs: a value written otherwise may report a publication
     * ordinal earlier than its write. While a simulation that registered this object with registerRunAccess() holds
     * it, writers of attribute values, such as a USD context over the stage, hand their writes to the run through
     * findRunInput() instead. Taking exclusive use makes the stage's next seal count, for the stage input record, as
     * one that may cover writes of every kind (recordStageInputs()). Calling it again has no effect.
     *
     * @return Success, StatusCode::eInvalidArgument if the stage is no longer open, or
     * StatusCode::ePreconditionFailed if another object already has exclusive use.
     */
    common::interfaces::Result<void> beginExclusiveUse();

    /**
     * @brief Ends exclusive use taken by beginExclusiveUse(), so authoring functions work again.
     * @details Has no effect without exclusive use. Destruction also ends it. Once it ends, findRunInput() no longer
     * returns the stage's run access. Writes this object made during exclusive use and did not seal stay unsealed
     * until a later publication seals or replaces them.
     */
    void endExclusiveUse();

    /**
     * @brief Keeps the stage open until this object is destroyed, for borrowers that use its native instance.
     * @details While held, closeStage() refuses to close the stage. Calling it again has no effect.
     *
     * @return Success, or StatusCode::eInvalidArgument if the stage is no longer open.
     */
    common::interfaces::Result<void> holdStageOpen();

private:
    common::interfaces::Result<void> _writeImpl(const common::interfaces::Query& paths,
                                                std::string_view attribute,
                                                const common::interfaces::Values& values,
                                                uint64_t ordinal,
                                                bool token = false);
    common::interfaces::Result<std::vector<AttributeRows>> _readAttributes(const std::vector<std::string>& paths,
                                                                           const std::vector<std::string>& attributes,
                                                                           uint64_t ordinal,
                                                                           std::optional<uint64_t> changedAfter,
                                                                           std::vector<AttributeArrays>* arrays) const;
    /**
     * @brief readCurrentColumns(), counting the columns whose values it copied in @p copiedColumns if not null, through
     * a native selection of its own instead of the stage's kept one unless @p keepSelection is set.
     */
    std::optional<CurrentTable> _readCurrentColumns(const std::vector<std::string>& paths,
                                                    const std::vector<std::string>& attributes,
                                                    bool structure,
                                                    bool keepSelection,
                                                    size_t* copiedColumns) const;
    struct Impl;

    explicit WorldState(std::unique_ptr<Impl> impl);

    std::unique_ptr<Impl> m_impl;

    // The library's tests count the copies readCurrentColumns() makes, and read without the kept selections.
    friend struct details::CurrentColumnsAccess;
};

/**
 * @brief Lists the prims with `PhysicsRigidBodyAPI` applied.
 * @details Articulation links carry the API, so they are listed; kinematic bodies and bodies with
 * `physics:rigidBodyEnabled` set to 0 are listed too. Colliders without the API, such as static geometry, and plain
 * transforms are not. Participants that read physics output from another process, such as a renderer, declare these
 * prims as their inputs.
 * @note The selection reflects the stage's current structure, not its structure at @p ordinal. Call it at the current
 * write floor, for example at initialization.
 * @param[in] state World state of the stage.
 * @param[in] ordinal Sealed ordinal of the read; must not exceed the write floor.
 * @return The prim paths, sorted by path; StatusCode::eOutOfRange if the ordinal is above the write floor; or another
 * failure of the read.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<std::vector<std::string>> readPhysicsBodyPaths(const WorldState& state,
                                                                                                   uint64_t ordinal);

/**
 * @brief Lists the enabled physics bodies: the prims that readPhysicsBodyPaths() lists, less those whose
 * `physics:rigidBodyEnabled` is false.
 * @details Physics never writes the transforms of a disabled body, so a participant that reads where the bodies are
 * from another process, such as a renderer, declares these. A prim without the attribute is enabled: imported stages
 * store the fallback value, and stages authored through the API may store no flag at all. Flags that cannot be read as
 * one boolean per body that holds one leave every body enabled, with a warning: an enabled body costs a read, while a
 * body left out would keep its transform in the other process.
 * @param[in] state World state of the stage.
 * @param[in] ordinal Sealed ordinal of the read; must not exceed the write floor.
 * @return The prim paths, sorted by path, or the failure of readPhysicsBodyPaths().
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<std::vector<std::string>> readEnabledPhysicsBodyPaths(
    const WorldState& state, uint64_t ordinal);

/**
 * @brief Ensures a stage holds a registered population before a simulation starts an engine on it, as
 * applyPopulation() does, reporting a failure as a status instead of an exception.
 * @details This is what simulation hosts call for each native participant that names a population.
 * @param[in] stageId Stage to populate.
 * @param[in] name Registration name, matched case-insensitively.
 * @return Success; StatusCode::eNotFound if the stage is not open or nothing is registered under @p name for a stage
 * populated from USD; StatusCode::ePreconditionFailed if a WorldState has exclusive use of the stage; the code of a
 * structured native failure, passed through, such as StatusCode::eWriteConflict when the stage's write floor cannot
 * advance; or StatusCode::eInternalError for any other failure of the population.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<void> ensureStagePopulation(int64_t stageId, const std::string& name);

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
