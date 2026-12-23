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

#include "NameTable.hpp"
#include "SelectionCache.hpp"
#include "ValueTypes.hpp"
#include "WriteLedger.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

namespace array = isaacsim::common::array;
using AttributeValue = std::variant<std::string, std::vector<std::string>, array::Array>;

/** @brief Multiply row-major 4x4 matrices; output must not alias either input. */
inline void multiplyMatrix4d(const double a[16], const double b[16], double out[16])
{
    for (int i = 0; i < 4; ++i)
    {
        for (int j = 0; j < 4; ++j)
        {
            double s = 0.0;
            for (int k = 0; k < 4; ++k)
            {
                s += a[i * 4 + k] * b[k * 4 + j];
            }
            out[i * 4 + j] = s;
        }
    }
}

/**
 * @brief Shared mutex that admits no new shared owner while a unique owner waits.
 * @details Steady readers could otherwise keep a writer waiting indefinitely. Meets the SharedMutex requirements used
 * by std::shared_lock and std::unique_lock; it is not recursive.
 */
class WriterPreferringMutex
{
public:
    void lock()
    {
        std::unique_lock<std::mutex> guard(m_mutex);
        ++m_waitingWriters;
        m_changed.wait(guard, [this] { return !m_writing && m_readers == 0; });
        --m_waitingWriters;
        m_writing = true;
    }

    void unlock()
    {
        {
            std::lock_guard<std::mutex> guard(m_mutex);
            m_writing = false;
        }
        m_changed.notify_all();
    }

    void lock_shared() // NOLINT(readability-identifier-naming): SharedMutex requirement
    {
        std::unique_lock<std::mutex> guard(m_mutex);
        m_changed.wait(guard, [this] { return !m_writing && m_waitingWriters == 0; });
        ++m_readers;
    }

    void unlock_shared() // NOLINT(readability-identifier-naming): SharedMutex requirement
    {
        bool last = false;
        {
            std::lock_guard<std::mutex> guard(m_mutex);
            last = --m_readers == 0;
        }
        if (last)
        {
            m_changed.notify_all();
        }
    }

private:
    std::mutex m_mutex;
    std::condition_variable m_changed;
    size_t m_readers = 0;
    size_t m_waitingWriters = 0;
    bool m_writing = false;
};

/**
 * @brief The latest ordinals at which WorldState objects wrote or sealed a stage, a fixed number of them, as hints of
 * which ordinals its prims changed at; other writers, such as authoring functions and native engines, are not
 * recorded. Thread-safe.
 */
class RecentOrdinals
{
public:
    /** @brief The most ordinals kept; older ones are dropped. */
    static constexpr size_t s_kCapacity = 256;

    /**
     * @brief Record an ordinal, unless it is kept already, so that writers alternating between a few ordinals do not
     * push older ones out.
     * @param[in] ordinal Ordinal written or sealed.
     */
    void record(uint64_t ordinal)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        const auto kept = m_ordinals.begin() + static_cast<std::ptrdiff_t>(std::min(m_count, s_kCapacity));
        if (std::find(m_ordinals.begin(), kept, ordinal) != kept)
        {
            return;
        }
        m_ordinals[m_count % s_kCapacity] = ordinal;
        ++m_count;
    }

    /**
     * @brief The kept ordinals in a range, sorted; each is kept once.
     * @param[in] low Lowest ordinal to return.
     * @param[in] high Highest ordinal to return.
     * @return The ordinals.
     */
    std::vector<uint64_t> within(uint64_t low, uint64_t high) const
    {
        std::vector<uint64_t> found;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            const size_t kept = std::min(m_count, s_kCapacity);
            for (size_t index = 0; index < kept; ++index)
            {
                if (m_ordinals[index] >= low && m_ordinals[index] <= high)
                {
                    found.push_back(m_ordinals[index]);
                }
            }
        }
        std::sort(found.begin(), found.end());
        return found;
    }

private:
    mutable std::mutex m_mutex;
    std::array<uint64_t, s_kCapacity> m_ordinals{};
    size_t m_count = 0;
};

class NativePathQuery;

/**
 * @brief Whether a prim path is the prim reserved for the stage input record, or a prim under it.
 * @param[in] path Absolute prim path.
 */
inline bool isReservedStageInputPath(std::string_view path) noexcept
{
    constexpr std::string_view reserved = isaacsim::common::ovstage::g_kStageInputWatermarksPrimPath;
    return path.substr(0, reserved.size()) == reserved &&
           (path.size() == reserved.size() || path[reserved.size()] == '/');
}

/**
 * @brief Find the attribute or the first prim path that is reserved for the stage input record or for simulation
 * input.
 * @param[in] paths Absolute prim paths.
 * @param[in] attribute Attribute name, or empty.
 * @return A message naming @p attribute if it is the reserved attribute or has the reserved simulation input prefix
 * (`isaacsim:input:`), else the first path that is the reserved prim or a prim under it, or no value if none is
 * reserved.
 */
inline std::optional<std::string> findReservedStageInput(const std::vector<std::string>& paths,
                                                         std::string_view attribute = {})
{
    if (attribute == isaacsim::common::ovstage::g_kStageInputWatermarksAttribute)
    {
        return "Attribute '" + std::string(attribute) + "' is reserved for the stage input record";
    }
    if (isaacsim::common::interfaces::details::progression::isReservedInputName(attribute))
    {
        return isaacsim::common::interfaces::details::progression::reservedInputMessage(attribute);
    }
    for (const auto& path : paths)
    {
        if (isReservedStageInputPath(path))
        {
            return "Prim path '" + path + "' is reserved for the stage input record";
        }
    }
    return std::nullopt;
}

/**
 * @brief Refuse stage authoring of the prim or attribute reserved for the stage input record.
 * @param[in] paths Prim paths the authoring writes.
 * @param[in] attribute Attribute the authoring writes, or empty.
 * @throws std::invalid_argument If a path is the reserved prim or a prim under it, or @p attribute is the reserved
 * attribute.
 */
inline void refuseReservedStageInputs(const std::vector<std::string>& paths, std::string_view attribute = {})
{
    if (const auto reserved = findReservedStageInput(paths, attribute))
    {
        throw std::invalid_argument(*reserved);
    }
}

/** @brief Stage-owned runtime resources. Native attributes store only validated local sequence tokens. */
struct ArrayStore
{
    // A native batch failed after writing. No library writer may seal those rows for the life of this stage.
    std::atomic<bool> publicationBlocked{ false };
    // The highest ordinal at which a tracked writer may have changed a prim's type or applied schemas, or removed it:
    // stage authoring, WorldState clones, removals and writes of the applied-schema columns (and of the type column,
    // which validation refuses today), reported foreign output and exclusive publications. Raised before the native
    // write and never lowered, so while it is above the write floor such a change may be unsealed; see
    // raiseStructureWatermark().
    std::atomic<uint64_t> structureWatermark{ 0 };
    // Type facts native storage cannot report, shared by every WorldState of the stage, and the layout changes that
    // invalidate cached layouts. Guarded by typeMutex.
    std::mutex typeMutex;
    // Pairs whose byte string holds a string array, with the ordinal of that value; a string and a string array read
    // the same natively, and either may replace the other.
    std::map<std::pair<std::string, std::string>, uint64_t> textArrays;
    // Keys and prims whose stored layouts a writer replaced or removed, with the revision of that change. Access
    // objects drop cached layouts changed after their last refresh. The record is bounded: past a limit it is cleared,
    // and objects older than clearedRevision drop every cached layout instead.
    uint64_t layoutRevision = 0;
    uint64_t clearedRevision = 0;
    std::map<std::pair<std::string, std::string>, uint64_t> layoutChanges;
    std::map<std::string, uint64_t> primChanges;
    /** @brief One published array value of a (prim, attribute) pair. */
    struct Entry
    {
        uint64_t sequence = 0;
        uint64_t ordinal = 0;
        bool canceled = false;
        std::weak_ptr<const void> writer;
        std::optional<isaacsim::common::interfaces::Values::ArrayList> value;
    };
    std::mutex mutex;
    std::mutex writeMutex;
    // OVStage rejects a write overlapping an outstanding read and fails a read overlapping an outstanding write, so
    // WorldState native reads share this lock while
    // their read is outstanding and native writes, removals and clones hold it alone. Acquire it after mutex.
    // Other native readers of the stage (USD stage functions, renderers) are not covered and must not overlap
    // WorldState writes.
    WriterPreferringMutex nativeAccess;
    uint64_t nextSequence = 1;
    // Updated only when an attribute first receives multi-array values. Numeric readers
    // can reject this storage path without taking the publication lock or allocating strings.
    std::shared_ptr<const std::set<std::string, std::less<>>> attributes =
        std::make_shared<const std::set<std::string, std::less<>>>();
    std::map<std::pair<std::string, std::string>, std::vector<Entry>> entries;
    // Removed prims keep their history until the native delete is sealed, so reads below it still resolve tokens.
    std::map<std::string, uint64_t> removals;
    // Bounded hints for sealed ordinals containing only authored local matrices. Gaps are never inferred.
    std::map<uint64_t, std::map<std::string, std::array<double, 16>>> authoredTransforms;
    // Native ids of the paths and attribute names world-state access has used on this stage.
    NameTable names;
    // Ordinals WorldState objects wrote or sealed the stage at, which reads of publication ordinals try first.
    RecentOrdinals recentOrdinals;
    // The writes of WorldState objects by column and prim, and where other writers may have written, which reads of
    // publication ordinals answer from, and the stage input watermarks.
    WriteLedger ledger;
    // Serializes WorldState seals of the stage, so each one's transform journal, stage input record and floor advance
    // follow each other. Acquire it before journal locks, nativeAccess and the ledger's lock; nothing that holds it
    // waits for a lock of the host.
    std::mutex sealMutex;
    // The following are guarded by sealMutex.
    // Native selection of the stage input record prim, kept for the stage's life and released before it closes.
    std::shared_ptr<NativePathQuery> stageInputQuery;
    // Newest ordinal a stage input record write was submitted at, so a later seal of it knows it rewrites one.
    uint64_t stageInputOrdinal = 0;
    // Whether a stage input record write completed, so the record prim exists.
    bool stageInputWritten = false;
    // Native selections of prim lists that WorldState::readCurrentColumns() read, for later reads of the same lists.
    // A native path-list query is not evaluated against the stage, so prims that come and go later read as a fresh
    // query reads them; the queries are released before the stage closes. Bounded as a World State's kept write
    // selections are.
    SelectionCache<NativePathQuery> selections{ 8, 8192, 1024 * 1024 };
};
/**
 * @brief Look up the runtime resources of an open stage.
 * @param[in] stageId Stage identifier.
 * @param[out] instance If not null, receives the native instance, or nullptr if the stage is not open.
 * @return The stage resources, or nullptr if the stage is not open.
 */
std::shared_ptr<ArrayStore> getArrayStore(int64_t stageId, ovstage_instance_t** instance = nullptr);

/**
 * @brief Record layout changes that every access object of a stage must not serve from its cache, and forget the
 * type facts of those pairs and prims.
 * @param[in,out] store Stage resources.
 * @param[in] keys Pairs whose layout changed.
 * @param[in] prims Prims all of whose own layouts changed; their descendants are unaffected.
 */
void noteLayoutChanges(ArrayStore& store,
                       const std::vector<std::pair<std::string, std::string>>& keys,
                       const std::vector<std::string>& prims);

/**
 * @brief Whether a recorded layout change after a revision covers a pair; the caller holds store.typeMutex.
 * @param[in] store Stage resources.
 * @param[in] key Pair to check.
 * @param[in] revision Revision the caller's cache accounts for.
 */
bool layoutChangedAfter(const ArrayStore& store, const std::pair<std::string, std::string>& key, uint64_t revision);
/**
 * @brief Look up the runtime resources of the open stage that owns a native instance.
 * @param[in] instance Native ovstage_instance_t pointer.
 * @return The stage resources, or nullptr if no open stage owns @p instance.
 */
std::shared_ptr<ArrayStore> getArrayStore(const void* instance);

/** @brief What population put in a stage, so a registered population can be applied to it later. */
struct StagePopulation
{
    // Whether the stage was populated from USD; a registered population can only be applied to such a stage.
    bool usdSource = false;
    // Registry keys of the registered populations applied to the stage, in the order they were applied.
    std::vector<std::string> applied;
    // Prims whose applied schemas were edited natively, which a later population restores after it rewrites them.
    std::set<std::string> schemaEdits;
    // Applied-schema sets of schemaEdits that a failed restore may have left rewritten from USD; a later population
    // restores these instead of what the stage then holds.
    std::map<std::string, std::vector<std::string>> pendingSchemas;
    // Whether the last restore of native edits failed, so applying a population applied already retries it.
    bool restorePending = false;
    // Prims and attributes removed natively and not written since, which a later population removes again after it
    // rewrites them from USD.
    std::set<std::string> removedPrims;
    std::set<std::pair<std::string, std::string>> removedAttributes;
};

/**
 * @brief What published reads of a stage need of the simulation registered for it.
 * @details Shared by the registry and the reads in progress, so withdrawing the registration can wait for them.
 */
struct PublishedRecord
{
    /** @brief Held shared by a read of owner, and exclusively by withdrawal, which clears owner. */
    std::shared_mutex mutex;
    /** @brief The world state the simulation publishes through; null once the registration ended. */
    const WorldState* owner = nullptr;
    /** @brief The simulation that marks the threads of its activations; fixed. */
    const void* activationOwner = nullptr;
    /** @brief Where the simulation publishes; fixed. */
    RunPublication publication = RunPublication::eStage;
    /** @brief The run's time mapping, or null before it is recorded; read and replaced with std::atomic_load/store. */
    std::shared_ptr<const std::vector<RunTimeSegment>> timeMapping;
    /** @brief The stage's shared world-state store, for its structure watermark; fixed. */
    std::shared_ptr<ArrayStore> buffers;
};

/** @brief Registry record of one open stage. */
struct StageEntry
{
    std::shared_ptr<ovstage_instance_t> instance;
    ovstage_ordinal_t nextOrdinal = 1;
    // A running simulation owns ordinal assignment; authoring would collide with it.
    bool exclusive = false;
    // The world state that holds exclusive use; null without it.
    const WorldState* exclusiveHolder = nullptr;
    // Access to the simulation registered for the stage, the world state it runs through, and the token of its
    // registration; null without one.
    std::shared_ptr<IRunAccess> runAccess;
    const WorldState* runAccessOwner = nullptr;
    uint64_t runAccessToken = 0;
    // The simulation that marks the threads of its activations over the stage; null without a run access, or for one
    // whose activations are not marked.
    const void* activationOwner = nullptr;
    // What published reads need of the simulation; null without a run access.
    std::shared_ptr<PublishedRecord> published;
    // Identifies the exclusive use that the run access owner took, a new one each time; zero otherwise.
    uint64_t runInputId = 0;
    // Borrowers that still use the native instance; the stage cannot close while any remain.
    size_t borrows = 0;
    std::shared_ptr<ArrayStore> buffers = std::make_shared<ArrayStore>();
    StagePopulation population;
    // Held by an authoring call from its first read of the stage until it seals its ordinal (AuthoringScope).
    std::shared_ptr<std::recursive_mutex> authoring = std::make_shared<std::recursive_mutex>();
};

/**
 * @brief Register a native instance as an open stage and take ownership of it.
 * @param[in] instance Native instance; destroyed with ovstage_destroy_instance() after its last owner releases it.
 * @param[in] nextOrdinal First write ordinal that consumeOrdinal() may return.
 * @param[in] population What population put in the stage.
 * @return The new stage identifier.
 */
int64_t registerInstance(ovstage_instance_t* instance, ovstage_ordinal_t nextOrdinal = 1, StagePopulation population = {});
/** @brief Get what population put in an open stage; no value if it is not open. */
std::optional<StagePopulation> getPopulationState(int64_t stageId);
/** @brief Record a registered population applied to an open stage; does nothing if it is not open. */
void addAppliedPopulation(int64_t stageId, const std::string& key);
/**
 * @brief Record that prims' applied schemas were edited natively.
 * @details Recorded only for a stage populated from USD, whose later population would rewrite them; does nothing if the
 * stage is not open. The new edits replace the prims' pending sets.
 */
void noteSchemaEdits(int64_t stageId, const std::vector<std::string>& paths);
/**
 * @brief Record the outcome of restoring native edits after a population.
 * @details Does nothing if the stage is not open or was not populated from USD.
 * @param[in] stageId Stage identifier.
 * @param[in] failed Whether the restore failed, so a later application retries it.
 * @param[in] schemas Applied-schema sets a later restore writes instead of reading them from the stage; empty unless
 * @p failed.
 */
void noteRestore(int64_t stageId, bool failed, std::map<std::string, std::vector<std::string>> schemas);
/** @brief Record that prims were removed natively, as noteSchemaEdits() records schema edits. */
void notePrimsRemoved(int64_t stageId, const std::vector<std::string>& paths);
/** @brief Record that an attribute of a prim was removed natively, as noteSchemaEdits() records schema edits. */
void noteAttributeRemoved(int64_t stageId, const std::string& path, const std::string& attribute);
/**
 * @brief Forget removals that a native write undoes: of the prims written, and of the attribute written on them.
 * @param[in] stageId Stage identifier.
 * @param[in] paths Prims written, which exist afterwards.
 * @param[in] attribute Attribute written; empty when only the prims were defined.
 */
void noteWritten(int64_t stageId, const std::vector<std::string>& paths, const std::string& attribute);
/**
 * @brief Unregister a stage and transfer its native owner; empty while exclusive use or a borrow prevents close.
 * @param[in] stageId Stage identifier.
 * @param[in,out] released Receives the retained multi-array values of every writer of a closed stage, appended.
 */
std::shared_ptr<ovstage_instance_t> unregisterInstance(
    int64_t stageId, std::vector<isaacsim::common::interfaces::Values::ArrayList>& released);
/** @brief Retain the native instance independently of its public registration; empty if it is not open. */
std::shared_ptr<ovstage_instance_t> retainInstance(int64_t stageId);
/**
 * @brief Look up the native instance of an open stage.
 * @param[in] stageId Stage identifier.
 * @param[in] throwIfInvalid Whether to throw instead of returning nullptr when the stage is not open.
 * @return The native instance, or nullptr if the stage is not open and @p throwIfInvalid is false.
 * @throws std::invalid_argument If the stage is not open and @p throwIfInvalid is true.
 */
ovstage_instance_t* getInstance(int64_t stageId, bool throwIfInvalid = false);

/**
 * @brief Check a prim path string for syntax accepted by OVStage.
 * @param[in] path Path string to check.
 * @return False if @p path is empty, contains a character below 0x20 or one of ``?#<>"|*``, contains ``//``, or ends in
 *         ``/`` (other than the root path); true otherwise. Relative paths are accepted.
 */
bool isValidPathString(const std::string& path);
/**
 * @brief Check that a prim exists at a path of an open stage.
 * @param[in] stageId Stage identifier.
 * @param[in] path Absolute prim path.
 * @param[in] throwIfInvalid Whether to throw instead of returning false.
 * @return True if the stage is open and a prim exists at @p path; the root path always exists. False otherwise when
 *         @p throwIfInvalid is false.
 * @throws std::invalid_argument If @p throwIfInvalid is true and the stage is not open.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p throwIfInvalid is true and isValidPathString()
 *         rejects @p path.
 * @throws isaacsim::common::exceptions::PrimPathError If @p throwIfInvalid is true and @p path is relative or no prim
 *         exists at it.
 */
bool validatePrimAtPath(int64_t stageId, const std::string& path, bool throwIfInvalid = false);
/**
 * @brief Check whether a prim exists at a path of a native instance, reporting a failed lookup.
 * @details Unlike validatePrimAtPath(), a native lookup failure is not taken for a missing prim, for callers that
 * would otherwise act on a prim they could not see.
 * @param[in] instance Native instance.
 * @param[in] path Absolute prim path; the root path always exists.
 * @return True if a prim exists at @p path.
 * @throws isaacsim::common::interfaces::Status If the native lookup fails.
 */
bool primExists(ovstage_instance_t* instance, const std::string& path);

/**
 * @brief Check that a prim exists at a path of a native instance.
 * @param[in] instance Native instance; nullptr is treated as an invalid stage.
 * @param[in] path Absolute prim path.
 * @param[in] throwIfInvalid Whether to throw instead of returning false.
 * @return True if a prim exists at @p path; the root path always exists. False otherwise when @p throwIfInvalid is
 *         false. A native lookup failure counts as a missing prim.
 * @throws std::invalid_argument If @p throwIfInvalid is true and @p instance is nullptr.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p throwIfInvalid is true and isValidPathString()
 *         rejects @p path.
 * @throws isaacsim::common::exceptions::PrimPathError If @p throwIfInvalid is true and @p path is relative or no prim
 *         exists at it.
 */
bool validatePrimAtPath(ovstage_instance_t* instance, const std::string& path, bool throwIfInvalid = false);

/**
 * @brief Check whether a prim exists at each path, with one native read for all of them.
 * @param[in] instance Native stage instance; the caller holds native read access.
 * @param[in] names Name table of the stage of @p instance.
 * @param[in] paths Prim paths.
 * @param[in] query Native query over @p paths, in order, to read with instead of a new one, or null. It is used only
 *            when the native read takes every path, which it does unless a path is invalid or the root.
 * @param[in] validated Whether every path is already known to be a valid absolute prim path, so only the root is
 *            told apart.
 * @return For each path, what validatePrimAtPath(instance, path) returns.
 */
std::vector<bool> primsPresent(ovstage_instance_t* instance,
                               NameTable& names,
                               const std::vector<std::string>& paths,
                               const NativePathQuery* query = nullptr,
                               bool validated = false);

/**
 * @brief Convert a native prim path handle to its path string.
 * @param[in] dict Path dictionary of the stage.
 * @param[in] primPath Native prim path handle.
 * @return The absolute path string, or an empty string if the dictionary cannot resolve @p primPath.
 */
std::string primPathToString(path_dictionary_instance_t* dict, ovx_primpath_t primPath);

/**
 * @brief Reserve the next write ordinal of a stage for an authoring call.
 * @details The returned ordinal is above the stage's current native write floor, so it never reuses an ordinal that
 * another writer has sealed.
 * Reads of publication ordinals count the ordinal as written by a writer outside WorldState.
 * @param[in] stageId Stage identifier.
 * @param[in] withoutRangeHistory Whether the call's writes may be missed by change-range reads, as population updates'
 *            are.
 * @return The reserved ordinal, or 0 if the stage is not open.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be queried or fetched.
 */
ovstage_ordinal_t consumeOrdinal(int64_t stageId, bool withoutRangeHistory = false);

/**
 * @brief Keeps other authors of a stage out, from an authoring call's first read of the stage until it seals its
 * ordinal: a later ordinal sealed first would advance the write floor past the earlier one before it is written, and a
 * write derived from a read would drop another author's change made between them. Exclusive use
 * (WorldState::beginExclusiveUse()) and WorldState::publishExclusive() take it too, so they wait for an author in
 * progress.
 * @details Recursive: setPrimPropertyMetadata() authors through createPrimAttribute() and setPrimAttributeValues(),
 * applyPopulation() through retryNativeEdits(), and publishExclusive() through beginExclusiveUse(), each under its own
 * scope; the outer call reserves no ordinal of its own across the inner ones. Lock order: this scope, then a
 * WorldState's mutex, then the stage registry's. Holds nothing for a stage that is not open.
 */
class AuthoringScope
{
public:
    /** @param[in] stageId Stage identifier. */
    explicit AuthoringScope(int64_t stageId);
    /** @brief Unlocks, then, as the thread's outermost scope, destroys the arrays released under it (ReleasedArrays).
     */
    ~AuthoringScope();
    AuthoringScope(const AuthoringScope&) = delete;
    AuthoringScope& operator=(const AuthoringScope&) = delete;

private:
    std::shared_ptr<std::recursive_mutex> m_mutex;
    std::unique_lock<std::recursive_mutex> m_lock;
};

/**
 * @brief Arrays a WorldState released, whose deleters may run foreign code, such as a Python owner's that needs the
 * interpreter lock. Destroyed on a thread that holds an authoring scope, they are kept until its outermost scope
 * unlocks, since a thread waiting for the scope may hold what the deleters need.
 */
class ReleasedArrays : public std::vector<common::interfaces::Values::ArrayList>
{
public:
    ReleasedArrays() = default;
    /** @param[in] arrays Arrays already released. */
    explicit ReleasedArrays(std::vector<common::interfaces::Values::ArrayList>&& arrays) noexcept;
    ReleasedArrays(const ReleasedArrays&) = delete;
    ReleasedArrays& operator=(const ReleasedArrays&) = delete;
    ReleasedArrays(ReleasedArrays&&) noexcept = default;
    ReleasedArrays& operator=(ReleasedArrays&&) noexcept = default;
    ~ReleasedArrays();
};

/**
 * @brief Raise a stage's structure watermark (ArrayStore::structureWatermark) to an ordinal, before a write at that
 * ordinal that may change a prim's type or applied schemas, or remove it.
 * @param[in] buffers The stage's shared world-state store.
 * @param[in] ordinal Ordinal of the write; one outside the native ordinal range raises nothing.
 */
void raiseStructureWatermark(ArrayStore& buffers, uint64_t ordinal) noexcept;
/**
 * @brief Take exclusive use of a stage, which blocks consumeOrdinal() and closing the stage.
 * @param[in] stageId Stage identifier.
 * @param[in] holder World state that takes it.
 * @return True if exclusive use was taken; false if the stage is not open or is already in exclusive use.
 */
bool acquireExclusive(int64_t stageId, const WorldState* holder);
/**
 * @brief End exclusive use of a stage; does nothing if the stage is not open.
 * @param[in] stageId Stage identifier.
 */
void releaseExclusive(int64_t stageId);
/**
 * @brief Register the run access of a stage.
 * @param[in] stageId Stage identifier.
 * @param[in] owner World state through which the simulation takes exclusive use.
 * @param[in] access Access to register; not null.
 * @param[in] activationOwner Simulation that marks the threads of its activations, or null.
 * @param[in] publication Where the simulation publishes its data.
 * @return The registration token; StatusCode::eInvalidArgument if the stage is not open, or
 * StatusCode::ePreconditionFailed if it already has a run access.
 */
common::interfaces::Result<uint64_t> registerRunAccess(int64_t stageId,
                                                       const WorldState* owner,
                                                       std::shared_ptr<IRunAccess> access,
                                                       const void* activationOwner,
                                                       RunPublication publication);
/**
 * @brief Record the time mapping of the run access that @p token registered.
 * @param[in] stageId Stage identifier.
 * @param[in] token Token that registerRunAccess() returned.
 * @param[in] mapping The run's time mapping, which checkTimeMapping() accepts.
 * @return False, recording nothing, if the run access is no longer registered.
 */
bool recordTimeMapping(int64_t stageId, uint64_t token, std::shared_ptr<const std::vector<RunTimeSegment>> mapping) noexcept;
/**
 * @brief Get what published reads of a stage need of its simulation.
 * @param[in] stageId Stage identifier.
 * @return The record, or null if the stage is not open or has no run access.
 */
std::shared_ptr<PublishedRecord> getPublishedRecord(int64_t stageId);
/**
 * @brief Unregister the run access that @p token registered; does nothing if it is no longer registered.
 * @param[in] stageId Stage identifier.
 * @param[in] token Token that registerRunAccess() returned.
 */
void unregisterRunAccess(int64_t stageId, uint64_t token) noexcept;
/**
 * @brief Unregister the run access that @p owner runs through, since a destroyed owner cannot hold exclusive use.
 * @param[in] stageId Stage identifier.
 * @param[in] owner World state being destroyed.
 */
void unregisterRunAccessOwner(int64_t stageId, const WorldState* owner) noexcept;
/**
 * @brief Get the run access of a stage while the world state that registered it holds exclusive use.
 * @param[in] stageId Stage identifier.
 * @return The access, or null otherwise.
 */
std::shared_ptr<IRunAccess> getRunInput(int64_t stageId);
/**
 * @brief Get the run access of a stage in any state, the simulation that marks its activations, and where it
 * publishes.
 * @param[in] stageId Stage identifier.
 * @return All three, or nulls and RunPublication::eStage if the stage is not open or has no run access.
 */
std::tuple<std::shared_ptr<IRunAccess>, const void*, RunPublication> getRunAccessAndOwner(int64_t stageId);
/**
 * @brief Identify the exclusive use for which getRunInput() returns the run access.
 * @param[in] stageId Stage identifier.
 * @return A new id for each such exclusive use; zero whenever getRunInput() returns null.
 */
uint64_t getRunInputId(int64_t stageId);
/** @brief Keep a stage from closing until releaseBorrow(); false if it is not open. */
bool acquireBorrow(int64_t stageId);
/**
 * @brief Release one borrow taken by acquireBorrow(); does nothing if the stage is not open or has no borrows.
 * @param[in] stageId Stage identifier.
 */
void releaseBorrow(int64_t stageId);
/**
 * @brief Fold the component dimensions of one element into the lanes of its scalar type.
 * @param[in] type Scalar type of the element.
 * @param[in] components First component dimension.
 * @param[in] end End of the component dimensions.
 * @return The element type, whose lanes cover every component.
 * @throws std::runtime_error when the type has no lanes, a dimension is not positive, or the lanes exceed their range.
 */
inline DLDataType foldElementLanes(DLDataType type, const int64_t* components, const int64_t* end)
{
    if (!type.lanes)
    {
        throw std::runtime_error("Invalid OVStage tensor layout");
    }
    for (; components != end; ++components)
    {
        if (*components <= 0 || *components > std::numeric_limits<uint16_t>::max() / type.lanes)
        {
            throw std::runtime_error("OVStage attribute element width is out of range");
        }
        type.lanes = static_cast<uint16_t>(type.lanes * *components);
    }
    return type;
}

/** @brief Recover the attribute element type from scalar DLPack trailing dimensions. */
DLDataType getElementDataType(const DLTensor& tensor);

/**
 * @brief Read the type that the type records of the selected prims declare for an attribute.
 * @details Reads the latest record of each prim, sealed or not. A record holds a type name that findValueType()
 * accepts; prims without one are skipped. The caller excludes native writes of the stage while the read runs.
 * @param[in] instance Native instance.
 * @param[in] query Native selection of the prims.
 * @param[in] attribute Attribute name; one for which hasTypeRecord() is false has no record.
 * @return The declared storage, or no value when no selected prim has a record.
 * @throws std::invalid_argument When the selected prims declare different types or a record names an unknown type.
 * @throws isaacsim::common::interfaces::Status When the native read fails.
 */
std::optional<ValueType> readDeclaredType(ovstage_instance_t* instance,
                                          ovstage_query_handle_t query,
                                          std::string_view attribute);

/**
 * @brief Write the type record of an attribute on the selected prims at an ordinal, without sealing it.
 * @param[in] instance Native instance.
 * @param[in] query Native selection of the prims, which must exist.
 * @param[in] rowCount Number of selected prims.
 * @param[in] attribute Attribute name, for which hasTypeRecord() is true.
 * @param[in] typeName Declared type in OV Sim Data API spelling, as apiTypeName() returns it.
 * @param[in] ordinal Unsealed ordinal to write at.
 * @throws isaacsim::common::interfaces::Status When the native write fails.
 */
void writeTypeRecords(ovstage_instance_t* instance,
                      ovstage_query_handle_t query,
                      size_t rowCount,
                      std::string_view attribute,
                      const std::string& typeName,
                      ovstage_ordinal_t ordinal);

/**
 * @brief Block until an enqueued native operation finishes, then release it.
 * @details Does nothing if the enqueue failed. The completion status of the operation is not reported.
 * @param[in] instance Native instance that enqueued the operation.
 * @param[in] enqueueResult Result of the enqueue call.
 */
void waitAndRelease(ovstage_instance_t* instance, ovstage_enqueue_result_t enqueueResult);

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
