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

#include "UsdHelpers.hpp"

#include "NameTable.hpp"
#include "ValueTypes.hpp"
#include "WorldStateNative.hpp"
#include "WorldStateRows.hpp"

#include <dlpack/dlpack.h>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovstage/ovstage_api/ovstage_api_utils.h>
#include <ovx/path_dictionary/path_dictionary_types.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>
#include <ovx/string_types.h>
#include <ovx/types.h>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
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

namespace
{
int64_t g_stageId = 1;
std::mutex g_stageMutex;
// Explicit close owns SDK teardown. Abandoned stages must not call into the SDK from global
// destructors, after its plugins or runtime may already have shut down.
std::unordered_map<int64_t, StageEntry>& g_stageCache = *new std::unordered_map<int64_t, StageEntry>();
// Ids of the exclusive uses that run a registered simulation; guarded by g_stageMutex.
uint64_t g_lastRunInputId = 0;
// Tokens of run access registrations; guarded by g_stageMutex.
uint64_t g_lastRunAccessToken = 0;
} // namespace

int64_t registerInstance(ovstage_instance_t* instance, ovstage_ordinal_t nextOrdinal, StagePopulation population)
{
    std::shared_ptr<ovstage_instance_t> owner(instance, ovstage_destroy_instance);
    StageEntry entry;
    entry.instance = owner;
    entry.nextOrdinal = nextOrdinal;
    // Started as the stage opens, so the ledger keeps every later record, such as of populations before any WorldState
    // exists; ordinals sealed so far, below the first one authoring takes, such as an import's population, are
    // untracked.
    entry.buffers->ledger.start(static_cast<uint64_t>(nextOrdinal - 1));
    entry.population = std::move(population);
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const int64_t stageId = g_stageId++;
    g_stageCache.emplace(stageId, std::move(entry));
    return stageId;
}

std::optional<StagePopulation> getPopulationState(int64_t stageId)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto found = g_stageCache.find(stageId);
    return found == g_stageCache.end() ? std::nullopt : std::optional<StagePopulation>(found->second.population);
}

namespace
{

/** @brief Change the population state of a stage populated from USD under the registry lock. */
template <class Change>
void changePopulationState(int64_t stageId, Change&& change)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    if (const auto found = g_stageCache.find(stageId); found != g_stageCache.end() && found->second.population.usdSource)
    {
        change(found->second.population);
    }
}

} // namespace

void noteSchemaEdits(int64_t stageId, const std::vector<std::string>& paths)
{
    changePopulationState(stageId,
                          [&](StagePopulation& state)
                          {
                              state.schemaEdits.insert(paths.begin(), paths.end());
                              for (const auto& path : paths)
                              {
                                  state.pendingSchemas.erase(path);
                              }
                          });
}

void noteRestore(int64_t stageId, bool failed, std::map<std::string, std::vector<std::string>> schemas)
{
    changePopulationState(stageId,
                          [&](StagePopulation& state)
                          {
                              state.restorePending = failed;
                              state.pendingSchemas = std::move(schemas);
                          });
}

void notePrimsRemoved(int64_t stageId, const std::vector<std::string>& paths)
{
    changePopulationState(
        stageId,
        [&](StagePopulation& state)
        {
            state.removedPrims.insert(paths.begin(), paths.end());
            // A prim defined again later starts without the removed prim's schemas, as do its descendants.
            const auto removed = [&](const std::string& pending)
            {
                return std::any_of(paths.begin(), paths.end(),
                                   [&](const std::string& path)
                                   { return pending == path || path == "/" || pending.rfind(path + "/", 0) == 0; });
            };
            for (auto pending = state.pendingSchemas.begin(); pending != state.pendingSchemas.end();)
            {
                pending = removed(pending->first) ? state.pendingSchemas.erase(pending) : std::next(pending);
            }
        });
}

void noteAttributeRemoved(int64_t stageId, const std::string& path, const std::string& attribute)
{
    changePopulationState(stageId, [&](StagePopulation& state) { state.removedAttributes.emplace(path, attribute); });
}

void noteWritten(int64_t stageId, const std::vector<std::string>& paths, const std::string& attribute)
{
    changePopulationState(stageId,
                          [&](StagePopulation& state)
                          {
                              if (state.removedPrims.empty() && state.removedAttributes.empty())
                              {
                                  return;
                              }
                              for (const auto& path : paths)
                              {
                                  state.removedPrims.erase(path);
                                  if (!attribute.empty())
                                  {
                                      state.removedAttributes.erase({ path, attribute });
                                  }
                              }
                          });
}

void addAppliedPopulation(int64_t stageId, const std::string& key)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    if (const auto found = g_stageCache.find(stageId); found != g_stageCache.end())
    {
        found->second.population.applied.push_back(key);
    }
}

std::shared_ptr<ArrayStore> getArrayStore(int64_t stageId, ovstage_instance_t** instance)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto found = g_stageCache.find(stageId);
    if (instance)
    {
        *instance = found == g_stageCache.end() ? nullptr : found->second.instance.get();
    }
    return found == g_stageCache.end() ? nullptr : found->second.buffers;
}

namespace
{

// Bounds the per-stage change record; a long-running stage that keeps creating and removing prims clears it instead.
constexpr size_t g_kLayoutChangeLimit = 4096;

} // namespace

void noteLayoutChanges(ArrayStore& store,
                       const std::vector<std::pair<std::string, std::string>>& keys,
                       const std::vector<std::string>& prims)
{
    std::lock_guard<std::mutex> lock(store.typeMutex);
    const auto revision = ++store.layoutRevision;
    if (store.layoutChanges.size() + store.primChanges.size() + keys.size() + prims.size() > g_kLayoutChangeLimit)
    {
        store.layoutChanges.clear();
        store.primChanges.clear();
        store.clearedRevision = revision;
    }
    else
    {
        for (const auto& key : keys)
        {
            store.layoutChanges[key] = revision;
        }
        for (const auto& prim : prims)
        {
            store.primChanges[prim] = revision;
        }
    }
    for (const auto& key : keys)
    {
        store.textArrays.erase(key);
    }
    for (const auto& prim : prims)
    {
        // Keys sort by path first, so a prim's own keys are one contiguous range. Removing a prim leaves its
        // descendants, and their facts, in place.
        for (auto it = store.textArrays.lower_bound({ prim, std::string() });
             it != store.textArrays.end() && it->first.first == prim;)
        {
            it = store.textArrays.erase(it);
        }
    }
}

bool layoutChangedAfter(const ArrayStore& store, const std::pair<std::string, std::string>& key, uint64_t revision)
{
    if (revision < store.clearedRevision)
    {
        return true;
    }
    const auto found = store.layoutChanges.find(key);
    if (found != store.layoutChanges.end() && found->second > revision)
    {
        return true;
    }
    const auto prim = store.primChanges.find(key.first);
    return prim != store.primChanges.end() && prim->second > revision;
}

std::shared_ptr<ArrayStore> getArrayStore(const void* instance)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    for (const auto& [id, entry] : g_stageCache)
    {
        if (entry.instance.get() == instance)
        {
            return entry.buffers;
        }
    }
    return {};
}

namespace
{
/** @brief End published reads of a withdrawn registration: wait for those in progress, then refuse new ones. */
void withdraw(const std::shared_ptr<PublishedRecord>& record) noexcept
{
    if (record)
    {
        std::unique_lock<std::shared_mutex> lock(record->mutex);
        record->owner = nullptr;
    }
}
} // namespace

std::shared_ptr<ovstage_instance_t> unregisterInstance(
    int64_t stageId, std::vector<isaacsim::common::interfaces::Values::ArrayList>& released)
{
    std::shared_ptr<ArrayStore> buffers;
    std::shared_ptr<ovstage_instance_t> instance;
    // A simulation's run access may outlive the stage; release it, and end its published reads, outside the lock.
    std::shared_ptr<IRunAccess> runAccess;
    std::shared_ptr<PublishedRecord> published;
    {
        std::lock_guard<std::mutex> lock(g_stageMutex);
        if (auto it = g_stageCache.find(stageId);
            it != g_stageCache.end() && !it->second.exclusive && it->second.borrows == 0)
        {
            instance = std::move(it->second.instance);
            buffers = std::move(it->second.buffers);
            runAccess = std::move(it->second.runAccess);
            published = std::move(it->second.published);
            g_stageCache.erase(it);
        }
    }
    withdraw(published);
    // Hand foreign allocations to the caller, which releases them without the stage registry lock.
    if (buffers)
    {
        {
            // Its native query must not outlive the instance, which the caller destroys.
            std::lock_guard<std::mutex> sealLock(buffers->sealMutex);
            buffers->stageInputQuery.reset();
        }
        // Neither must the kept selections, and none is kept afterwards. A reader that still holds one reads the stage
        // its owner closed, which owners must not let borrowers do.
        static_cast<void>(buffers->selections.close());
        std::lock_guard<std::mutex> lock(buffers->mutex);
        for (auto& [key, history] : buffers->entries)
        {
            for (auto& entry : history)
            {
                if (entry.value)
                {
                    released.push_back(std::move(*entry.value));
                }
            }
        }
        buffers->entries.clear();
    }
    return instance;
}

std::shared_ptr<ovstage_instance_t> retainInstance(int64_t stageId)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto found = g_stageCache.find(stageId);
    return found == g_stageCache.end() ? nullptr : found->second.instance;
}

ovstage_instance_t* getInstance(int64_t stageId, bool throwIfInvalid)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    if (auto it = g_stageCache.find(stageId); it != g_stageCache.end())
    {
        return it->second.instance.get();
    }
    if (throwIfInvalid)
    {
        throw std::invalid_argument("Invalid stage ID (" + std::to_string(stageId) + ")");
    }
    return nullptr;
}

bool isValidPathString(const std::string& path)
{
    if (path.empty())
    {
        return false;
    }
    for (unsigned char c : path)
    {
        if (c < 0x20 || c == '?' || c == '#' || c == '<' || c == '>' || c == '"' || c == '|' || c == '*')
        {
            return false;
        }
    }
    if (path.size() > 1 && path.back() == '/')
    {
        return false;
    }
    if (path.find("//") != std::string::npos)
    {
        return false;
    }
    return true;
}

bool validatePrimAtPath(int64_t stageId, const std::string& path, bool throwIfInvalid)
{
    ovstage_instance_t* instance = getInstance(stageId, throwIfInvalid);
    if (!instance)
    {
        return false;
    }
    return validatePrimAtPath(instance, path, throwIfInvalid);
}

bool primExists(ovstage_instance_t* instance, const std::string& path)
{
    if (path == "/")
    {
        return true;
    }
    // Explicit path queries retain absent paths. Read the derived structural metadata to distinguish them
    // without filtering the whole scene. Unlike usd-prim-type, usd-path exists even on untyped prims and
    // reflects current structural edits before their publication ordinal is sealed.
    NativePathQuery query(instance, std::vector<std::string>{ path });
    RetainedRead read(instance);
    const auto token = internToken(instance, g_kPathAttribute);
    ovstage_ordinal_range_t range{};
    range.end_ordinal = std::numeric_limits<ovstage_ordinal_t>::max();
    complete(instance, ovstage_read_attributes(instance, query.handle(), &token, 1, range, read.getHandleSlot()),
             "Read prim existence", true);
    bool found = false;
    // native column: prim existence
    while (const auto* group = read.next())
    {
        if (group->is_delete)
        {
            continue;
        }
        for (size_t row = 0; row < group->prims.count; ++row)
        {
            if (rowPresent(*group, row))
            {
                found = true;
                break;
            }
        }
        if (found)
        {
            break;
        }
    }
    return found;
}

bool validatePrimAtPath(ovstage_instance_t* instance, const std::string& path, bool throwIfInvalid)
{
    if (!instance)
    {
        if (throwIfInvalid)
        {
            throw std::invalid_argument("Invalid stage");
        }
        return false;
    }
    if (!isValidPathString(path))
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::PrimPathStringError(path);
        }
        return false;
    }
    if (path[0] != '/')
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::PrimPathError(path);
        }
        return false;
    }
    if (path == "/")
    {
        return true;
    }

    bool found = false;
    try
    {
        found = primExists(instance, path);
    }
    catch (const interfaces::Status&)
    {
        // Keep native lookup failures within the existing bool/PrimPathError validation interface.
    }
    if (throwIfInvalid && !found)
    {
        throw isaacsim::common::exceptions::PrimPathError(path);
    }
    return found;
}

std::vector<bool> primsPresent(ovstage_instance_t* instance,
                               NameTable& names,
                               const std::vector<std::string>& paths,
                               const NativePathQuery* query,
                               bool validated)
{
    std::vector<bool> present(paths.size(), false);
    if (!instance)
    {
        return present;
    }
    // Query only the paths a native path list accepts; the others, and the root, are decided as validatePrimAtPath
    // decides them.
    std::vector<size_t> index;
    index.reserve(paths.size());
    for (size_t i = 0; i < paths.size(); ++i)
    {
        const auto& path = paths[i];
        if (!validated && (!isValidPathString(path) || path[0] != '/'))
        {
            continue;
        }
        if (path == "/")
        {
            present[i] = true;
            continue;
        }
        index.push_back(i);
    }
    if (index.empty())
    {
        return present;
    }
    // The listed paths are the given ones unless some are not listed, which is rare, so only then are they copied.
    std::vector<std::string> some;
    if (index.size() != paths.size())
    {
        some.reserve(index.size());
        for (const auto i : index)
        {
            some.push_back(paths[i]);
        }
    }
    const auto& listed = some.empty() ? paths : some;
    // Outside the fallback below: a table of another stage is a caller error, not a path this stage cannot read.
    const auto token = names.token(ovstage_get_path_dictionary(instance), g_kPathAttribute);
    try
    {
        // The given query lists the paths in order, so its rows map to them only when every path is listed.
        std::optional<NativePathQuery> owned;
        if (!query || listed.size() != paths.size())
        {
            query = &owned.emplace(instance, names, listed);
        }
        RetainedRead read(instance);
        ovstage_ordinal_range_t range{};
        range.end_ordinal = std::numeric_limits<ovstage_ordinal_t>::max();
        complete(instance, ovstage_read_attributes(instance, query->handle(), &token, 1, range, read.getHandleSlot()),
                 "Read prim existence", true);
        auto* dictionary = ovstage_get_path_dictionary(instance);
        // Positions of each listed path's prim, for groups that list prims through another path list.
        const std::unordered_map<ovx_primpath_t, std::vector<size_t>>* positions = nullptr;
        std::unordered_map<ovx_primpath_t, std::vector<size_t>> computed;
        std::vector<ovx_primpath_t> rows;
        // native column: prim existence
        while (const auto* group = read.next())
        {
            if (group->is_delete)
            {
                continue;
            }
            if (group->prims.list == query->list())
            {
                // The group's rows index the query's own list, which holds the listed paths in order.
                for (size_t row = 0; row < group->prims.count; ++row)
                {
                    const size_t position = isaacsim::common::ovstage::primListIndex(group->prims, row);
                    if (position < index.size() && rowPresent(*group, row))
                    {
                        present[index[position]] = true;
                    }
                }
                continue;
            }
            if (!positions)
            {
                positions = query->positions();
            }
            if (!positions)
            {
                // A query not created from a name table does not know its prims' ids.
                const auto ids = names.paths(dictionary, listed);
                for (size_t position = 0; position < ids.size(); ++position)
                {
                    computed[ids[position]].push_back(position);
                }
                positions = &computed;
            }
            if (!isaacsim::common::ovstage::listPrims(dictionary, group->prims, rows))
            {
                throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Cannot list a read group's prims", {} };
            }
            for (size_t row = 0; row < rows.size(); ++row)
            {
                const auto found = positions->find(rows[row]);
                if (found == positions->end() || !rowPresent(*group, row))
                {
                    continue;
                }
                for (const auto position : found->second)
                {
                    present[index[position]] = true;
                }
            }
        }
    }
    catch (const interfaces::Status&)
    {
        // Decide each path alone, as validatePrimAtPath does when the native lookup fails.
        for (size_t position = 0; position < listed.size(); ++position)
        {
            present[index[position]] = validatePrimAtPath(instance, listed[position]);
        }
    }
    return present;
}

std::string primPathToString(path_dictionary_instance_t* dict, ovx_primpath_t primPath)
{
    std::vector<ovx_token_t> tokenBuffer(64);
    ovx_token_t* tokensForPath = nullptr;
    size_t numTokensForPath = 0;
    size_t numProcessed = 0;
    if (path_dictionary_get_tokens_from_paths(dict, &primPath, 1, tokenBuffer.data(), tokenBuffer.size(),
                                              &tokensForPath, &numTokensForPath, &numProcessed)
                .status != OVX_API_SUCCESS ||
        numProcessed != 1)
    {
        return {};
    }

    std::string result;
    for (size_t j = 0; j < numTokensForPath; ++j)
    {
        ovx_string_t name{};
        if (path_dictionary_get_strings_from_tokens(dict, &tokensForPath[j], 1, &name).status == OVX_API_SUCCESS &&
            name.ptr)
        {
            result += '/';
            result.append(name.ptr, name.length);
        }
    }
    return result;
}

namespace
{
/** @brief Authoring scopes the thread holds, of any stage. */
thread_local int g_authoringDepth = 0;
/** @brief Arrays released while the thread held an authoring scope, destroyed when its outermost scope unlocks. */
thread_local std::vector<common::interfaces::Values::ArrayList> g_releasedUnderAuthoring;
} // namespace

AuthoringScope::AuthoringScope(int64_t stageId)
{
    {
        std::lock_guard<std::mutex> lock(g_stageMutex);
        if (auto it = g_stageCache.find(stageId); it != g_stageCache.end())
        {
            m_mutex = it->second.authoring;
        }
    }
    if (m_mutex)
    {
        m_lock = std::unique_lock<std::recursive_mutex>(*m_mutex);
        ++g_authoringDepth;
    }
}

AuthoringScope::~AuthoringScope()
{
    if (!m_lock.owns_lock())
    {
        return;
    }
    m_lock.unlock();
    if (--g_authoringDepth == 0)
    {
        // Destroyed here, with no scope held, so their deleters cannot hold up a thread that waits for one.
        const auto released = std::move(g_releasedUnderAuthoring);
        g_releasedUnderAuthoring.clear();
    }
}

ReleasedArrays::ReleasedArrays(std::vector<common::interfaces::Values::ArrayList>&& arrays) noexcept
    : std::vector<common::interfaces::Values::ArrayList>(std::move(arrays))
{
}

ReleasedArrays::~ReleasedArrays()
{
    if (g_authoringDepth > 0)
    {
        std::move(begin(), end(), std::back_inserter(g_releasedUnderAuthoring));
    }
}

ovstage_ordinal_t consumeOrdinal(int64_t stageId, bool withoutRangeHistory)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    auto it = g_stageCache.find(stageId);
    if (it == g_stageCache.end())
    {
        return 0;
    }
    if (it->second.buffers->publicationBlocked.load())
    {
        throw std::logic_error("The stage must be reloaded after a failed batch publication");
    }
    if (it->second.exclusive)
    {
        throw std::logic_error("Stage " + std::to_string(stageId) +
                               " is in use by a running simulation; author it before the simulation starts");
    }

    // OVStage can have serialized writers outside Foundation (for example a
    // physics backend publishing simulation output). Reconcile our cached next
    // ordinal with the stage's global floor before every Foundation write so we
    // never reuse an ordinal another writer has already sealed.
    ovstage_ordinal_query_handle_t query = OVSTAGE_INVALID_ORDINAL_QUERY_HANDLE;
    const ovstage_enqueue_result_t enqueue = ovstage_get_attribute_write_floor(it->second.instance.get(), {}, &query);
    if (enqueue.status != OVSTAGE_OK || query == OVSTAGE_INVALID_ORDINAL_QUERY_HANDLE)
    {
        throw std::runtime_error("Unable to query the OVStage write floor");
    }

    ovstage_ordinal_t floor = 0;
    const ovstage_api_status_t fetchStatus =
        ovstage_fetch_ordinal(it->second.instance.get(), query, OVSTAGE_TIMEOUT_INFINITE, &floor);
    waitAndRelease(it->second.instance.get(), enqueue);
    waitAndRelease(it->second.instance.get(), ovstage_release_ordinal_query(it->second.instance.get(), query));
    if (fetchStatus != OVSTAGE_OK || floor == std::numeric_limits<ovstage_ordinal_t>::max())
    {
        throw std::runtime_error("Unable to fetch a usable OVStage write floor");
    }

    it->second.nextOrdinal = std::max(it->second.nextOrdinal, floor + 1);
    // Authoring writes are not WorldState writes, so reads of publication ordinals must not take their prims' values
    // as older. Recorded before the caller's native seal, so a reader that finds the floor past it finds the record.
    it->second.buffers->ledger.recordAuthoring(
        static_cast<uint64_t>(floor), static_cast<uint64_t>(it->second.nextOrdinal), withoutRangeHistory);
    // Authoring may change types, applied schemas or prims, and its seal may fail; raised before the caller writes.
    raiseStructureWatermark(*it->second.buffers, static_cast<uint64_t>(it->second.nextOrdinal));
    return it->second.nextOrdinal++;
}

void raiseStructureWatermark(ArrayStore& buffers, uint64_t ordinal) noexcept
{
    if (ordinal > static_cast<uint64_t>(std::numeric_limits<ovstage_ordinal_t>::max()))
    {
        return;
    }
    // The ordering readers rely on comes from the locks that order a writer and its seal (see ArrayStore); a max that
    // never lowers is all the value needs.
    uint64_t current = buffers.structureWatermark.load(std::memory_order_relaxed);
    while (current < ordinal &&
           !buffers.structureWatermark.compare_exchange_weak(current, ordinal, std::memory_order_relaxed))
    {
    }
}

bool acquireExclusive(int64_t stageId, const WorldState* holder)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    auto it = g_stageCache.find(stageId);
    if (it == g_stageCache.end() || it->second.exclusive)
    {
        return false;
    }
    it->second.exclusive = true;
    it->second.exclusiveHolder = holder;
    it->second.runInputId = it->second.runAccess && it->second.runAccessOwner == holder ? ++g_lastRunInputId : 0;
    return true;
}

void releaseExclusive(int64_t stageId)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    if (auto it = g_stageCache.find(stageId); it != g_stageCache.end())
    {
        it->second.exclusive = false;
        it->second.exclusiveHolder = nullptr;
        it->second.runInputId = 0;
    }
}

interfaces::Result<uint64_t> registerRunAccess(int64_t stageId,
                                               const WorldState* owner,
                                               std::shared_ptr<IRunAccess> access,
                                               const void* activationOwner,
                                               RunPublication publication)
{
    auto published = std::make_shared<PublishedRecord>();
    published->owner = owner;
    published->activationOwner = activationOwner;
    published->publication = publication;
    std::lock_guard<std::mutex> lock(g_stageMutex);
    auto it = g_stageCache.find(stageId);
    if (it == g_stageCache.end())
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument, "Stage " + std::to_string(stageId) + " is not open", {} });
    }
    auto& entry = it->second;
    published->buffers = entry.buffers;
    if (entry.runAccess)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::ePreconditionFailed,
                                "Stage " + std::to_string(stageId) + " already has a simulation; close it first",
                                {} });
    }
    entry.runAccess = std::move(access);
    entry.runAccessOwner = owner;
    entry.runAccessToken = ++g_lastRunAccessToken;
    entry.activationOwner = activationOwner;
    entry.published = std::move(published);
    if (entry.exclusive && entry.exclusiveHolder == owner)
    {
        entry.runInputId = ++g_lastRunInputId;
    }
    return entry.runAccessToken;
}

bool recordTimeMapping(int64_t stageId, uint64_t token, std::shared_ptr<const std::vector<RunTimeSegment>> mapping) noexcept
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto it = g_stageCache.find(stageId);
    if (it == g_stageCache.end() || it->second.runAccessToken != token)
    {
        return false;
    }
    std::atomic_store(&it->second.published->timeMapping, std::move(mapping));
    return true;
}

std::shared_ptr<PublishedRecord> getPublishedRecord(int64_t stageId)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto it = g_stageCache.find(stageId);
    return it == g_stageCache.end() ? nullptr : it->second.published;
}

namespace
{
/** @brief A registration taken out of the registry, which the caller releases and withdraws outside the lock. */
struct TakenRunAccess
{
    std::shared_ptr<IRunAccess> access;
    std::shared_ptr<PublishedRecord> published;
};

/** @brief Take the run access of a stage's entry out of the registry. */
TakenRunAccess takeRunAccess(StageEntry& entry)
{
    entry.runAccessOwner = nullptr;
    entry.runAccessToken = 0;
    entry.activationOwner = nullptr;
    entry.runInputId = 0;
    return { std::move(entry.runAccess), std::move(entry.published) };
}
} // namespace

void unregisterRunAccess(int64_t stageId, uint64_t token) noexcept
{
    // Release the access, and wait for published reads, outside the lock, since the access may own anything its
    // simulation holds.
    TakenRunAccess released;
    {
        std::lock_guard<std::mutex> lock(g_stageMutex);
        if (auto it = g_stageCache.find(stageId); it != g_stageCache.end() && it->second.runAccessToken == token)
        {
            released = takeRunAccess(it->second);
        }
    }
    withdraw(released.published);
}

void unregisterRunAccessOwner(int64_t stageId, const WorldState* owner) noexcept
{
    TakenRunAccess released;
    {
        std::lock_guard<std::mutex> lock(g_stageMutex);
        if (auto it = g_stageCache.find(stageId);
            it != g_stageCache.end() && it->second.runAccess && it->second.runAccessOwner == owner)
        {
            released = takeRunAccess(it->second);
        }
    }
    withdraw(released.published);
}

std::shared_ptr<IRunAccess> getRunInput(int64_t stageId)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto it = g_stageCache.find(stageId);
    return it == g_stageCache.end() || it->second.runInputId == 0 ? nullptr : it->second.runAccess;
}

std::tuple<std::shared_ptr<IRunAccess>, const void*, RunPublication> getRunAccessAndOwner(int64_t stageId)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto it = g_stageCache.find(stageId);
    if (it == g_stageCache.end() || !it->second.published)
    {
        return { nullptr, nullptr, RunPublication::eStage };
    }
    return { it->second.runAccess, it->second.activationOwner, it->second.published->publication };
}

uint64_t getRunInputId(int64_t stageId)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto it = g_stageCache.find(stageId);
    return it == g_stageCache.end() ? 0 : it->second.runInputId;
}

bool acquireBorrow(int64_t stageId)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    auto it = g_stageCache.find(stageId);
    if (it == g_stageCache.end())
    {
        return false;
    }
    ++it->second.borrows;
    return true;
}

void releaseBorrow(int64_t stageId)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    if (auto it = g_stageCache.find(stageId); it != g_stageCache.end() && it->second.borrows > 0)
    {
        --it->second.borrows;
    }
}

DLDataType getElementDataType(const DLTensor& tensor)
{
    DLDataType type = tensor.dtype;
    if (tensor.ndim < 1 || !tensor.shape || !type.lanes)
    {
        throw std::runtime_error("Invalid OVStage tensor layout");
    }
    return foldElementLanes(type, tensor.shape + 1, tensor.shape + tensor.ndim);
}

void waitAndRelease(ovstage_instance_t* instance, ovstage_enqueue_result_t enqueueResult)
{
    if (enqueueResult.status == OVSTAGE_OK)
    {
        ovstage_wait_op(instance, enqueueResult.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
        ovstage_release_op(instance, enqueueResult.op_index);
    }
}

std::optional<ValueType> readDeclaredType(ovstage_instance_t* instance,
                                          ovstage_query_handle_t query,
                                          std::string_view attribute)
{
    if (!hasTypeRecord(attribute))
    {
        return std::nullopt;
    }
    auto* dictionary = ovstage_get_path_dictionary(instance);
    const auto recordName = typeRecordName(attribute);
    const auto token = internToken(instance, recordName);
    ovstage_ordinal_range_t range{};
    range.end_ordinal = std::numeric_limits<ovstage_ordinal_t>::max();
    RetainedRead read(instance);
    complete(instance, ovstage_read_attributes(instance, query, &token, 1, range, read.getHandleSlot()),
             "Read attribute type records", true);
    std::optional<std::string> declaredName;
    std::optional<ValueType> declared;
    // native column: type records
    while (const auto* group = read.next())
    {
        if (group->is_delete || !group->data.tensors || !group->data.tensor_count)
        {
            continue;
        }
        for (size_t row = 0; row < group->prims.count; ++row)
        {
            if (!rowPresent(*group, row))
            {
                continue;
            }
            const auto value = decodeTextRow(dictionary, valueRow(*group, row), group->semantic, false, recordName);
            const auto* name = std::get_if<std::string>(&value);
            if (!name || (declaredName && *declaredName == *name))
            {
                continue;
            }
            if (declaredName)
            {
                throw std::invalid_argument("Attribute '" + std::string(attribute) +
                                            "' has incompatible types in the selected batch");
            }
            declared = findValueType(*name);
            if (!declared)
            {
                throw std::invalid_argument("Attribute '" + std::string(attribute) + "' declares unknown type '" +
                                            *name + "'");
            }
            declaredName = *name;
        }
    }
    return declared;
}

void writeTypeRecords(ovstage_instance_t* instance,
                      ovstage_query_handle_t query,
                      size_t rowCount,
                      std::string_view attribute,
                      const std::string& typeName,
                      ovstage_ordinal_t ordinal)
{
    std::vector<uint32_t> indices(rowCount);
    std::iota(indices.begin(), indices.end(), 0U);
    auto rows =
        TextWriteRows::create(ovstage_get_path_dictionary(instance),
                              common::interfaces::Values(common::interfaces::Values::StringList(rowCount, typeName)),
                              indices, OVSTAGE_SEMANTIC_TOKEN_ID, false);
    if (!rows)
    {
        throw std::move(rows.getError());
    }
    const auto recordName = typeRecordName(attribute);
    const ovx_token_or_string_t name{ OVX_INVALID_TOKEN, { recordName.data(), recordName.size() } };
    complete(instance,
             ovstage_write_attribute(instance, query, name, ordinal, rows.getValue()->data(), OVSTAGE_PRIM_MODE_UPSERT),
             "Write attribute type records");
}

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
