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
#include <isaacsim/usd/ovstage/Export.h>

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

/// @cond INTERNAL
namespace details
{

/**
 * @brief An engine write that a context filed during a run, which physics applies before its next step (RunCommands).
 */
struct RunCommand
{
    /** @brief The filer's command: selection, values and the engine they were prepared for. The journal never reads it.
     */
    std::shared_ptr<void> payload;
    /** @brief The attribute name, for failure counts and warnings. */
    std::string name;
    /**
     * @brief Coalescing key, which names the attribute and the exact selection, as a path list in order with the
     * values' dtype and shape; empty for a command that is never coalesced, such as one whose values select the bodies
     * an action applies to. A command whose key matches a pending one supersedes it, so only the later one is applied,
     * unless a barrier was filed after that one, or, for a pending command that is not a force, a force was. One-step
     * forces take this rule too: a later force of the same key replaces the pending one rather than adding to it.
     * Commands of different keys are all applied in filing order, so forces on selections that only partly overlap,
     * or on one link through a rigid-body view and an articulation view, add up in the engines that add forces. A
     * superseding command moves to the end, which assumes that each keyed setter overwrites what it names independently
     * of other attributes; a command whose effect gates the writes after it is a barrier, so no write moves across it.
     * On PhysX Direct GPU scenes an articulation's state after a superseded sequence equals the live sequence's to
     * float rounding, not bit for bit. A command whose values only the engine refuses, when it applies them, still
     * supersedes the pending command of its key, which is then lost.
     */
    std::string key;
    /** @brief When set, whether a pending command with an equal key names the same data, for a key that is a digest. */
    std::function<bool(const void* pendingPayload)> sameKey;
    /**
     * @brief A one-step force, which the engine accumulates until its next integrating step: a state command filed
     * before it is not superseded across it, since the force used the state at its point.
     */
    bool force = false;
    /**
     * @brief A command that changes how the engine takes the writes after it, such as enabling or disabling a body's
     * simulation (`disable-simulations`): no pending command is superseded across it. A barrier has no key.
     */
    bool barrier = false;
    /** @brief The attachment generation the command was prepared against; set by RunCommands::tryAppend(). */
    uint64_t generation = 0;
};

/** @brief Outcome of RunCommands::tryAppend(). */
enum class RunCommandAppend
{
    eAppended, ///< Filed: physics applies it before its next step.
    eClosed, ///< The run ended: nothing was filed, and the write takes the path it takes after a run.
    eUnbound, ///< No physics attachment is bound: nothing was filed.
    eStale, ///< The binding changed since the command was prepared: nothing was filed.
};

/** @brief A snapshot of a journal's state (RunCommands::binding()). */
struct RunCommandsBinding
{
    /** @brief The run has not ended. */
    bool open = true;
    /** @brief A physics attachment is bound, so engine writes are filed. */
    bool bound = false;
    /**
     * @brief Physics attached but its binding was refused (another attachment is bound, or it reports no simulation):
     * engine writes are refused for the rest of the run.
     */
    bool refused = false;
    /** @brief The bound attachment's generation. */
    uint64_t generation = 0;
    /** @brief The bound attachment's simulation identifier (isaacsim::physics::registration::SimulationId::id). */
    uint64_t simulationId = 0;
    /** @brief The name of the bound attachment's engine. */
    std::string engine;
};

/** @brief Counters of a journal. */
struct RunCommandsStatistics
{
    uint64_t pending = 0; ///< Commands waiting for physics.
    uint64_t filed = 0; ///< Writes accepted, coalesced ones included.
    uint64_t coalesced = 0; ///< Writes that superseded a pending command.
    uint64_t applied = 0; ///< Commands physics applied.
    uint64_t failed = 0; ///< Commands whose apply failed, partial ones included.
    uint64_t failedPossiblyPartial = 0; ///< Failed batches the engine may have applied in part.
    uint64_t droppedAtRunEnd = 0; ///< Pending commands when the run ended.
    uint64_t droppedAtDetach = 0; ///< Pending commands when the bound attachment detached, or prepared for another.
    /** @brief Failed commands by attribute name and status code. */
    std::map<std::pair<std::string, int>, uint64_t> failures;
};

/**
 * @brief The command journal of one run: the engine writes that contexts file while the run is in progress, which the
 * physics participant bound to it applies, in filing order, before each of its steps.
 * @details A run creates it, exposes it through its stage's run access (IRunAccess::runCommands()) from its first
 * start, and closes it at its terminal transition (stop or failure). Physics binds one attachment to it, right after
 * the attachment, with the engine's simulation identifier; a journal never rebinds. Every method is one critical
 * section under the journal's own lock, a leaf: no method takes another lock, waits, calls into an engine or destroys a
 * payload under it. Payloads that a method removes are returned, or kept until releaseRetired(), so the caller destroys
 * them outside every lock.
 */
class ISAACSIM_USD_OVSTAGE_API RunCommands
{
public:
    RunCommands();
    ~RunCommands();
    RunCommands(const RunCommands&) = delete;
    RunCommands& operator=(const RunCommands&) = delete;

    /** @brief A snapshot of the journal's state, which a filer reads before it prepares a write. */
    RunCommandsBinding binding() const;

    /**
     * @brief Files a command, unless the run ended, no attachment is bound or the binding is not @p generation.
     * @details On eAppended the command is moved into the journal, and a command it superseded is handed over in
     * @p released. Otherwise @p command is left as it was.
     * @param[in,out] command The command.
     * @param[in] generation The attachment generation the command was prepared against (binding()).
     * @param[out] released The payload of a command this one superseded, for the caller to destroy outside every lock.
     * @return The outcome.
     */
    RunCommandAppend tryAppend(RunCommand& command, uint64_t generation, std::shared_ptr<void>& released);

    /**
     * @brief Binds a physics attachment, unless one is bound already or was, or the run ended.
     * @param[in] owner Identity of the attachment's participant.
     * @param[in] generation The attachment's generation.
     * @param[in] simulationId The simulation the attachment steps.
     * @param[in] engine The attachment's engine name.
     * @return True if bound; false for a refusal, after which engine writes are refused for the run.
     */
    bool bind(const void* owner, uint64_t generation, uint64_t simulationId, std::string engine);

    /** @brief Records that physics attached without a simulation it can be bound to: engine writes are refused. */
    void refuseBinding();

    /**
     * @brief Takes the pending commands for the bound attachment's step, in filing order.
     * @param[in] owner Identity of the participant that steps.
     * @return The commands; none unless @p owner is bound.
     */
    std::vector<RunCommand> drain(const void* owner);

    /**
     * @brief Records the outcome of applying drained commands.
     * @param[in] applied Commands applied.
     * @param[in] stale Commands prepared for another attachment generation, dropped.
     */
    void recordApplied(uint64_t applied, uint64_t stale);

    /**
     * @brief Counts a command whose apply failed.
     * @param[in] name The command's attribute name.
     * @param[in] code The failure's status code.
     * @param[in] possiblyPartial The engine may have applied part of it.
     * @return True for the first failure of this name and code, which the caller warns about.
     */
    bool recordFailure(const std::string& name, int code, bool possiblyPartial);

    /**
     * @brief Ends the run: nothing is filed afterwards, and each pending command is counted once as dropped at run end.
     * @details The dropped payloads are kept until releaseRetired(), so this may be called under the run's own lock.
     */
    void close();

    /**
     * @brief Retires the binding of @p owner: pending commands are counted as dropped at detach, and the journal stays
     * unbound for the rest of the run.
     * @param[in] owner Identity of the participant that detaches.
     * @return The dropped commands, for the caller to destroy outside every lock.
     */
    std::vector<RunCommand> detach(const void* owner);

    /** @brief Hands over the commands close() dropped, for the caller to destroy outside every lock. */
    std::vector<RunCommand> releaseRetired();

    /** @brief The journal's counters. */
    RunCommandsStatistics statistics() const;

    /** @brief Entries held, superseded ones not yet compacted included; for tests of the journal's bound. */
    size_t heldEntries() const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

/**
 * @brief Gets the journal of the run over a stage, through the stage's run access (IRunAccess::runCommands()).
 * @param[in] stageId Stage identifier.
 * @return The journal of the run registered for the stage, or null.
 */
ISAACSIM_USD_OVSTAGE_API std::shared_ptr<RunCommands> findRunCommands(int64_t stageId);

} // namespace details
/// @endcond

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
