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

#include <isaacsim/common/interfaces/Types.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace ovstage
{

/**
 * @brief Native OVStage stage that a simulation host runs on.
 */
struct NativeStage
{
    /**
     * @brief Native stage instance, an ovstage_instance_t pointer, borrowed for the participant's lifetime.
     */
    void* stage = nullptr;

    /**
     * @brief Identifier of the stage in isaacsim::usd::ovstage.
     */
    int64_t stageId = 0;
};

/**
 * @brief Native coordinates of a participant's initialization, before simulation time zero.
 */
struct NativeInitialization
{
    /**
     * @brief Stage the participant reads and writes natively.
     */
    NativeStage stage;

    /**
     * @brief Sealed ordinal to read the initial state at.
     */
    uint64_t inputOrdinal = 0;

    /**
     * @brief Reserved ordinal to write initialization output at.
     */
    uint64_t outputOrdinal = 0;

    /** @brief True when the host schedules this participant from producer publications instead of its cadence. */
    bool reactive = false;

    /**
     * @brief Running wall time the host allows one activation, or zero when the host sets no such limit or does not
     * know it.
     * @details A participant that waits on its own work within an activation, such as for the results of a step, can
     * wait up to this long before the host fails the activation. A participant in a process that joins another's
     * simulation gets zero: the join protocol does not carry the host's limit.
     */
    common::interfaces::Duration activationTimeout{};
};

/**
 * @brief Native coordinates and simulation time of one activation.
 */
struct NativeActivation
{
    /**
     * @brief Inclusive first ordinal of input changes since the participant's previous output.
     */
    uint64_t inputStartOrdinal = 0;

    /**
     * @brief Inclusive last ordinal of input changes, also the ordinal to read the input snapshot at.
     */
    uint64_t inputOrdinal = 0;

    /**
     * @brief Ordinal to write this activation's output at.
     */
    uint64_t outputOrdinal = 0;

    /**
     * @brief Time of the activation on the participant's timeline, which equals simulation time until the participant
     * is first resumed after a suspension.
     */
    interfaces::Timestamp time = 0;

    /**
     * @brief Time since the participant's previous activation on its timeline; zero for its first.
     */
    interfaces::Duration elapsed{ 0 };

    /**
     * @brief Number of times the participant's timeline moved forward on resumption; when it changes, the input range
     * covers everything written while the participant was suspended. A reactive participant cannot be suspended; its
     * epoch counts the timeline moves of the participants that trigger it, directly or through other reactive
     * participants. It may be nonzero at the first activation and may grow by more than one between activations.
     */
    uint64_t epoch = 0;

    /**
     * @brief True when a producer publication triggered this reactive activation, including a real event at time zero.
     * False for a bare time-zero bootstrap, a deadline-only activation, or fixed-rate scheduling.
     */
    bool triggered = false;

    /**
     * @brief False when this activation falls between the participant's scheduled outputs, so it must not write at
     * outputOrdinal and must return false from IOrdinalParticipant::executeNative().
     * @details Always true for a participant attached without an output rate.
     */
    bool publishesOutput = true;
};

/**
 * @brief What the output of a native participant's latest executeNative() wrote to the stage.
 * @details IOrdinalParticipant::lastOutputWrites() reports it. Every value but eStructure promises that the output
 * changed no prim's existence, type, applied schemas or parent, and gave no prim an attribute value it did not
 * already hold, except values of attributes whose names isNonSceneStoredName() recognizes, which never require
 * eStructure.
 */
enum class NativeOutputWrites
{
    /**
     * @brief The output wrote values of attributes that its prims already held. Reported when a participant does not
     * say otherwise.
     */
    eExistingValues,

    /**
     * @brief The output may have added or removed prims, given a prim an attribute's first value, or changed a prim's
     * type, applied schemas or parent.
     */
    eStructure,

    /**
     * @brief The output wrote nothing to the stage.
     */
    eNone,

    /**
     * @brief The output wrote only through the stage's isaacsim::usd::ovstage::WorldState, which records its own
     * writes, and made no native stage write.
     */
    eWorldStateOnly,

    /**
     * @brief The output continued the participant's transform journal (isaacsim TransformJournal).
     * @details It wrote only a transform journal publication: the journal, the local transform or world matrix of
     * prims the journal lists, and the world matrices OVStage derives from them; and the journal lists the same prims
     * as the participant's previous output, which was such a publication too.
     */
    eContinuedTransformJournal
};

/**
 * @brief Names of the NativeOutputWrites values as Python spells them, indexed by value.
 */
inline constexpr std::array<std::string_view, 5> g_kNativeOutputWritesNames{ "existing_values", "structure", "none",
                                                                             "world_state_only",
                                                                             "continued_transform_journal" };

static_assert(g_kNativeOutputWritesNames.size() == static_cast<size_t>(NativeOutputWrites::eContinuedTransformJournal) + 1,
              "Every NativeOutputWrites value needs a name");

/**
 * @brief Name a NativeOutputWrites value as Python spells it.
 * @param[in] writes The value.
 * @return Its entry of g_kNativeOutputWritesNames, or an empty view for a value outside the enumeration.
 */
constexpr std::string_view getNativeOutputWritesName(NativeOutputWrites writes) noexcept
{
    const auto index = static_cast<size_t>(writes);
    return index < g_kNativeOutputWritesNames.size() ? g_kNativeOutputWritesNames[index] : std::string_view{};
}

/**
 * @brief What a writer outside isaacsim::usd::ovstage::WorldState may have written at an ordinal, as
 * isaacsim::usd::ovstage::WorldState::recordForeignWrites() records it for the stage input record.
 * @details A host records each native participant output as one, from what
 * IOrdinalParticipant::lastOutputWrites() reports.
 */
enum class ForeignWriteKind
{
    /**
     * @brief The writer may have added or removed prims, given a prim an attribute's first value, or changed a type,
     * schema or parent, besides changing values.
     */
    eStructure,
    /** @brief The writer changed only values of (prim, attribute) pairs that already held a value. */
    eExistingValues,
    /** @brief The writer only continued the transform journal of the run's single journal producer. */
    eContinuedTransformJournal,
    /** @brief The writer wrote nothing that a renderer reads as scene input. */
    eNoSceneInput,
    /**
     * @brief The writer changed only values of (prim, attribute) pairs that held a value when it read its input, but
     * may have given such a pair its value again after a change removed it, creating the pair or its prim again.
     * @details It may add pairs and prims but removes none, so it does not count for
     * isaacsim::usd::ovstage::WorldState::hasPresenceChangeSince().
     */
    eRecreatedValues,
};

/**
 * @brief One attribute of explicit prims that a native participant reads from other participants' output.
 */
struct NativeInput
{
    /**
     * @brief Absolute prim paths.
     */
    std::vector<std::string> paths;

    /**
     * @brief Attribute name.
     */
    std::string attribute;
};

/**
 * @brief Check an attribute name a native participant declares as an input or an output.
 * @param[in] name Attribute name.
 * @param[in] role What declares it, such as "an input", for the message.
 * @return Success, or StatusCode::eInvalidArgument for a name that is empty, contains `*`, or starts with `_` or
 * `usd-`.
 */
inline interfaces::Result<void> checkNativeAttributeName(const std::string& name, const char* role)
{
    if (name.empty() || name.find('*') != std::string::npos || name.front() == '_' || name.compare(0, 4, "usd-") == 0)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                "The attribute name '" + name + "' of " + role +
                                    " must not be empty, contain '*', or start with '_' or 'usd-'",
                                {} });
    }
    return {};
}

/**
 * @brief Check the prim paths and attribute name of an input that a host reads from another process.
 * @details The host reads names, not patterns, and keeps its own bookkeeping under names that start with `_` or
 * `usd-`; it reports such a name as a missing value, which would skip the input silently.
 * @param[in] input The input.
 * @param[in] requirePrims True to reject an input with no prims; false to accept it, as a participant's declaration
 * does.
 * @return StatusCode::eInvalidArgument naming the first path that is not absolute, or the attribute name that is empty,
 * contains `*` or starts with `_` or `usd-`, or the input that names no prims when they are required.
 */
inline interfaces::Result<void> checkNativeInput(const NativeInput& input, bool requirePrims)
{
    const auto invalid = [](std::string message)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, std::move(message), {} });
    };
    if (requirePrims && input.paths.empty())
    {
        return invalid("An input of attribute '" + input.attribute + "' names no prims");
    }
    for (const auto& path : input.paths)
    {
        if (path.empty() || path.front() != '/')
        {
            return invalid("The prim path '" + path + "' of an input is not absolute");
        }
    }
    return checkNativeAttributeName(input.attribute, "an input");
}

/**
 * @class IOrdinalParticipant
 * @brief Participant capability that reads and writes OVStage using host-assigned ordinals.
 * @details A participant implements this alongside isaacsim::common::interfaces::IParticipant, which provides its
 * cadence and close(). A host running on an OVStage stage drives it through initializeNative() and executeNative().
 * A host without an OVStage stage drives a participant that also implements
 * isaacsim::common::interfaces::IViewParticipant through its view, and rejects one with only this capability when it
 * is attached.
 *
 * During initializeNative() and executeNative() the participant has exclusive use of the stage: it reads at the input
 * ordinal and writes at the output ordinal, and must not write at any other ordinal or advance the write floor.
 * Runtime edits during a run are addressed by ordinal. A participant may update USD population, such as with a USD time
 * update, only from initializeNative() or executeNative() at its output ordinal; the host treats every native
 * initialization output as written without range history, and an executeNative() output that updates population must
 * be reported through lastOutputWroteWithoutRangeHistory().
 * The host seals the output after the call returns. A context call over its host's stage from these calls is a call
 * inside the participant's activation and is served as such; a call that needs the host's owner lease or hands input
 * to the run, such as a UsdContext attribute write, fails with StatusCode::ePreconditionFailed while the participant
 * holds exclusive use.
 *
 * A host records, at each seal of its stage, which writes may make a renderer's reads of the stage
 * incomplete (isaacsim::usd::ovstage::WorldState::recordStageInputs()), from what each output reports through
 * lastOutputWrites() and lastOutputWroteWithoutRangeHistory(). Writer contract: during a run on an opted-in stage
 * every stage write goes through Isaac (WorldState, application publications, or native participants inside
 * activations that report their writes); raw native writes, scoped floor advances, non-default admission policies
 * and selective history on that stage are unsupported and may yield stale images.
 */
class IOrdinalParticipant
{
public:
    /**
     * @brief Destroys the native participant.
     */
    virtual ~IOrdinalParticipant() = default;

    /**
     * @brief Prepares native engine state before simulation time zero.
     *
     * @param[in] initialization Stage and ordinals of the initialization.
     *
     * @return Success, or the failure, which fails the simulation.
     */
    virtual interfaces::Result<void> initializeNative(const NativeInitialization& initialization) = 0;

    /**
     * @brief Runs one activation natively.
     *
     * @param[in] activation Ordinals and time of the activation.
     *
     * @return True to trigger selected reactive participants, normally because the activation wrote output at its
     * output ordinal; false otherwise; or the failure, which fails the simulation. A host whose stage is a copy in
     * another process ignores a true result on an activation that publishes, and triggers on the output it sends.
     * When NativeActivation::publishesOutput is false the participant must write nothing and return false; any host
     * fails a participant that returns true.
     */
    virtual interfaces::Result<bool> executeNative(const NativeActivation& activation) = 0;

    /**
     * @brief Indicates whether this participant can execute without publishing on activations with no output time.
     * @return True when a host can assign a separate output rate at attachment.
     */
    virtual bool supportsOutputRate() const noexcept
    {
        return false;
    }

    /**
     * @brief Report whether the participant supports producer-driven activation.
     * @details The host queries this on the caller's thread at attachment, before initialization and without a stage
     * lease. The result must remain stable for the participant's lifetime. Reactive participants receive the attachment
     * mode during initialization and distinguish an actual producer trigger from the mandatory time-zero bootstrap
     * through NativeActivation::triggered. The host does not query their cadence. Engines that require periodic
     * integration retain the default false result.
     * @return True when reactive attachment is supported.
     */
    virtual bool supportsReactiveActivation() const noexcept
    {
        return false;
    }

    /**
     * @brief Report the attributes the participant reads from other participants' output.
     * @details A host whose stage is a copy of the simulation's, in another process, brings these into its copy
     * inside each activation, before the participant runs, so they read at the activation's input ordinal; an input
     * the host left unchanged may keep an earlier publication ordinal. A host on the simulation's own stage ignores
     * them.
     * The host queries it once, on the participant's worker after initializeNative(). Prims that do not hold an
     * attribute are skipped; an input with an empty attribute name, a name that contains `*` or starts with `_` or
     * `usd-`, or a path that is not an absolute prim path fails the participant on such a host.
     * @return The inputs; none by default.
     */
    virtual std::vector<NativeInput> getNativeInputs() const
    {
        return {};
    }

    /**
     * @brief Name the population the participant needs on the stage, such as the physics engine whose OVStage
     * population descriptions select the data it reads.
     * @details A host on a stage populated from USD ensures the stage holds the descriptions registered under this
     * name, through isaacsim::usd::ovstage::applyPopulation(), before it reserves initialization ordinals, so
     * initializeNative() reads them at its input ordinal; the start fails if nothing is registered under the name. A
     * stage imported after the registration already holds them. The host queries the name when the participant is
     * attached, on the caller's thread. Hosts without an OVStage stage ignore it.
     * @return The registration name; empty, the default, for none.
     */
    virtual std::string getStagePopulation() const
    {
        return {};
    }

    /**
     * @brief Report every attribute the participant writes at its output ordinals, when it knows them.
     * @details A host whose stage is a copy of the simulation's, in another process, reads only these attributes of
     * each output to send them on, so an attribute the participant writes but leaves out here never reaches the
     * simulation. Without a list, such a host reads every attribute the output changed. A host on the simulation's
     * own stage ignores it. The host queries it once, on the participant's worker after initializeNative(); a name
     * that checkNativeAttributeName() refuses fails the participant on such a host.
     * @return The attributes, or no value to have every changed attribute read; no value by default.
     */
    virtual std::optional<std::vector<std::string>> getNativeOutputs() const
    {
        return std::nullopt;
    }

    /**
     * @brief Report what the output of the latest executeNative() wrote to the stage.
     * @details A participant whose output may add or remove prims, give a prim an attribute's first value, or change
     * a prim's type, applied schemas or parent must report NativeOutputWrites::eStructure. Values of attributes whose
     * names isNonSceneStoredName() recognizes, such as rendered frames and sensor outputs, never require it. Writes
     * that OVStage may keep no range history for are reported through lastOutputWroteWithoutRangeHistory() as well,
     * whatever this report says. The host's stage input record lets a renderer read only the journal when nothing
     * changed structure since its previous read and every write in its input window is an output of the run's journal
     * producer, written with range history, that the host recorded as a continued journal; a removal in the
     * producer's presence window, described below, records the output as recreated values instead.
     *
     * The host queries it on the participant's worker after each executeNative() on an activation with
     * NativeActivation::publishesOutput that does not fail, whether it returned true or false, before the output is
     * sealed: an activation that returns false may still have written, and only NativeOutputWrites::eNone or
     * NativeOutputWrites::eWorldStateOnly says it made no native write a renderer reads. It does not query it after
     * initializeNative(), after a failure, or for an activation that does not publish: it treats every
     * initialization output and every failed activation as writing structure, and an activation that does not
     * publish as writing nothing. A host also treats an output that reports
     * NativeOutputWrites::eExistingValues or NativeOutputWrites::eContinuedTransformJournal as one that may create
     * prims again, which changes structure but removes nothing, when a write since the participant's previous output
     * that wrote scene input may have removed a prim, which includes the input windows of activations that published
     * nothing or reported NativeOutputWrites::eNone or NativeOutputWrites::eWorldStateOnly. It counts a continued
     * transform journal as such only for an output for which executeNative() returned true.
     * @return NativeOutputWrites::eExistingValues by default.
     */
    virtual NativeOutputWrites lastOutputWrites() const noexcept
    {
        return NativeOutputWrites::eExistingValues;
    }

    /**
     * @brief Report whether the output of the latest executeNative() wrote values that OVStage may keep no range
     * history for.
     * @details OVStage population updates, such as ovstage_population_apply_usd_time(), may write values that a range
     * read over their ordinal does not return, such as the removals of ovstage_population_apply_usd_changes(). A
     * participant that makes them in executeNative() must return true, so the host's stage input record tells a
     * renderer whose window holds the output to read the stage again rather than only the window's range history,
     * which it reads only for a window with no such output, no native participant initialization and no write that
     * changes structure.
     * Writes through WorldState or ovstage attribute writes have range history. The host queries it on the
     * participant's worker after each executeNative() on an activation with NativeActivation::publishesOutput that
     * does not fail, as it queries lastOutputWrites(), before the output is sealed, whether executeNative() returned
     * true or false; it treats every initialization output and every failed activation as written without range
     * history.
     * @return False by default.
     */
    virtual bool lastOutputWroteWithoutRangeHistory() const noexcept
    {
        return false;
    }
};

} // namespace ovstage
} // namespace common
} // namespace isaacsim
