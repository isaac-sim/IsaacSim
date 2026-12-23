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

#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>

#include <cstdint>
#include <optional>

namespace isaacsim::common::ovstage::details
{

/**
 * @brief What a native participant's output may have written, as a host records it for the stage input record
 * (isaacsim::usd::ovstage::WorldState::recordForeignWrites()).
 * @details The defaults describe an output that may have written anything.
 */
struct NativeOutputFacts
{
    /** @brief Whether change-range reads may miss some of the output's writes, as of a population update. */
    bool withoutRangeHistory = true;
    /** @brief What the output may have written, for the stage input record. */
    ForeignWriteKind kind = ForeignWriteKind::eStructure;
};

/**
 * @brief Tells a host what each output of one native participant may have written, from the participant's reports,
 * so every host of native participants records them alike.
 * @details One object follows one participant through one run; it is not thread safe. The host calls
 * attributeUnknownOutput() for the participant's initialization and for every activation that fails, and
 * attributeOutput() after every other activation, also one that does not publish, then records the returned facts at
 * the output ordinal before it seals that ordinal.
 *
 * An output that reports existing values or a continued journal writes to prims that may no longer exist: when a write
 * that may have removed one lies in the participant's presence window, the output may have created it again, so it
 * counts as ForeignWriteKind::eRecreatedValues, which raises structure but removes nothing, so the windows of other
 * participants do not count it as a removal. The window starts at the input start ordinal of the participant's first
 * activation after its newest output that may have written scene input: initialization, a failed activation, an
 * output written without range history, and every output recorded as another kind than
 * ForeignWriteKind::eNoSceneInput. Activations that publish nothing, or whose output reports no native write, leave
 * the window open, so a removal in their input windows still counts for the next output that writes to existing
 * prims.
 */
class NativeOutputAttribution
{
public:
    /**
     * @brief Tell what an output the host cannot attribute may have written: the participant's initialization, or an
     * activation that failed, also one that reported output outside its output schedule.
     * @return Facts of an output that may have written anything without range history.
     */
    NativeOutputFacts attributeUnknownOutput() noexcept
    {
        m_windowStart.reset();
        return {};
    }

    /**
     * @brief Tell what the output of an activation that did not fail may have written, from the participant's
     * reports.
     * @details An activation that does not publish writes nothing, and the participant is not asked. Otherwise its
     * lastOutputWroteWithoutRangeHistory() and lastOutputWrites() are asked once each. Only
     * NativeOutputWrites::eNone and NativeOutputWrites::eWorldStateOnly say that nothing a renderer reads as scene
     * input was written natively, whatever executeNative() returned. A continued transform journal counts as such
     * only if executeNative() returned true and @p electJournalProducer, then called once, says the participant
     * produces the run's journal; otherwise it counts as existing values. A report outside NativeOutputWrites counts
     * as structure.
     * @param[in] activation The activation, which did not fail.
     * @param[in] participant The participant, asked for its reports.
     * @param[in] returnedTrue Whether executeNative() returned true for the activation.
     * @param[in] electJournalProducer Callable `bool()`: whether the participant produces the run's transform journal,
     * the first participant whose output continued its journal and returned true.
     * @param[in] hasPresenceChangeSince Callable `bool(uint64_t)`: whether a write that may have removed prims or
     * (prim, attribute) pairs lies at or after an ordinal, as
     * isaacsim::usd::ovstage::WorldState::hasPresenceChangeSince() tells it.
     * @return What the output may have written.
     */
    template <typename ElectJournalProducer, typename HasPresenceChangeSince>
    NativeOutputFacts attributeOutput(const NativeActivation& activation,
                                      const IOrdinalParticipant& participant,
                                      bool returnedTrue,
                                      ElectJournalProducer&& electJournalProducer,
                                      HasPresenceChangeSince&& hasPresenceChangeSince)
    {
        if (!m_windowStart)
        {
            m_windowStart = activation.inputStartOrdinal;
        }
        const NativeOutputFacts facts =
            _attribute(activation, participant, returnedTrue, electJournalProducer, hasPresenceChangeSince);
        if (facts.kind != ForeignWriteKind::eNoSceneInput || facts.withoutRangeHistory)
        {
            m_windowStart.reset();
        }
        return facts;
    }

private:
    template <typename ElectJournalProducer, typename HasPresenceChangeSince>
    NativeOutputFacts _attribute(const NativeActivation& activation,
                                 const IOrdinalParticipant& participant,
                                 bool returnedTrue,
                                 ElectJournalProducer& electJournalProducer,
                                 HasPresenceChangeSince& hasPresenceChangeSince) const
    {
        if (!activation.publishesOutput)
        {
            return { false, ForeignWriteKind::eNoSceneInput };
        }
        const bool unrecorded = participant.lastOutputWroteWithoutRangeHistory();
        ForeignWriteKind kind = ForeignWriteKind::eStructure;
        switch (participant.lastOutputWrites())
        {
        case NativeOutputWrites::eNone:
        case NativeOutputWrites::eWorldStateOnly:
            return { unrecorded, ForeignWriteKind::eNoSceneInput };
        case NativeOutputWrites::eStructure:
            return { unrecorded, ForeignWriteKind::eStructure };
        case NativeOutputWrites::eContinuedTransformJournal:
            kind = returnedTrue && electJournalProducer() ? ForeignWriteKind::eContinuedTransformJournal :
                                                            ForeignWriteKind::eExistingValues;
            break;
        case NativeOutputWrites::eExistingValues:
            kind = ForeignWriteKind::eExistingValues;
            break;
        }
        if (kind != ForeignWriteKind::eStructure && hasPresenceChangeSince(*m_windowStart))
        {
            kind = ForeignWriteKind::eRecreatedValues;
        }
        return { unrecorded, kind };
    }

    /** @brief Start of the participant's presence window, or no value before its first activation after it reset. */
    std::optional<uint64_t> m_windowStart;
};

} // namespace isaacsim::common::ovstage::details
