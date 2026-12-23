// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <ovr/extensions.h>
#include <ovrtx/ovrtx.h>

#include <algorithm>
#include <cstdint>

namespace isaacsim
{
namespace rendering
{
namespace manager
{
namespace details
{

/**
 * @brief Declares where the renderer participant's next step's inputs start, through the attached provider's
 * optional ovr_input_window_v1 table, before each standard stage update.
 * @details The table's declare() states that the ordinals after the renderer's previous step and below the input start
 * hold only the renderer participant's own outputs, so the provider can prove the step's changes from the input start
 * rather than from its own previous output, whose history the stage need not keep. The declaration only narrows
 * proofs; a provider without the table, or one that ignores or refuses a declaration, still takes the standard update.
 */
class InputWindow
{
public:
    /** @brief Discover this attachment's table and discard the input start of a previous attachment. */
    void attach(decltype(&::ovrtx_query_extension) query)
    {
        reset();
        const void* table = nullptr;
        if (query && query(OVR_EXTENSION_INPUT_WINDOW_V1, &table).status == OVRTX_API_SUCCESS && table)
        {
            const auto* window = static_cast<const ovr_input_window_v1*>(table);
            if (window->version == 1 && window->declare)
            {
                m_table = window;
            }
        }
    }

    /** @brief Discard the attachment's table and input start. */
    void reset()
    {
        m_table = nullptr;
        m_inputStartOrdinal = 0;
        m_windowUpdated = true;
    }

    /**
     * @brief Set the input start shared by the next update and its retries at the same ordinal.
     * @details A start set again before an accepted update used the previous one belongs to a step whose inputs the
     * library has not read, so the next update declares the start of the first such step; zero for either declares
     * nothing.
     * @param[in] inputStartOrdinal Inclusive first ordinal of the step's input changes, or zero when it has none, as
     * for initialization.
     */
    void set(uint64_t inputStartOrdinal)
    {
        if (!m_windowUpdated)
        {
            // Zero, for no start, is the least of all.
            inputStartOrdinal = std::min(m_inputStartOrdinal, inputStartOrdinal);
        }
        m_inputStartOrdinal = inputStartOrdinal;
        m_windowUpdated = false;
    }

    /** @brief Declare the input start when it lies in (0, @p ordinal], then take the standard stage update. */
    ovrtx_result_t update(ovrtx_renderer_t* renderer, uint64_t ordinal, decltype(&::ovrtx_update_from_stage) standard)
    {
        if (m_table && m_inputStartOrdinal && m_inputStartOrdinal <= ordinal)
        {
            (void)m_table->declare(renderer, m_inputStartOrdinal, ordinal);
        }
        const ovrtx_result_t result{ standard(renderer, ordinal).status };
        // Only an update the library accepted consumes the start; a failed one leaves it for the next update.
        m_windowUpdated |= result.status == OVRTX_API_SUCCESS;
        return result;
    }

private:
    const ovr_input_window_v1* m_table = nullptr;
    uint64_t m_inputStartOrdinal = 0;
    // Whether an accepted update used the start last set.
    bool m_windowUpdated = true;
};

} // namespace details
} // namespace manager
} // namespace rendering
} // namespace isaacsim
