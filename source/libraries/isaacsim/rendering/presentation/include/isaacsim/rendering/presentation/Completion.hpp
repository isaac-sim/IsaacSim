// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <isaacsim/rendering/presentation/Export.h>

#include <functional>
#include <memory>
#include <mutex>

namespace isaacsim
{
namespace rendering
{
namespace presentation
{
/** @brief Serialized producer completion shared by image consumers and allocation owners. */
class ISAACSIM_RENDERING_PRESENTATION_API Completion
{
public:
    /** @brief Retain a source until producer completion is confirmed.
     * @param[in] wait Blocking callback returning whether the producer succeeded; required.
     * @param[in] poll Optional nonblocking callback returning true only after successful completion.
     * @param[in] source Source resources retained until a wait or poll succeeds.
     * @throws std::invalid_argument if the wait callback is empty.
     * @note Callbacks own their backend event resources and must keep them valid through completion.
     */
    Completion(std::function<bool()> wait, std::function<bool()> poll = {}, std::shared_ptr<void> source = {});
    /** @brief Wait for pending work; preserve resources for process lifetime if completion cannot be confirmed. */
    ~Completion();
    /** @brief Copying is disabled. */
    Completion(const Completion&) = delete;
    /** @brief Copy assignment is disabled. */
    Completion& operator=(const Completion&) = delete;

    /** @brief Wait once and cache success or failure for all consumers.
     * @details Successful completion releases the retained source and callback resources. A false return or
     * exception does not establish that producer work has stopped, so resources remain retained even after this
     * object is destroyed. Failure is cached and the callback is not retried.
     * @return True on successful producer completion; false on callback failure or exception.
     */
    bool wait() const noexcept;
    /** @brief Poll in the producer context without adding a GPU dependency; never blocks.
     * @pre The caller has established any graphics or CUDA context required by the poll callback.
     * @return True once success is confirmed by an earlier wait() or poll, or by this poll. False while pending,
     * after a cached failure, when there is no poll callback and no confirmed success, or without polling when
     * another call such as wait() holds the internal lock.
     * @note Exceptions from the poll callback propagate; retained resources remain pending in that case.
     */
    bool isReadyInProducerContext() const;

private:
    struct Resources;

    void _finish(bool success) const;

    mutable std::mutex m_mutex;
    mutable std::unique_ptr<Resources> m_resources;
    mutable bool m_finished = false;
    mutable bool m_success = false;
};
}
}
}
