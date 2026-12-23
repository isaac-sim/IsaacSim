// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/presentation/Export.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>

namespace isaacsim
{
namespace viewports
{
namespace presentation
{
/** @brief Borrowed anonymous mapping and synchronization handles; transfer using OS handle duplication. */
struct SharedBufferHandles
{
    /** @brief POSIX descriptor or Windows mapping handle, valid only in the exporting process. */
    int64_t memory = -1;
    /** @brief Windows mutex handle; unused on POSIX. */
    int64_t synchronization = -1;
};
/** @brief Bounded anonymous shared-memory image transport with retained, immutable reader leases.
 * Publish copies into a free slot. Read aliases the slot without a pixel copy. Full pools drop new frames.
 * A crashed consumer can leave a slot leased; it is never forcibly reused while live readers might retain it.
 */
class ISAACSIM_VIEWPORTS_PRESENTATION_API SharedFrameBuffer
{
public:
    /**
     * @brief Allocate an anonymous mapping, with 2-16 slots of at most 512 MiB each.
     * @param[in] capacity Bytes per slot, in (0, 512 MiB].
     * @param[in] slots Number of slots, in [2, 16].
     * @throws std::invalid_argument If capacity or slots is out of range.
     * @throws std::system_error If the operating system cannot create the mapping or its mutex.
     */
    explicit SharedFrameBuffer(size_t capacity, size_t slots = 3);
    /**
     * @brief Attach to transferred handles by duplicating them; the caller retains ownership of supplied handles.
     * @param[in] handles Handles exported by getHandles() and transferred to this process.
     * @throws std::invalid_argument If a handle is invalid or the mapping has an unexpected size, format or layout.
     * @throws std::system_error If the operating system cannot duplicate, query or map the handles.
     */
    explicit SharedFrameBuffer(SharedBufferHandles handles);
    ~SharedFrameBuffer();
    SharedFrameBuffer(const SharedFrameBuffer&) = delete;
    SharedFrameBuffer& operator=(const SharedFrameBuffer&) = delete;
    /**
     * @brief Export borrowed handles for explicit duplication into an authorized local process.
     * @return Handles owned by this buffer; they remain valid only while it exists.
     */
    SharedBufferHandles getHandles() const;
    /**
     * @brief Copy an RGBA8 capture and optional float32 depth into an unleased slot.
     * @details Color pixels on a device are first copied to CPU memory with manager::readPixels(); depth must already
     * be CPU memory. Blocks until the frame's readiness operations return.
     * @param[in] frame Capture with (height, width, 4) uint8 color and optional (height, width) float32 CPU depth.
     * @return True when the frame was stored, false when the frame was dropped because every slot except the one
     *         holding the newest frame is leased by a reader.
     * @throws std::invalid_argument If manager::validateFrame() rejects the frame, the metadata exceeds 4096 bytes,
     *         the color or depth layout is unsupported, or the image does not fit in a slot.
     * @throws std::runtime_error If the frame has no pixel array or the shared lock is unusable.
     * @throws std::system_error If the shared lock cannot be acquired.
     */
    bool publish(const manager::ViewportFrame& frame);
    /**
     * @brief Retain the newest capture without copying pixels; returns no frame before first publication.
     * @details The returned arrays alias shared memory. Their slot is not reused while any of them is alive.
     * @return Newest frame, or std::nullopt before the first publication.
     * @throws std::runtime_error If the shared header is corrupt or the shared lock is unusable.
     * @throws std::system_error If the shared lock cannot be acquired.
     */
    std::optional<manager::ViewportFrame> readFrame() const;

private:
    class State;
    std::shared_ptr<State> m_state;
};
}
}
}
