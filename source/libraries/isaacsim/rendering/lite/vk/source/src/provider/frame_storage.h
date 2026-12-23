// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Adapted from kit/ovrtx-gl frame_storage.h for retained GPU outputs.
#ifndef OVRTX_OVGL_FRAME_STORAGE_H
#define OVRTX_OVGL_FRAME_STORAGE_H

#include <ovr/frame.h>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <new>
#include <utility>

namespace ovrtx_ovgl_detail {

// Optional consumer mapping, owned independently of native frame storage.
// Concrete adapters define their own device handles and synchronization.
struct FrameMapping {
    virtual ~FrameMapping() = default;
};

inline constexpr std::size_t kMaxFrameBytes =
    std::size_t{128} * 1024 * 1024;

// Bounds on the released host allocations a FrameStorage keeps for reuse.
// The byte cap is the sum of the last kMaxPooledFrames requested sizes,
// clamped to kMaxPooledBytes, so it follows the writer's working set.  An
// entry not taken for kMaxIdleWrites writes is freed; age is measured in
// writes, so an idle writer keeps its entries until its next write or reset().
inline constexpr std::size_t kMaxPooledFrames = 8;
inline constexpr std::size_t kMaxPooledBytes =
    std::size_t{512} * 1024 * 1024;
inline constexpr std::uint64_t kMaxIdleWrites = 2 * kMaxPooledFrames;

using FrameByteAllocator = std::uint8_t* (*)(std::size_t) noexcept;

inline std::uint8_t* allocateFrameBytes(std::size_t size) noexcept {
    return size == 0 ? nullptr : new (std::nothrow) std::uint8_t[size];
}

class FrameHostPool;

// An immutable-after-publication byte buffer.  Its allocation deliberately
// leaves bytes uninitialized or stale: every caller of resizeForOverwrite()
// or FrameStorage::beginWrite() replaces the complete logical range (GL
// readback, crop copy, or depth conversion), so value-initializing several
// MiB immediately before that write is pure bandwidth.  The allocation
// remains owned normally and is released safely if the subsequent producer
// write fails.
class FrameBuffer {
public:
    FrameBuffer() = default;
    ovr::ColorBuffer gpu;
    mutable std::shared_ptr<FrameMapping> mapping;
    mutable bool hostReady = true;
    void ensureHost() const {
        if (gpu && !hostReady) {
            gpu.copyToHost({m_bytes.get(), m_size});
            hostReady = true;
        }
    }
    void makeHostWritable() {
        ensureHost();
        mapping.reset();
        gpu = {};
    }

    FrameBuffer(const FrameBuffer&) = delete;
    FrameBuffer& operator=(const FrameBuffer&) = delete;

    bool resizeForOverwrite(
        std::size_t size,
        FrameByteAllocator allocate = allocateFrameBytes) noexcept {
        if (size > kMaxFrameBytes || !allocate)
            return false;
        if (size > m_capacity) {
            // The default allocator uses nothrow new[] without parentheses:
            // uint8_t is default-initialized, not zero-filled.
            std::unique_ptr<std::uint8_t[]> replacement(allocate(size));
            if (!replacement)
                return false;
            m_bytes = std::move(replacement);
            m_capacity = size;
        }
        mapping.reset();
        gpu = {};
        hostReady = true;
        m_size = size;
        return true;
    }

    std::uint8_t* data() noexcept { return m_bytes.get(); }
    const std::uint8_t* data() const noexcept { return m_bytes.get(); }
    std::size_t size() const noexcept { return m_size; }
    std::size_t capacity() const noexcept { return m_capacity; }
    bool empty() const noexcept { return m_size == 0; }

private:
    friend class FrameHostPool;
    // Adopts a host allocation.  The rvalue reference leaves `bytes` with the
    // caller if allocating this object fails.
    FrameBuffer(std::unique_ptr<std::uint8_t[]>&& bytes, std::size_t capacity,
                std::size_t size) noexcept
        : m_bytes(std::move(bytes)), m_size(size), m_capacity(capacity) {}

    std::unique_ptr<std::uint8_t[]> m_bytes;
    std::size_t m_size = 0;
    std::size_t m_capacity = 0;
};

inline std::shared_ptr<FrameBuffer> allocateFrameBufferForOverwrite(
    std::size_t size,
    FrameByteAllocator allocate = allocateFrameBytes) noexcept {
    if (size > kMaxFrameBytes || !allocate)
        return {};
    try {
        auto buffer = std::make_shared<FrameBuffer>();
        if (!buffer->resizeForOverwrite(size, allocate))
            return {};
        return buffer;
    } catch (const std::bad_alloc&) {
        // The shared_ptr control-block allocation is the only throwing
        // allocation in this path. Never let it cross the plain-C seam.
        return {};
    }
}

// Host allocations released by the frames of one FrameStorage.  A frame's
// deleter runs on whichever thread drops its last reference.  There it
// releases the consumer mapping and native storage, as destruction did, and
// returns only the host bytes here; the writer takes them back in
// beginWrite().  The writer therefore never touches a frame a reader may hold.
// The mutex is a leaf: no frame is released and no bytes are freed while it
// is held.  A closed pool frees every return.  Every operation is noexcept; a
// failing mutex lock terminates.
class FrameHostPool {
public:
    // Returns the result of `attempt`, a noexcept host allocation.  When it
    // fails, the pooled entries are freed and it runs once more.  Returns are
    // suspended across that retry, so a reader dropping a frame meanwhile
    // frees its bytes instead of refilling the pool.
    template <class Attempt>
    static auto retryReclaimed(FrameHostPool* pool, Attempt attempt) noexcept {
        auto result = attempt();
        if (!result && pool) {
            pool->drain(&pool->m_suspended);
            result = attempt();
            std::lock_guard<std::mutex> lock(pool->m_mutex);
            pool->m_suspended = false;
        }
        return result;
    }

    // A frame of `size` bytes on the smallest pooled allocation that fits,
    // else on a fresh one (see retryReclaimed).  A null pool makes unpooled
    // frames.  Returns empty when allocation fails.
    static std::shared_ptr<FrameBuffer> create(
        const std::shared_ptr<FrameHostPool>& pool, std::size_t size,
        FrameByteAllocator allocate) noexcept {
        std::size_t capacity = 0;
        std::unique_ptr<std::uint8_t[]> bytes;
        if (pool)
            bytes = pool->checkout(size, capacity);
        // Host bytes, the frame object and its control block all go through
        // the same reclaim-and-retry.  A failed frame object leaves `bytes`
        // here for the retry.
        return retryReclaimed(pool.get(), [&]() noexcept
                              -> std::shared_ptr<FrameBuffer> {
            if (!bytes && size != 0) {
                bytes.reset(allocate(size));
                if (!bytes)
                    return {};
                capacity = size;
            }
            auto* frame = new (std::nothrow)
                FrameBuffer(std::move(bytes), capacity, size);
            if (!frame)
                return {};
            try {
                return std::shared_ptr<FrameBuffer>(frame, Release{pool});
            } catch (const std::bad_alloc&) {
                // shared_ptr has already passed the frame to Release, which
                // pooled or freed its bytes.
                return {};
            }
        });
    }

    std::size_t count() const noexcept {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_count;
    }
    std::size_t bytes() const noexcept {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_bytes;
    }

    bool closed() const noexcept {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_closed;
    }

    // Frees every entry and every later return.
    void close() noexcept { drain(&m_closed); }

    // Frees every entry; later returns are pooled as before.
    void clear() noexcept { drain(nullptr); }

private:
    struct Entry {
        std::unique_ptr<std::uint8_t[]> bytes;
        std::size_t capacity = 0;
        std::uint64_t returnedAt = 0;
    };
    struct Release {
        std::shared_ptr<FrameHostPool> pool;
        void operator()(FrameBuffer* frame) const noexcept {
            recycle(pool.get(), frame);
        }
    };

    static void recycle(FrameHostPool* pool, FrameBuffer* frame) noexcept {
        // Mapping, then native storage, then host bytes; the default member
        // order would free the bytes first.
        frame->mapping.reset();
        frame->gpu = {};
        if (pool && frame->m_bytes) {
            std::lock_guard<std::mutex> lock(pool->m_mutex);
            pool->admit(frame->m_bytes, frame->m_capacity);
        }
        delete frame;
    }

    std::size_t limit() const noexcept {
        std::size_t sum = 0;
        for (std::size_t size : m_recent)
            sum += size;
        return sum < kMaxPooledBytes ? sum : kMaxPooledBytes;
    }

    // Frees every entry and sets `flag`, if any, which stops later returns.
    void drain(bool* flag) noexcept {
        // Declared before the lock, so the bytes are freed after unlocking.
        std::array<std::unique_ptr<std::uint8_t[]>, kMaxPooledFrames> freed;
        std::lock_guard<std::mutex> lock(m_mutex);
        if (flag)
            *flag = true;
        for (std::size_t i = 0; i < m_count; ++i)
            freed[i] = std::move(m_entries[i].bytes);
        m_count = 0;
        m_bytes = 0;
    }

    // Takes `bytes` unless the pool is closed, suspended, or full by count or
    // bytes.
    void admit(std::unique_ptr<std::uint8_t[]>& bytes,
               std::size_t capacity) noexcept {
        if (m_closed || m_suspended || m_count == kMaxPooledFrames ||
            m_bytes + capacity > limit())
            return;
        m_entries[m_count++] = {std::move(bytes), capacity, m_writes};
        m_bytes += capacity;
    }

    // Removes entry `index`, keeping the others in return order.
    std::unique_ptr<std::uint8_t[]> remove(std::size_t index) noexcept {
        auto bytes = std::move(m_entries[index].bytes);
        m_bytes -= m_entries[index].capacity;
        for (; index + 1 < m_count; ++index)
            m_entries[index] = std::move(m_entries[index + 1]);
        m_entries[--m_count] = {};
        return bytes;
    }

    // Counts a write of `size` bytes, frees entries that aged out or no longer
    // fit the cap (oldest first), and takes the smallest entry that holds
    // `size`, the most recently returned among equals.  Empty writes take
    // nothing.
    std::unique_ptr<std::uint8_t[]> checkout(std::size_t size,
                                             std::size_t& capacity) noexcept {
        // Declared before the lock, so the bytes are freed after unlocking.
        std::array<std::unique_ptr<std::uint8_t[]>, kMaxPooledFrames> freed;
        std::size_t freedCount = 0;
        std::unique_ptr<std::uint8_t[]> taken;
        std::lock_guard<std::mutex> lock(m_mutex);
        m_recent[m_writes % kMaxPooledFrames] = size;
        ++m_writes;
        for (std::size_t i = m_count; i-- > 0;)
            if (m_writes - m_entries[i].returnedAt > kMaxIdleWrites)
                freed[freedCount++] = remove(i);
        const std::size_t cap = limit();
        while (m_bytes > cap)
            freed[freedCount++] = remove(0);
        if (size == 0)
            return taken;
        std::size_t best = m_count;
        for (std::size_t i = 0; i < m_count; ++i)
            if (m_entries[i].capacity >= size &&
                (best == m_count ||
                 m_entries[i].capacity <= m_entries[best].capacity))
                best = i;
        if (best != m_count) {
            capacity = m_entries[best].capacity;
            taken = remove(best);
        }
        return taken;
    }

    mutable std::mutex m_mutex;
    std::array<Entry, kMaxPooledFrames> m_entries;
    std::size_t m_count = 0;
    std::size_t m_bytes = 0;
    std::array<std::size_t, kMaxPooledFrames> m_recent{};
    std::uint64_t m_writes = 0;
    bool m_closed = false;
    bool m_suspended = false;
};

// Single-writer, immutable-snapshot storage for the backend's render target.
// The backend render path is serialized.  Published readers hold Snapshot
// values.  Every beginWrite() makes a new frame and never touches the frame
// it replaces.  A replaced frame's host allocation returns to the pool when
// its last reader drops it, at once if no reader holds it, and later writes
// reuse it without copying old pixels.
class FrameStorage {
public:
    using Snapshot = std::shared_ptr<const FrameBuffer>;

    explicit FrameStorage(
        FrameByteAllocator allocate = allocateFrameBytes) noexcept
        : m_allocate(allocate ? allocate : allocateFrameBytes) {}
    ~FrameStorage() { reset(); }

    FrameStorage(const FrameStorage&) = delete;
    FrameStorage& operator=(const FrameStorage&) = delete;

    // Returns a new frame, or nullptr with no current frame when allocation
    // fails.  Pointers from data() of the replaced frame are not valid after
    // this call.
    FrameBuffer* beginWrite(std::size_t size) noexcept {
        if (size > kMaxFrameBytes)
            return nullptr;
        // Dropping the current frame first lets the request below take back
        // its bytes when no reader holds it.
        m_buffer.reset();
        if (!m_pool || m_pool->closed()) {
            try {
                m_pool = std::make_shared<FrameHostPool>();
            } catch (const std::bad_alloc&) {
                // Unpooled frames until a later write creates the pool.
                m_pool.reset();
            }
        }
        m_buffer = FrameHostPool::create(m_pool, size, m_allocate);
        return m_buffer.get();
    }

    Snapshot snapshot() const noexcept { return m_buffer; }
    void ensureHost() const { if (m_buffer) m_buffer->ensureHost(); }
    void makeHostWritable() { if (m_buffer) m_buffer->makeHostWritable(); }

    std::uint8_t* data() noexcept {
        return m_buffer ? m_buffer->data() : nullptr;
    }
    const std::uint8_t* data() const noexcept {
        return m_buffer ? m_buffer->data() : nullptr;
    }
    std::size_t size() const noexcept {
        return m_buffer ? m_buffer->size() : 0;
    }
    bool empty() const noexcept { return size() == 0; }

    // An unpooled frame for an output beside the current one (a crop or a
    // depth conversion).  If allocation fails, the idle pooled bytes are
    // freed and it is retried once; the pool stays open.
    std::shared_ptr<FrameBuffer> allocateOutput(std::size_t size) noexcept {
        return FrameHostPool::retryReclaimed(m_pool.get(), [&]() noexcept {
            return allocateFrameBufferForOverwrite(size, m_allocate);
        });
    }

    // Frees the idle pooled bytes; the pool stays open.  For a step whose
    // frames are all depth-only, before the renderer allocates its buffers.
    void releaseIdle() noexcept {
        if (m_pool)
            m_pool->clear();
    }

    // Released host allocations held for reuse; for tests.
    std::size_t pooledCount() const noexcept {
        return m_pool ? m_pool->count() : 0;
    }
    std::size_t pooledBytes() const noexcept {
        return m_pool ? m_pool->bytes() : 0;
    }

    // Stage replacement should not pin host memory.  Closing the pool before
    // dropping the current frame frees its bytes, and those of every frame a
    // reader still holds when that reader lets go.  The empty closed pool
    // stays until the next write replaces it.  Any already-published
    // Snapshot remains independently valid.
    void reset() noexcept {
        if (m_pool)
            m_pool->close();
        m_buffer.reset();
    }

private:
    FrameByteAllocator m_allocate;
    std::shared_ptr<FrameHostPool> m_pool;
    std::shared_ptr<FrameBuffer> m_buffer;
};

}  // namespace ovrtx_ovgl_detail

#endif  // OVRTX_OVGL_FRAME_STORAGE_H
