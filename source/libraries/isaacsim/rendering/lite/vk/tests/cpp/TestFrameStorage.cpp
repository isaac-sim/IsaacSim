// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "provider/frame_storage.h"

#include <doctest/doctest.h>
#include <ovr/frame.h>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <span>
#include <vector>

namespace
{
using ovrtx_ovgl_detail::FrameBuffer;
using ovrtx_ovgl_detail::FrameHostPool;
using ovrtx_ovgl_detail::FrameStorage;
using ovrtx_ovgl_detail::kMaxIdleWrites;
using ovrtx_ovgl_detail::kMaxPooledFrames;

// Every allocation attempt is counted, and the pooled bytes of g_observed are recorded at each one.
size_t g_attempts = 0;
size_t g_allocations = 0;
std::vector<std::size_t> g_pooledAtAttempt;
const FrameStorage* g_observed = nullptr;
bool g_failAllocations = false;
// When set, allocation fails while g_observed still pools idle bytes, as it would at an address-space limit that only
// those bytes exceed.
bool g_failWhilePooled = false;
// When set, the second attempt first drops this snapshot, as a reader on another thread might during the retry.
FrameStorage::Snapshot* g_dropOnSecondAttempt = nullptr;

std::uint8_t* countingAllocate(std::size_t size) noexcept
{
    ++g_attempts;
    if (g_dropOnSecondAttempt && g_attempts == 2)
    {
        g_dropOnSecondAttempt->reset();
    }
    const std::size_t pooled = g_observed ? g_observed->pooledBytes() : 0;
    g_pooledAtAttempt.push_back(pooled);
    if (g_failAllocations || (g_failWhilePooled && pooled > 0))
    {
        return nullptr;
    }
    ++g_allocations;
    return ovrtx_ovgl_detail::allocateFrameBytes(size);
}

void resetAllocator()
{
    g_attempts = 0;
    g_allocations = 0;
    g_pooledAtAttempt.clear();
    g_observed = nullptr;
    g_failAllocations = false;
    g_failWhilePooled = false;
    g_dropOnSecondAttempt = nullptr;
}

struct AllocatorScope
{
    AllocatorScope()
    {
        resetAllocator();
    }
    ~AllocatorScope()
    {
        resetAllocator();
    }
};

struct TrackedStorage : ovr::ColorStorage
{
    explicit TrackedStorage(bool* alive) : alive(alive)
    {
        *alive = true;
    }
    ~TrackedStorage() override
    {
        *alive = false;
    }
    void copyToHost(std::span<uint8_t>) const override
    {
    }
    bool* alive;
};

struct TrackedMapping : ovrtx_ovgl_detail::FrameMapping
{
    explicit TrackedMapping(bool* alive) : alive(alive)
    {
        *alive = true;
    }
    ~TrackedMapping() override
    {
        *alive = false;
    }
    bool* alive;
};

FrameBuffer* writeFilled(FrameStorage& storage, std::size_t size, std::uint8_t tag)
{
    FrameBuffer* frame = storage.beginWrite(size);
    if (frame && size != 0)
    {
        std::memset(frame->data(), tag, size);
    }
    return frame;
}

bool filledWith(const FrameBuffer& frame, std::uint8_t tag)
{
    for (std::size_t i = 0; i < frame.size(); ++i)
    {
        if (frame.data()[i] != tag)
        {
            return false;
        }
    }
    return true;
}

// Pools one released 64-byte allocation, with a 64-byte current frame that no reader holds.
void poolOneAllocation(FrameStorage& storage)
{
    REQUIRE(writeFilled(storage, 64, 1) != nullptr);
    auto reader = storage.snapshot();
    REQUIRE(writeFilled(storage, 64, 2) != nullptr);
    reader.reset();
    REQUIRE(storage.pooledCount() == 1);
}
}

TEST_CASE("FrameStorage never writes into a frame a reader holds")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    const FrameBuffer* first = writeFilled(storage, 64, 0xAA);
    REQUIRE(first != nullptr);
    auto reader = storage.snapshot();

    const FrameBuffer* second = writeFilled(storage, 64, 0xBB);
    REQUIRE(second != nullptr);
    CHECK(second != first);
    CHECK(second->data() != first->data());
    CHECK(reader.get() == first);
    CHECK(filledWith(*reader, 0xAA));
    CHECK(g_allocations == 2);
}

TEST_CASE("FrameStorage reuses the host bytes of released frames without allocating")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);

    // A frame no reader holds returns its bytes when the next write replaces it.
    const FrameBuffer* first = writeFilled(storage, 64, 1);
    REQUIRE(first != nullptr);
    const std::uint8_t* unshared = first->data();
    const FrameBuffer* second = writeFilled(storage, 64, 2);
    REQUIRE(second != nullptr);
    CHECK(second->data() == unshared);
    CHECK(g_allocations == 1);

    // A held frame returns its bytes when its last reader drops it, and a later write takes them back.
    auto reader = storage.snapshot();
    const std::uint8_t* held = reader->data();
    REQUIRE(writeFilled(storage, 64, 3) != nullptr);
    CHECK(g_allocations == 2);
    CHECK(storage.pooledCount() == 0);
    reader.reset();
    CHECK(storage.pooledCount() == 1);
    auto current = storage.snapshot();
    const FrameBuffer* smaller = writeFilled(storage, 32, 4);
    REQUIRE(smaller != nullptr);
    CHECK(smaller->data() == held);
    CHECK(storage.size() == 32);
    CHECK(g_allocations == 2);
}

TEST_CASE("FrameStorage takes the smallest pooled allocation that holds the request")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    REQUIRE(storage.beginWrite(1024) != nullptr);
    auto large = storage.snapshot();
    REQUIRE(storage.beginWrite(16) != nullptr);
    auto small = storage.snapshot();
    const std::uint8_t* smallBytes = small->data();
    REQUIRE(storage.beginWrite(0) != nullptr);
    large.reset();
    small.reset();
    REQUIRE(storage.pooledCount() == 2);

    const FrameBuffer* frame = storage.beginWrite(16);
    REQUIRE(frame != nullptr);
    CHECK(frame->data() == smallBytes);
    CHECK(storage.pooledCount() == 1);
    CHECK(g_allocations == 2);
}

TEST_CASE("FrameStorage releases a replaced frame's device storage and mapping when its last reader drops it")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    bool storageAlive = false;
    bool mappingAlive = false;
    FrameBuffer* first = storage.beginWrite(64);
    REQUIRE(first != nullptr);
    first->gpu = ovr::ColorBuffer(std::make_shared<TrackedStorage>(&storageAlive));
    first->hostReady = false;
    auto reader = storage.snapshot();
    reader->mapping = std::make_shared<TrackedMapping>(&mappingAlive);

    // The reader keeps the replaced frame's device state.
    REQUIRE(storage.beginWrite(64) != nullptr);
    CHECK(storageAlive);
    CHECK(mappingAlive);

    // Dropping it releases that state at once, with no further write.
    reader.reset();
    CHECK_FALSE(storageAlive);
    CHECK_FALSE(mappingAlive);
}

TEST_CASE("FrameStorage pools at most eight released allocations")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    std::vector<FrameStorage::Snapshot> small;
    for (std::size_t i = 0; i < kMaxPooledFrames + 1; ++i)
    {
        REQUIRE(storage.beginWrite(8) != nullptr);
        small.push_back(storage.snapshot());
    }
    // Larger requests raise the byte cap well above the small frames' bytes, so only the count bound applies.
    std::vector<FrameStorage::Snapshot> large;
    for (std::size_t i = 0; i < kMaxPooledFrames; ++i)
    {
        REQUIRE(storage.beginWrite(64) != nullptr);
        large.push_back(storage.snapshot());
    }
    small.clear();
    CHECK(storage.pooledCount() == kMaxPooledFrames);
    CHECK(storage.pooledBytes() == 8 * kMaxPooledFrames);
}

TEST_CASE("FrameStorage pools no more bytes than its last eight requests, freeing the oldest first")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    REQUIRE(storage.beginWrite(120) != nullptr);
    auto older = storage.snapshot();
    REQUIRE(storage.beginWrite(80) != nullptr);
    auto newer = storage.snapshot();
    REQUIRE(storage.beginWrite(0) != nullptr);
    older.reset();
    newer.reset();
    REQUIRE(storage.pooledBytes() == 200);

    // Empty writes take nothing. While both requests stay among the last eight, both entries stay pooled.
    for (std::size_t write = 3; write < kMaxPooledFrames; ++write)
    {
        REQUIRE(storage.beginWrite(0) != nullptr);
        CHECK(storage.pooledBytes() == 200);
    }
    // The 120-byte request leaves the window, so the cap falls to 80 bytes and the older entry is freed.
    REQUIRE(storage.beginWrite(0) != nullptr);
    CHECK(storage.pooledBytes() == 80);
    REQUIRE(storage.beginWrite(0) != nullptr);
    CHECK(storage.pooledBytes() == 0);
}

TEST_CASE("FrameStorage frees a pooled allocation that no write takes for sixteen writes")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    poolOneAllocation(storage);
    std::vector<FrameStorage::Snapshot> readers{ storage.snapshot() };

    // Held 128-byte writes cannot take the 64-byte entry.
    for (std::uint64_t write = 0; write < kMaxIdleWrites; ++write)
    {
        REQUIRE(storage.beginWrite(128) != nullptr);
        readers.push_back(storage.snapshot());
    }
    CHECK(storage.pooledCount() == 1);
    REQUIRE(storage.beginWrite(128) != nullptr);
    CHECK(storage.pooledCount() == 0);
}

TEST_CASE("FrameStorage reset empties its pool, keeps published snapshots valid and opens a new pool on the next write")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    REQUIRE(writeFilled(storage, 16, 1) != nullptr);
    auto heldFirst = storage.snapshot();
    REQUIRE(writeFilled(storage, 16, 2) != nullptr);
    auto heldSecond = storage.snapshot();
    REQUIRE(writeFilled(storage, 16, 3) != nullptr);
    auto released = storage.snapshot();
    REQUIRE(writeFilled(storage, 16, 4) != nullptr);
    released.reset();
    CHECK(storage.pooledCount() == 1);

    storage.reset();
    CHECK(storage.empty());
    CHECK(storage.pooledCount() == 0);
    // Published snapshots stay valid, and dropping them does not refill the pool. That their bytes are freed, not kept
    // by the closed pool, is tested on FrameHostPool directly below.
    heldFirst.reset();
    CHECK(storage.pooledCount() == 0);
    CHECK(filledWith(*heldSecond, 2));
    heldSecond.reset();
    CHECK(storage.pooledCount() == 0);

    // The next write opens a new pool.
    REQUIRE(writeFilled(storage, 16, 5) != nullptr);
    auto current = storage.snapshot();
    REQUIRE(writeFilled(storage, 16, 6) != nullptr);
    current.reset();
    CHECK(storage.pooledCount() == 1);
}

TEST_CASE("A closed FrameHostPool frees its entries and every later return")
{
    AllocatorScope scope;
    auto pool = std::make_shared<FrameHostPool>();
    auto returnedBefore = FrameHostPool::create(pool, 16, countingAllocate);
    auto returnedAfter = FrameHostPool::create(pool, 16, countingAllocate);
    REQUIRE(returnedBefore.get() != nullptr);
    REQUIRE(returnedAfter.get() != nullptr);
    returnedBefore.reset();
    CHECK(pool->count() == 1);

    pool->close();
    CHECK(pool->closed());
    CHECK(pool->count() == 0);
    returnedAfter.reset();
    CHECK(pool->count() == 0);
    CHECK(pool->bytes() == 0);
}

TEST_CASE("FrameStorage leaves no current frame when allocation fails")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    REQUIRE(writeFilled(storage, 16, 7) != nullptr);
    auto reader = storage.snapshot();

    g_failAllocations = true;
    CHECK(storage.beginWrite(1024) == nullptr);
    CHECK(storage.snapshot().get() == nullptr);
    CHECK(storage.empty());
    CHECK(filledWith(*reader, 7));
    g_failAllocations = false;

    REQUIRE(storage.beginWrite(1024) != nullptr);
    CHECK(storage.size() == 1024);
}

TEST_CASE("FrameStorage frees idle pooled bytes and retries once when allocation fails")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    poolOneAllocation(storage);

    // No pooled allocation holds 256 bytes. The first attempt sees pooled bytes and fails; the retry sees none.
    g_observed = &storage;
    g_failWhilePooled = true;
    g_attempts = 0;
    g_pooledAtAttempt.clear();
    FrameBuffer* frame = storage.beginWrite(256);
    REQUIRE(frame != nullptr);
    CHECK(frame->size() == 256);
    CHECK(g_attempts == 2);
    REQUIRE(g_pooledAtAttempt.size() == 2);
    CHECK(g_pooledAtAttempt[0] > 0);
    CHECK(g_pooledAtAttempt[1] == 0);
    CHECK(storage.pooledCount() == 0);

    // The pool stays open: a released frame is pooled again.
    g_failWhilePooled = false;
    auto current = storage.snapshot();
    REQUIRE(writeFilled(storage, 256, 3) != nullptr);
    current.reset();
    CHECK(storage.pooledCount() == 1);
}

TEST_CASE("FrameStorage frees a frame a reader drops during the retry instead of pooling it")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    poolOneAllocation(storage);
    auto reader = storage.snapshot();

    // The second attempt drops the reader before it allocates. Pooling that frame would refill the pool and fail it.
    g_observed = &storage;
    g_failWhilePooled = true;
    g_dropOnSecondAttempt = &reader;
    g_attempts = 0;
    REQUIRE(storage.beginWrite(256) != nullptr);
    CHECK(g_attempts == 2);
    CHECK(reader.get() == nullptr);
    CHECK(storage.pooledCount() == 0);

    // Returns are pooled again once the retry ends.
    g_failWhilePooled = false;
    g_dropOnSecondAttempt = nullptr;
    auto current = storage.snapshot();
    REQUIRE(storage.beginWrite(256) != nullptr);
    current.reset();
    CHECK(storage.pooledCount() == 1);
}

TEST_CASE("FrameStorage output frames are unpooled and reclaim idle pooled bytes only when allocation fails")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    poolOneAllocation(storage);
    g_observed = &storage;

    // An allocation that succeeds leaves the pool alone.
    g_attempts = 0;
    auto first = storage.allocateOutput(32);
    REQUIRE(first.get() != nullptr);
    CHECK(g_attempts == 1);
    CHECK(storage.pooledCount() == 1);
    // Dropping an output frame does not pool its bytes.
    first.reset();
    CHECK(storage.pooledCount() == 1);

    // One that fails frees the idle bytes and retries.
    g_failWhilePooled = true;
    g_attempts = 0;
    g_pooledAtAttempt.clear();
    auto second = storage.allocateOutput(32);
    REQUIRE(second.get() != nullptr);
    CHECK(second->size() == 32);
    CHECK(g_attempts == 2);
    REQUIRE(g_pooledAtAttempt.size() == 2);
    CHECK(g_pooledAtAttempt[0] > 0);
    CHECK(g_pooledAtAttempt[1] == 0);
    CHECK(storage.pooledCount() == 0);
}

TEST_CASE("FrameStorage releaseIdle frees pooled bytes and keeps pooling")
{
    AllocatorScope scope;
    FrameStorage storage(countingAllocate);
    poolOneAllocation(storage);

    storage.releaseIdle();
    CHECK(storage.pooledCount() == 0);
    CHECK(storage.pooledBytes() == 0);

    auto current = storage.snapshot();
    REQUIRE(writeFilled(storage, 64, 3) != nullptr);
    current.reset();
    CHECK(storage.pooledCount() == 1);
}
