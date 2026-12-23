// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "isaacsim/viewports/presentation/SharedFrameBuffer.hpp"

#include "Pixels.hpp"

#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#if defined(_WIN32)
#    include <Windows.h>
#else
#    include <sys/mman.h>
#    include <sys/stat.h>

#    include <fcntl.h>
#    include <pthread.h>
#    include <unistd.h>
#endif

namespace isaacsim
{
namespace viewports
{
namespace presentation
{
namespace
{
namespace ca = common::array;
constexpr uint64_t g_kMagic = 0x4953414143465231;
constexpr size_t g_kMaxSlots = 16;
constexpr size_t g_kMaxCapacity = 512 * 1024 * 1024;
struct Slot
{
    uint64_t readers = 0;
    uint32_t height = 0;
    uint32_t width = 0;
    uint32_t metadataSize = 0;
    bool depth = false;
    char metadata[4096]{};
};
struct Header
{
    uint64_t magic = g_kMagic;
    uint64_t capacity = 0;
    uint64_t slots = 0;
    int32_t latest = -1;
#if !defined(_WIN32)
    pthread_mutex_t mutex;
#endif
    Slot frames[g_kMaxSlots];
};
// Separate pixel planes from metadata on page boundaries. Small relative page offsets can
// trigger partial-address aliasing in bulk copies, substantially reducing CPU throughput.
constexpr size_t g_kAlignment = 4096;
constexpr size_t g_kHeaderSize = (sizeof(Header) + g_kAlignment - 1) & ~(g_kAlignment - 1);
void validateLayout(size_t capacity, size_t slots)
{
    if (!capacity || capacity > g_kMaxCapacity)
    {
        throw std::invalid_argument("Shared buffer capacity must be in [1, 536870912] bytes (512 MiB), got " +
                                    std::to_string(capacity));
    }
    if (slots < 2 || slots > g_kMaxSlots)
    {
        throw std::invalid_argument("Shared buffer slots must be in [2, 16], got " + std::to_string(slots));
    }
}
#if defined(_WIN32)
HANDLE duplicate(HANDLE handle)
{
    HANDLE result = nullptr;
    if (!DuplicateHandle(GetCurrentProcess(), handle, GetCurrentProcess(), &result, 0, FALSE, DUPLICATE_SAME_ACCESS))
    {
        throw std::system_error(GetLastError(), std::system_category(), "Duplicate shared buffer handle");
    }
    return result;
}
#endif
}
class SharedFrameBuffer::State
{
public:
    Header* header = nullptr;
    size_t mappedSize = 0;
    size_t capacity = 0;
    size_t slots = 0;
    size_t stride = 0;
#if defined(_WIN32)
    HANDLE mapping = nullptr;
    HANDLE mutex = nullptr;
#else
    int mapping = -1;
#endif
    ~State()
    {
#if defined(_WIN32)
        if (header)
        {
            UnmapViewOfFile(header);
        }
        if (mapping)
        {
            CloseHandle(mapping);
        }
        if (mutex)
        {
            CloseHandle(mutex);
        }
#else
        if (header)
        {
            munmap(header, mappedSize);
        }
        if (mapping >= 0)
        {
            ::close(mapping);
        }
#endif
    }
    void lock()
    {
#if defined(_WIN32)
        const auto result = WaitForSingleObject(mutex, INFINITE);
        if (result == WAIT_ABANDONED)
        {
            header->magic = 0;
            ReleaseMutex(mutex);
            throw std::runtime_error("Shared buffer writer exited while holding the lock");
        }
        if (result != WAIT_OBJECT_0)
        {
            throw std::system_error(GetLastError(), std::system_category(), "Lock shared buffer");
        }
        if (header->magic != g_kMagic)
        {
            ReleaseMutex(mutex);
            throw std::runtime_error("Shared buffer was invalidated by a failed writer");
        }
#else
        const int result = pthread_mutex_lock(&header->mutex);
        if (result == EOWNERDEAD)
        {
            // Unlock without marking consistent: subsequent users also reject this potentially partial capture.
            pthread_mutex_unlock(&header->mutex);
        }
        if (result != 0)
        {
            throw std::system_error(result, std::generic_category(), "Lock shared buffer");
        }
#endif
    }
    void unlock() noexcept
    {
#if defined(_WIN32)
        ReleaseMutex(mutex);
#else
        pthread_mutex_unlock(&header->mutex);
#endif
    }
    std::byte* pixels(size_t slot) const
    {
        return reinterpret_cast<std::byte*>(header) + g_kHeaderSize + slot * stride;
    }
};
SharedFrameBuffer::SharedFrameBuffer(size_t capacity, size_t slots) : m_state(std::make_shared<State>())
{
    validateLayout(capacity, slots);
    m_state->capacity = capacity;
    m_state->slots = slots;
    m_state->stride = (capacity + g_kAlignment - 1) & ~(g_kAlignment - 1);
    const auto size = g_kHeaderSize + m_state->stride * slots;
#if defined(_WIN32)
    m_state->mapping = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, static_cast<DWORD>(size >> 32),
                                          static_cast<DWORD>(size), nullptr);
    m_state->mutex = CreateMutexW(nullptr, FALSE, nullptr);
    if (!m_state->mapping || !m_state->mutex)
    {
        throw std::system_error(GetLastError(), std::system_category(), "Create shared buffer");
    }
    auto* address = MapViewOfFile(m_state->mapping, FILE_MAP_ALL_ACCESS, 0, 0, size);
    if (!address)
    {
        throw std::system_error(GetLastError(), std::system_category(), "Map shared buffer");
    }
#else
    m_state->mapping = memfd_create("isaacsim-frames", MFD_CLOEXEC | MFD_ALLOW_SEALING);
    if (m_state->mapping < 0 || ftruncate(m_state->mapping, size) != 0)
    {
        throw std::system_error(errno, std::generic_category(), "Allocate shared buffer");
    }
    if (fcntl(m_state->mapping, F_ADD_SEALS, F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL) != 0)
    {
        throw std::system_error(errno, std::generic_category(), "Seal shared buffer dimensions");
    }
    auto* address = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, m_state->mapping, 0);
    if (address == MAP_FAILED)
    {
        throw std::system_error(errno, std::generic_category(), "Map shared buffer");
    }
#endif
    m_state->mappedSize = size;
    m_state->header = new (address) Header{};
    m_state->header->capacity = capacity;
    m_state->header->slots = slots;
#if !defined(_WIN32)
    pthread_mutexattr_t attributes;
    int result = pthread_mutexattr_init(&attributes);
    if (result != 0)
    {
        throw std::system_error(result, std::generic_category(), "Create shared mutex attributes");
    }
    result = pthread_mutexattr_setpshared(&attributes, PTHREAD_PROCESS_SHARED);
    if (!result)
    {
        result = pthread_mutexattr_setrobust(&attributes, PTHREAD_MUTEX_ROBUST);
    }
    if (!result)
    {
        result = pthread_mutex_init(&m_state->header->mutex, &attributes);
    }
    pthread_mutexattr_destroy(&attributes);
    if (result)
    {
        throw std::system_error(result, std::generic_category(), "Create shared buffer mutex");
    }
#endif
}
SharedFrameBuffer::SharedFrameBuffer(SharedBufferHandles handles) : m_state(std::make_shared<State>())
{
#if defined(_WIN32)
    m_state->mapping = duplicate(reinterpret_cast<HANDLE>(handles.memory));
    m_state->mutex = duplicate(reinterpret_cast<HANDLE>(handles.synchronization));
    auto* address = MapViewOfFile(m_state->mapping, FILE_MAP_ALL_ACCESS, 0, 0, 0);
    if (!address)
    {
        throw std::system_error(GetLastError(), std::system_category(), "Attach shared buffer");
    }
    m_state->header = static_cast<Header*>(address);
    MEMORY_BASIC_INFORMATION information{};
    if (!VirtualQuery(address, &information, sizeof(information)))
    {
        throw std::system_error(GetLastError(), std::system_category(), "Query shared buffer");
    }
    m_state->mappedSize = information.RegionSize;
#else
    if (handles.memory < 0 || handles.memory > INT32_MAX)
    {
        throw std::invalid_argument("Invalid shared buffer descriptor: " + std::to_string(handles.memory));
    }
    m_state->mapping = fcntl(static_cast<int>(handles.memory), F_DUPFD_CLOEXEC, 0);
    if (m_state->mapping < 0)
    {
        throw std::system_error(errno, std::generic_category(), "Duplicate shared buffer");
    }
    struct stat info
    {
    };
    if (fstat(m_state->mapping, &info) != 0)
    {
        throw std::system_error(errno, std::generic_category(), "Query shared buffer");
    }
    if (info.st_size < static_cast<int64_t>(g_kHeaderSize) ||
        info.st_size > static_cast<int64_t>(g_kHeaderSize + g_kMaxCapacity * g_kMaxSlots))
    {
        throw std::invalid_argument("Invalid shared buffer mapping size: " + std::to_string(info.st_size) + " bytes");
    }
    const auto seals = fcntl(m_state->mapping, F_GET_SEALS);
    if (seals < 0 || (seals & (F_SEAL_GROW | F_SEAL_SHRINK)) != (F_SEAL_GROW | F_SEAL_SHRINK))
    {
        throw std::invalid_argument("Shared buffer must have sealed dimensions");
    }
    m_state->mappedSize = info.st_size;
    auto* address = mmap(nullptr, m_state->mappedSize, PROT_READ | PROT_WRITE, MAP_SHARED, m_state->mapping, 0);
    if (address == MAP_FAILED)
    {
        throw std::system_error(errno, std::generic_category(), "Attach shared buffer");
    }
    m_state->header = static_cast<Header*>(address);
#endif
    if (m_state->mappedSize < g_kHeaderSize || m_state->header->magic != g_kMagic)
    {
        throw std::invalid_argument("Unsupported shared buffer format");
    }
    validateLayout(m_state->header->capacity, m_state->header->slots);
    m_state->capacity = m_state->header->capacity;
    m_state->slots = m_state->header->slots;
    m_state->stride = (m_state->capacity + g_kAlignment - 1) & ~(g_kAlignment - 1);
    if (g_kHeaderSize + m_state->stride * m_state->slots > m_state->mappedSize)
    {
        throw std::invalid_argument("Truncated shared buffer");
    }
}
SharedFrameBuffer::~SharedFrameBuffer() = default;
SharedBufferHandles SharedFrameBuffer::getHandles() const
{
#if defined(_WIN32)
    return { reinterpret_cast<int64_t>(m_state->mapping), reinterpret_cast<int64_t>(m_state->mutex) };
#else
    return { m_state->mapping, -1 };
#endif
}
bool SharedFrameBuffer::publish(const manager::ViewportFrame& frame)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.presentation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "SharedFrameBuffer.publish");

    const auto metadata = manager::describeFrame(frame).dump();
    if (metadata.size() > sizeof(Slot::metadata))
    {
        throw std::invalid_argument("Capture metadata must fit in 4096 bytes, got " + std::to_string(metadata.size()));
    }
    const auto pixels = manager::readPixels(frame).contiguous();
    const auto& shape = pixels.shape();
    if (pixels.dtype() != ca::Dtype::UInt8() || shape.ndim() != 3 || shape[2] != 4 || shape[0] < 1 || shape[1] < 1 ||
        shape[0] > INT32_MAX || shape[1] > INT32_MAX)
    {
        throw std::invalid_argument("Shared buffers require uint8 pixels of shape (H, W, 4), got " +
                                    describePixels(pixels));
    }
    std::optional<ca::Array> depth;
    if (frame.depth)
    {
        const auto& storage = frame.depth->storage;
        if (!storage.pixels || storage.memory != "cpu" || storage.pixels->device() != ca::Device::Cpu())
        {
            throw std::invalid_argument(
                "Shared buffers require depth pixels in CPU memory, got " +
                (storage.pixels ? describePixels(*storage.pixels) + " in memory " + storage.memory : "no depth pixels"));
        }
        if (storage.waitReady)
        {
            storage.waitReady();
        }
        depth = storage.pixels->contiguous();
        if (depth->dtype() != ca::Dtype::Float32() || depth->shape().ndim() != 2 || depth->shape()[0] != shape[0] ||
            depth->shape()[1] != shape[1])
        {
            throw std::invalid_argument("Depth must be float32 with the same dimensions as color " + shape.toString() +
                                        ", got " + describePixels(*depth));
        }
    }
    const auto bytes = static_cast<uint64_t>(shape[0]) * shape[1] * 4;
    if (bytes > m_state->capacity / (depth ? 2 : 1))
    {
        throw std::invalid_argument(
            (depth ? "Color and depth of " + std::to_string(bytes * 2) : "Image of " + std::to_string(bytes)) +
            " bytes exceed the shared buffer capacity of " + std::to_string(m_state->capacity) + " bytes");
    }
    std::lock_guard<State> guard(*m_state);
    auto& header = *m_state->header;
    for (size_t index = 0; index < m_state->slots; ++index)
    {
        auto& slot = header.frames[index];
        if (static_cast<int32_t>(index) == header.latest || slot.readers)
        {
            continue;
        }
        std::memcpy(m_state->pixels(index), pixels.data(), bytes);
        if (depth)
        {
            std::memcpy(m_state->pixels(index) + bytes, std::as_const(*depth).data(), bytes);
        }
        std::memcpy(slot.metadata, metadata.data(), metadata.size());
        slot.metadataSize = metadata.size();
        slot.width = shape[1];
        slot.height = shape[0];
        slot.depth = depth.has_value();
        header.latest = index;
        return true;
    }
    return false;
}
std::optional<manager::ViewportFrame> SharedFrameBuffer::readFrame() const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.presentation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "SharedFrameBuffer.readFrame");

    std::unique_lock<State> guard(*m_state);
    auto& header = *m_state->header;
    const auto index = header.latest;
    if (index < 0)
    {
        return std::nullopt;
    }
    if (static_cast<uint64_t>(index) >= m_state->slots)
    {
        throw std::runtime_error("Invalid shared frame slot");
    }
    auto& slot = header.frames[index];
    const uint64_t bytes = static_cast<uint64_t>(slot.width) * slot.height * 4;
    if (!bytes || bytes > m_state->capacity / (slot.depth ? 2 : 1) || slot.metadataSize > sizeof(slot.metadata) ||
        slot.readers == UINT64_MAX)
    {
        throw std::runtime_error("Invalid shared frame layout");
    }
    const auto metadata = manager::Metadata::parse(slot.metadata, slot.metadata + slot.metadataSize);
    // One shared lease owns both arrays. Any retained slice keeps this control block alive.
    auto state = m_state;
    auto active = std::make_shared<bool>(false);
    std::shared_ptr<std::byte[]> owner(m_state->pixels(index),
                                       [state, index, active](std::byte*) noexcept
                                       {
                                           if (!*active)
                                           {
                                               return;
                                           }
                                           try
                                           {
                                               std::lock_guard<State> leaseGuard(*state);
                                               --state->header->frames[index].readers;
                                           }
                                           catch (...)
                                           {
                                           } // A dead producer permanently invalidates its robust mutex.
                                       });
    ++slot.readers;
    *active = true;
    const auto width = slot.width, height = slot.height;
    const auto hasDepth = slot.depth;
    const auto capacity = m_state->capacity;
    guard.unlock();
    auto makeArray = [&](ca::Shape shape, ca::Dtype dtype, size_t offset)
    {
        const auto array = ca::Array::fromBuffer(owner, capacity, shape, dtype, ca::Device::Cpu(), offset);
        return ca::fromDLPackVersioned(ca::toDLPackVersioned(array));
    };
    manager::FrameStorage color{
        makeArray(ca::Shape{ height, width, uint32_t(4) }, ca::Dtype::UInt8(), 0), owner, {}, "cpu"
    };
    std::optional<manager::FrameStorage> depth;
    if (hasDepth)
    {
        depth =
            manager::FrameStorage{ makeArray(ca::Shape{ height, width }, ca::Dtype::Float32(), bytes), owner, {}, "cpu" };
    }
    return manager::restoreFrame(metadata, std::move(color), std::move(depth));
}
}
}
}
