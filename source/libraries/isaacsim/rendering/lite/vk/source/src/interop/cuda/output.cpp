// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <ovr/interop/cuda_output.h>
#include <ovr/interop/opaque_fd.h>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <dlfcn.h>
#include <unistd.h>
#include <cuda.h>
namespace {
struct Driver {
  void *library{};
#define ENTRY(name)                                                            \
  decltype(&name) name##Fn {}
  ENTRY(cuInit);
  ENTRY(cuDeviceGetCount);
  ENTRY(cuDeviceGet);
  ENTRY(cuDeviceGetUuid);
  ENTRY(cuDevicePrimaryCtxRetain);
  ENTRY(cuDevicePrimaryCtxRelease);
  ENTRY(cuCtxPushCurrent);
  ENTRY(cuCtxPopCurrent);
  ENTRY(cuImportExternalMemory);
  ENTRY(cuExternalMemoryGetMappedBuffer);
  ENTRY(cuDestroyExternalMemory);
  ENTRY(cuMemFree);
  ENTRY(cuMemAlloc);
  ENTRY(cuMemcpyHtoD);
  ENTRY(cuStreamSynchronize);
  ENTRY(cuEventSynchronize);
  ENTRY(cuGetErrorString);
#undef ENTRY
  Driver() {
    library = dlopen("libcuda.so.1", RTLD_NOW | RTLD_LOCAL | RTLD_NODELETE);
    if (!library)
      throw std::runtime_error("CUDA driver unavailable");
#define STRING_IMPL(x) #x
#define STRING(x) STRING_IMPL(x)
#define LOAD(name)                                                             \
  do {                                                                         \
    name##Fn =                                                                 \
        reinterpret_cast<decltype(&name)>(dlsym(library, STRING(name)));       \
    if (!name##Fn)                                                             \
      throw std::runtime_error("Missing CUDA driver entry " STRING(name));     \
  } while (false)
    LOAD(cuInit);
    LOAD(cuDeviceGetCount);
    LOAD(cuDeviceGet);
    LOAD(cuDeviceGetUuid);
    LOAD(cuDevicePrimaryCtxRetain);
    LOAD(cuDevicePrimaryCtxRelease);
    LOAD(cuCtxPushCurrent);
    LOAD(cuCtxPopCurrent);
    LOAD(cuImportExternalMemory);
    LOAD(cuExternalMemoryGetMappedBuffer);
    LOAD(cuDestroyExternalMemory);
    LOAD(cuMemFree);
    LOAD(cuMemAlloc);
    LOAD(cuMemcpyHtoD);
    LOAD(cuStreamSynchronize);
    LOAD(cuEventSynchronize);
    LOAD(cuGetErrorString);
#undef LOAD
#undef STRING
#undef STRING_IMPL
  }
  void check(CUresult result) {
    if (result == CUDA_SUCCESS)
      return;
    const char *message = nullptr;
    cuGetErrorStringFn(result, &message);
    throw std::runtime_error(message ? message : "CUDA driver failure");
  }
};
Driver &driver() {
  static Driver value;
  return value;
}
struct ContextScope {
  Driver &d;
  explicit ContextScope(CUcontext context) : d(driver()) {
    d.check(d.cuCtxPushCurrentFn(context));
  }
  ~ContextScope() {
    CUcontext previous{};
    d.cuCtxPopCurrentFn(&previous);
  }
};
} // namespace
namespace ovr {
struct ImportedBuffer {
  ExportedColor exported;
  const void *host{};
  size_t bytes{};
  CUdevice device{};
  CUcontext context{};
  CUexternalMemory external{};
  CUdeviceptr pointer{};
  std::mutex mutex;
  explicit ImportedBuffer(ExportedColor value) : exported(value) {}
  ImportedBuffer(const void *source, size_t count)
      : host(source), bytes(count) {}
  ~ImportedBuffer() {
    if (exported.fd >= 0)
      close(exported.fd);
    if (!context)
      return;
    auto &d = driver();
    if (d.cuCtxPushCurrentFn(context) == CUDA_SUCCESS) {
      if (pointer)
        d.cuMemFreeFn(pointer);
      if (external)
        d.cuDestroyExternalMemoryFn(external);
      CUcontext previous{};
      d.cuCtxPopCurrentFn(&previous);
    }
    d.cuDevicePrimaryCtxReleaseFn(device);
  }
  void init() {
    std::lock_guard lock(mutex);
    if (pointer)
      return;
    auto &d = driver();
    d.check(d.cuInitFn(0));
    struct Fd {
      int fd{-1};
      ~Fd() {
        if (fd >= 0)
          close(fd);
      }
    } fd;
    if (!host) {
      fd.fd = exported.fd;
      exported.fd = -1;
    }
    int count = 0;
    d.check(d.cuDeviceGetCountFn(&count));
    bool matched = false;
    for (int i = 0; i < count; ++i) {
      CUdevice candidate;
      CUuuid uuid;
      d.check(d.cuDeviceGetFn(&candidate, i));
      d.check(d.cuDeviceGetUuidFn(&uuid, candidate));
      if (host ||
          std::memcmp(uuid.bytes, exported.deviceUUID.data(), 16) == 0) {
        device = candidate;
        matched = true;
        break;
      }
    }
    if (!matched)
      throw std::runtime_error("No matching CUDA output device");
    // Retry after failure without retaining the primary context twice.
    if (!context)
      d.check(d.cuDevicePrimaryCtxRetainFn(&context, device));
    ContextScope scope(context);
    if (host) {
      CUdeviceptr allocated{};
      d.check(d.cuMemAllocFn(&allocated, bytes));
      auto status = d.cuMemcpyHtoDFn(allocated, host, bytes);
      // Pageable host uploads can return after staging, before the DMA ends.
      // Publish a ready pointer even to a non-blocking consumer stream.
      if (status == CUDA_SUCCESS)
        status = d.cuStreamSynchronizeFn(nullptr);
      if (status != CUDA_SUCCESS) {
        d.cuMemFreeFn(allocated);
        d.check(status);
      }
      pointer = allocated;
    } else {
      CUDA_EXTERNAL_MEMORY_HANDLE_DESC desc{};
      desc.type = CU_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD;
      desc.handle.fd = fd.fd;
      desc.size = exported.allocationBytes;
      desc.flags = CUDA_EXTERNAL_MEMORY_DEDICATED;
      d.check(d.cuImportExternalMemoryFn(&external, &desc));
      fd.fd = -1;
      CUDA_EXTERNAL_MEMORY_BUFFER_DESC buffer{};
      buffer.size = exported.pixelBytes;
      auto status =
          d.cuExternalMemoryGetMappedBufferFn(&pointer, external, &buffer);
      if (status != CUDA_SUCCESS) {
        d.cuDestroyExternalMemoryFn(external);
        external = nullptr;
        pointer = 0;
        d.check(status);
      }
      bytes = exported.pixelBytes;
    }
  }
};
struct CudaOutput::Impl {
  ColorBuffer color;
  const void *host{};
  size_t bytes{};
  std::shared_ptr<ImportedBuffer> imported;
  std::mutex mutex;
  explicit Impl(ColorBuffer value) : color(std::move(value)) {}
  Impl(const void *source, size_t count) : host(source), bytes(count) {}
  void init() {
    std::lock_guard lock(mutex);
    if (imported)
      return;
    if (!host) {
      auto* interop = color.interface<OpaqueFdColor>();
      if (!interop) throw std::runtime_error("CUDA import requires OPAQUE_FD color storage");
      auto cached = interop->cachedExternalMapping();
      if (cached) {
        imported = std::static_pointer_cast<ImportedBuffer>(cached);
        return;
      }
    }
    auto candidate =
        host ? std::make_shared<ImportedBuffer>(host, bytes)
             : std::make_shared<ImportedBuffer>(ExportedColor{});
    if (!host) candidate->exported = exportOpaqueFd(color);
    candidate->init();
    if (!host)
      color.interface<OpaqueFdColor>()->cacheExternalMapping(candidate);
    imported = std::move(candidate);
  }
};
CudaOutput::CudaOutput(ColorBuffer color)
    : impl(std::make_unique<Impl>(std::move(color))) {}
CudaOutput::CudaOutput(const void *host, size_t bytes)
    : impl(std::make_unique<Impl>(host, bytes)) {}
CudaOutput::~CudaOutput() = default;
uint64_t CudaOutput::pointer() {
  impl->init();
  return impl->imported->pointer;
}
int CudaOutput::device() {
  impl->init();
  return impl->imported->device;
}
void CudaOutput::synchronize(uintptr_t stream, uintptr_t event) {
  if (!stream && !event)
    return;
  impl->init();
  ContextScope scope(impl->imported->context);
  auto &d = driver();
  if (event)
    d.check(d.cuEventSynchronizeFn(reinterpret_cast<CUevent>(event)));
  if (stream)
    d.check(d.cuStreamSynchronizeFn(
        stream == 1 ? nullptr : reinterpret_cast<CUstream>(stream)));
}
} // namespace ovr
