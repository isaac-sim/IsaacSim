// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Test stand-in for both nvJPEG and the CUDA runtime: NvJpegEncoder tests load it as each library. Every entry point
// succeeds without touching a GPU and an encode produces an empty bitstream. fakeNvJpegQuality() reports the quality
// that the encoder last set. fakeNvJpegCopyDevice() and fakeNvJpegFreeDevice() report the CUDA device that was current
// in the last cudaMemcpy (encode) and cudaFree (close) call, as the real CUDA driver's cuCtxGetDevice reports it, or
// -1 when the driver or a current context is unavailable. fakeNvJpegReset() sets both recorded devices back to -1.
#include <cstddef>

#if defined(_WIN32)
#    include <windows.h>
#    define FAKE_NVJPEG_EXPORT extern "C" __declspec(dllexport)
#else
#    include <dlfcn.h>
#    define FAKE_NVJPEG_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace
{
int g_quality = 0;
int g_copyDevice = -1;
int g_freeDevice = -1;
// Any non-null address serves as an opaque handle or device allocation; nothing dereferences it.
int g_handle = 0;

// The device of the calling thread's current context, which is the device that a real CUDA runtime call would use.
int currentDevice()
{
    using GetDevice = int (*)(int*);
    static const GetDevice s_kGetDevice = []() -> GetDevice
    {
#if defined(_WIN32)
        const HMODULE driver = LoadLibraryA("nvcuda.dll");
        return driver ? reinterpret_cast<GetDevice>(GetProcAddress(driver, "cuCtxGetDevice")) : nullptr;
#else
        void* driver = dlopen("libcuda.so.1", RTLD_NOW | RTLD_LOCAL);
        return driver ? reinterpret_cast<GetDevice>(dlsym(driver, "cuCtxGetDevice")) : nullptr;
#endif
    }();
    int device = -1;
    return s_kGetDevice && s_kGetDevice(&device) == 0 ? device : -1;
}
}

FAKE_NVJPEG_EXPORT int fakeNvJpegQuality()
{
    return g_quality;
}
FAKE_NVJPEG_EXPORT int fakeNvJpegCopyDevice()
{
    return g_copyDevice;
}
FAKE_NVJPEG_EXPORT int fakeNvJpegFreeDevice()
{
    return g_freeDevice;
}
FAKE_NVJPEG_EXPORT void fakeNvJpegReset()
{
    g_copyDevice = -1;
    g_freeDevice = -1;
}
FAKE_NVJPEG_EXPORT int nvjpegCreateSimple(void** handle)
{
    *handle = &g_handle;
    return 0;
}
FAKE_NVJPEG_EXPORT int nvjpegEncoderStateCreate(void*, void** state, void*)
{
    *state = &g_handle;
    return 0;
}
FAKE_NVJPEG_EXPORT int nvjpegEncoderParamsCreate(void*, void** params, void*)
{
    *params = &g_handle;
    return 0;
}
FAKE_NVJPEG_EXPORT int nvjpegEncoderParamsSetQuality(void*, int quality, void*)
{
    g_quality = quality;
    return 0;
}
FAKE_NVJPEG_EXPORT int nvjpegEncoderParamsSetSamplingFactors(void*, int, void*)
{
    return 0;
}
FAKE_NVJPEG_EXPORT int nvjpegDestroy(void*)
{
    return 0;
}
FAKE_NVJPEG_EXPORT int nvjpegEncoderStateDestroy(void*)
{
    return 0;
}
FAKE_NVJPEG_EXPORT int nvjpegEncoderParamsDestroy(void*)
{
    return 0;
}
FAKE_NVJPEG_EXPORT int nvjpegEncodeImage(void*, void*, void*, const void*, int, int, int, void*)
{
    return 0;
}
FAKE_NVJPEG_EXPORT int nvjpegEncodeRetrieveBitstream(void*, void*, unsigned char*, size_t* length, void*)
{
    *length = 0;
    return 0;
}
FAKE_NVJPEG_EXPORT int cudaMalloc(void** pointer, size_t)
{
    *pointer = &g_handle;
    return 0;
}
FAKE_NVJPEG_EXPORT int cudaFree(void*)
{
    g_freeDevice = currentDevice();
    return 0;
}
FAKE_NVJPEG_EXPORT int cudaMemcpy(void*, const void*, size_t, int)
{
    g_copyDevice = currentDevice();
    return 0;
}
FAKE_NVJPEG_EXPORT int cudaStreamSynchronize(void*)
{
    return 0;
}
