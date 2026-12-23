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

#include "CudaKernel.hpp"

#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>

#include <cstddef>
#include <cstdint>
#include <cuda.h>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>

namespace
{

std::filesystem::path siblingLibraryPath()
{
    namespace system = isaacsim::common::system;
    const std::string fileName = system::getSharedLibraryFileName("isaacsim-common-math-cuda-kernels");
    const std::filesystem::path modulePath = system::getModulePath(reinterpret_cast<const void*>(&siblingLibraryPath));
    return modulePath.empty() ? std::filesystem::path(fileName) : modulePath.parent_path() / fileName;
}

} // namespace

namespace isaacsim
{
namespace common
{
namespace math
{
namespace details
{

CudaKernel& CudaKernel::getInstance(bool throwIfInvalid)
{
    static CudaKernel s_instance;
    if (!s_instance.isLoaded() && throwIfInvalid)
    {
        throw isaacsim::common::exceptions::CudaRuntimeError(
            "CudaKernel::getInstance", "the CUDA kernel library was not loaded: " + s_instance.m_loadError);
    }
    return s_instance;
}

bool CudaKernel::isLoaded() const
{
    return m_library != nullptr;
}

template <typename Function, typename... Arguments>
bool CudaKernel::_launch(const char* callerName, Function function, bool throwIfInvalid, Arguments... arguments) const
{
    if (!function)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                callerName, "the CUDA kernel library was not loaded: " + m_loadError);
        }
        return false;
    }
    const int result = function(arguments...);
    if (result != 0)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(callerName, "kernel launch failed", result);
        }
        return false;
    }
    return true;
}

bool CudaKernel::unaryOp(const void* source,
                         void* destination,
                         size_t count,
                         QuaternionUnaryOp operation,
                         CUstream stream,
                         bool throwIfInvalid) const
{
    return _launch("CudaKernel::unaryOp", m_unaryOp, throwIfInvalid, source, destination, count,
                   static_cast<int32_t>(operation), stream);
}

bool CudaKernel::multiply(const void* a,
                          size_t aCount,
                          const void* b,
                          size_t bCount,
                          void* destination,
                          size_t count,
                          CUstream stream,
                          bool throwIfInvalid) const
{
    return _launch("CudaKernel::multiply", m_multiply, throwIfInvalid, a, aCount, b, bCount, destination, count, stream);
}

bool CudaKernel::dot(const void* a,
                     size_t aCount,
                     const void* b,
                     size_t bCount,
                     void* destination,
                     size_t count,
                     CUstream stream,
                     bool throwIfInvalid) const
{
    return _launch("CudaKernel::dot", m_dot, throwIfInvalid, a, aCount, b, bCount, destination, count, stream);
}

bool CudaKernel::rotate(const void* quaternions,
                        size_t quaternionCount,
                        const void* vectors,
                        size_t vectorCount,
                        void* destination,
                        size_t count,
                        bool inverse,
                        CUstream stream,
                        bool throwIfInvalid) const
{
    return _launch("CudaKernel::rotate", m_rotate, throwIfInvalid, quaternions, quaternionCount, vectors, vectorCount,
                   destination, count, static_cast<int32_t>(inverse ? 1 : 0), stream);
}

bool CudaKernel::average(const void* source, void* destination, size_t count, CUstream stream, bool throwIfInvalid) const
{
    return _launch("CudaKernel::average", m_average, throwIfInvalid, source, destination, count, stream);
}

CudaKernel::CudaKernel()
{
    const std::filesystem::path libraryPath = siblingLibraryPath();
    system::LoadOptions options;
    options.binding = system::SymbolBinding::eLazy;
    system::SharedLibrary library = system::SharedLibrary::open(libraryPath, options);
    if (!library.isLoaded())
    {
        m_loadError = "could not load " + library.getError();
        return;
    }
    m_library = std::make_unique<system::SharedLibrary>(std::move(library));
    // A library that loads but exports nothing usually means a stale copy, or entry points built
    // without the export macro, so collect every name that failed rather than just the first.
    std::string missingSymbols;
    auto resolveSymbol = [&](const char* name)
    {
        void* symbol = m_library->getSymbol(name);
        if (!symbol)
        {
            if (!missingSymbols.empty())
            {
                missingSymbols += ", ";
            }
            missingSymbols += name;
        }
        return symbol;
    };

    m_unaryOp = reinterpret_cast<UnaryOpFunction>(resolveSymbol("quaternionUnaryOpFn"));
    m_multiply = reinterpret_cast<MultiplyFunction>(resolveSymbol("quaternionMultiplyFn"));
    m_dot = reinterpret_cast<DotFunction>(resolveSymbol("quaternionDotFn"));
    m_rotate = reinterpret_cast<RotateFunction>(resolveSymbol("quaternionRotateFn"));
    m_average = reinterpret_cast<AverageFunction>(resolveSymbol("quaternionAverageFn"));

    if (!missingSymbols.empty())
    {
        // Every entry point is cleared, not just the ones that failed: the library is unloaded
        // below, so a pointer that did resolve would dangle into unmapped memory.
        m_loadError = "loaded '" + libraryPath.string() + "' but could not resolve: " + missingSymbols;
        m_library.reset();
        m_unaryOp = nullptr;
        m_multiply = nullptr;
        m_dot = nullptr;
        m_rotate = nullptr;
        m_average = nullptr;
    }
}

CudaKernel::~CudaKernel() = default;

} // namespace details
} // namespace math
} // namespace common
} // namespace isaacsim
