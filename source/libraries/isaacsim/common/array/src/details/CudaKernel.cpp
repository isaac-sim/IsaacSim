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

#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>

#include <cstddef>
#include <cstdint>
#include <cuda.h>
#include <filesystem>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{

// Resolves the sibling kernel library next to the library this code itself lives in, so the lookup
// depends on neither the process' PATH and working directory nor RPATH/RUNPATH propagation.
std::filesystem::path siblingLibraryPath()
{
    namespace system = isaacsim::common::system;
    const std::string fileName = system::getSharedLibraryFileName("isaacsim-common-array-cuda-kernels");
    const std::filesystem::path modulePath = system::getModulePath(reinterpret_cast<const void*>(&siblingLibraryPath));
    return modulePath.empty() ? std::filesystem::path(fileName) : modulePath.parent_path() / fileName;
}

// The kernel library takes a strided layout as one buffer -- the parts in the order the caller lists them,
// such as source strides, destination strides, shape, then any positions -- so that it can pass it by value
// or upload it in a single copy.
std::vector<int64_t> packLayout(std::initializer_list<const std::vector<int64_t>*> parts)
{
    size_t size = 0;
    for (const std::vector<int64_t>* part : parts)
    {
        size += part->size();
    }
    std::vector<int64_t> layout;
    layout.reserve(size);
    for (const std::vector<int64_t>* part : parts)
    {
        layout.insert(layout.end(), part->begin(), part->end());
    }
    return layout;
}

// Validates and packs the layout of a strided element-wise launch: the strides of both operands and of
// the destination, then the shape. When the lengths differ, throws if `throwIfInvalid`, and otherwise
// returns no layout.
std::optional<std::vector<int64_t>> packElementWiseLayout(const char* callerName,
                                                          const std::vector<int64_t>& strides1,
                                                          const std::vector<int64_t>& strides2,
                                                          const std::vector<int64_t>& destinationStrides,
                                                          const std::vector<int64_t>& shape,
                                                          bool throwIfInvalid)
{
    if (strides1.size() != shape.size() || strides2.size() != shape.size() || destinationStrides.size() != shape.size())
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                callerName, "strides and shape have different lengths", static_cast<int>(CUDA_ERROR_INVALID_VALUE));
        }
        return std::nullopt;
    }
    return packLayout({ &strides1, &strides2, &destinationStrides, &shape });
}

// Reports the result of a kernel entry point the way every CudaKernel method does.
bool checkLaunch(const char* callerName, int result, bool throwIfInvalid)
{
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

} // namespace

namespace isaacsim
{
namespace common
{
namespace array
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

bool CudaKernel::cast(const void* source,
                      void* destination,
                      size_t count,
                      Dtype::Kind sourceKind,
                      Dtype::Kind destinationKind,
                      CUstream stream,
                      bool throwIfInvalid) const
{
    if (!m_cast)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::cast", "the CUDA kernel library was not loaded: " + m_loadError);
        }
        return false;
    }
    int result = m_cast(
        source, destination, count, static_cast<int32_t>(sourceKind), static_cast<int32_t>(destinationKind), stream);
    if (result != 0)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::cast", "kernel launch failed", static_cast<int>(result));
        }
        return false;
    }
    return true;
}

bool CudaKernel::copyStrided(const void* source,
                             void* destination,
                             const std::vector<int64_t>& sourceStrides,
                             const std::vector<int64_t>& destinationStrides,
                             const std::vector<int64_t>& shape,
                             size_t elementSize,
                             size_t totalElements,
                             CUstream stream,
                             bool throwIfInvalid) const
{
    if (!m_copyStrided)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::copyStrided", "the CUDA kernel library was not loaded: " + m_loadError);
        }
        return false;
    }
    if (sourceStrides.size() != shape.size() || destinationStrides.size() != shape.size())
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError("CudaKernel::copyStrided",
                                                                 "strides and shape have different lengths",
                                                                 static_cast<int>(CUDA_ERROR_INVALID_VALUE));
        }
        return false;
    }
    const std::vector<int64_t> layout = packLayout({ &sourceStrides, &destinationStrides, &shape });
    const int result =
        m_copyStrided(source, destination, layout.data(), shape.size(), elementSize, totalElements, stream);
    if (result != 0)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::copyStrided", "kernel launch failed", static_cast<int>(result));
        }
        return false;
    }
    return true;
}

bool CudaKernel::scatterStrided(const void* source,
                                void* destination,
                                const std::vector<int64_t>& sourceStrides,
                                const std::vector<int64_t>& destinationStrides,
                                const std::vector<int64_t>& shape,
                                size_t axis,
                                const std::vector<int64_t>& positions,
                                size_t elementSize,
                                size_t totalElements,
                                CUstream stream,
                                bool throwIfInvalid) const
{
    if (!m_scatterStrided)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::scatterStrided", "the CUDA kernel library was not loaded: " + m_loadError);
        }
        return false;
    }
    // The kernel reads `shape[axis]` positions, so a mismatch would read past the uploaded list.
    if (sourceStrides.size() != shape.size() || destinationStrides.size() != shape.size() || axis >= shape.size() ||
        static_cast<size_t>(shape[axis]) != positions.size())
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError("CudaKernel::scatterStrided",
                                                                 "strides, shape, axis, and positions are inconsistent",
                                                                 static_cast<int>(CUDA_ERROR_INVALID_VALUE));
        }
        return false;
    }
    const std::vector<int64_t> layout = packLayout({ &sourceStrides, &destinationStrides, &shape, &positions });
    const int result = m_scatterStrided(
        source, destination, layout.data(), shape.size(), positions.size(), axis, elementSize, totalElements, stream);
    if (result != 0)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::scatterStrided", "kernel launch failed", static_cast<int>(result));
        }
        return false;
    }
    return true;
}

void CudaKernel::indexedCopy(const float* source,
                             float* destination,
                             const int64_t* sourceIndices,
                             const int64_t* destinationIndices,
                             const float* scales,
                             size_t count,
                             CUstream stream) const
{
    if (!m_indexedCopy)
    {
        throw isaacsim::common::exceptions::CudaRuntimeError(
            "CudaKernel::indexedCopy", "the CUDA kernel library was not loaded: " + m_loadError);
    }
    checkLaunch("CudaKernel::indexedCopy",
                m_indexedCopy(source, destination, sourceIndices, destinationIndices, scales, count, stream), true);
}

bool CudaKernel::take(const void* source,
                      void* destination,
                      const std::vector<int64_t>& indices,
                      size_t axisSize,
                      size_t inner,
                      size_t elementSize,
                      size_t totalElements,
                      CUstream stream,
                      bool throwIfInvalid) const
{
    if (!m_take)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::take", "the CUDA kernel library was not loaded: " + m_loadError);
        }
        return false;
    }
    // takeKernel divides by `inner` and `indices.size()`, and only a zero `totalElements` keeps it
    // from running at all, so a non-empty destination whose extents do not multiply out is rejected
    // here rather than reaching a modulo by zero on the device.
    if (totalElements != 0 && (inner == 0 || indices.empty() || totalElements % (inner * indices.size()) != 0))
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::take", "the destination element count is not a multiple of indices.size() * inner",
                static_cast<int>(CUDA_ERROR_INVALID_VALUE));
        }
        return false;
    }
    int result =
        m_take(source, destination, indices.data(), axisSize, inner, indices.size(), elementSize, totalElements, stream);
    if (result != 0)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::take", "kernel launch failed", static_cast<int>(result));
        }
        return false;
    }
    return true;
}

bool CudaKernel::binaryOp(const void* source1,
                          const void* source2,
                          void* destination,
                          const std::vector<int64_t>& strides1,
                          const std::vector<int64_t>& strides2,
                          const std::vector<int64_t>& destinationStrides,
                          const std::vector<int64_t>& shape,
                          size_t count,
                          Dtype::Kind kind,
                          BinaryOp operation,
                          CUstream stream,
                          bool throwIfInvalid) const
{
    constexpr const char* callerName = "CudaKernel::binaryOp";
    if (!m_binaryOp)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                callerName, "the CUDA kernel library was not loaded: " + m_loadError);
        }
        return false;
    }
    const std::optional<std::vector<int64_t>> layout =
        packElementWiseLayout(callerName, strides1, strides2, destinationStrides, shape, throwIfInvalid);
    if (!layout)
    {
        return false;
    }
    return checkLaunch(callerName,
                       m_binaryOp(source1, source2, destination, layout->data(), shape.size(), count,
                                  static_cast<int32_t>(kind), static_cast<int32_t>(operation), stream),
                       throwIfInvalid);
}

bool CudaKernel::binaryPredicateOp(const void* source1,
                                   const void* source2,
                                   void* destination,
                                   const std::vector<int64_t>& strides1,
                                   const std::vector<int64_t>& strides2,
                                   const std::vector<int64_t>& destinationStrides,
                                   const std::vector<int64_t>& shape,
                                   size_t count,
                                   Dtype::Kind kind,
                                   BinaryPredicateOp operation,
                                   CUstream stream,
                                   bool throwIfInvalid) const
{
    constexpr const char* callerName = "CudaKernel::binaryPredicateOp";
    if (!m_binaryPredicateOp)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                callerName, "the CUDA kernel library was not loaded: " + m_loadError);
        }
        return false;
    }
    const std::optional<std::vector<int64_t>> layout =
        packElementWiseLayout(callerName, strides1, strides2, destinationStrides, shape, throwIfInvalid);
    if (!layout)
    {
        return false;
    }
    return checkLaunch(callerName,
                       m_binaryPredicateOp(source1, source2, destination, layout->data(), shape.size(), count,
                                           static_cast<int32_t>(kind), static_cast<int32_t>(operation), stream),
                       throwIfInvalid);
}

bool CudaKernel::unaryOp(const void* source,
                         void* destination,
                         size_t count,
                         Dtype::Kind kind,
                         UnaryOp operation,
                         CUstream stream,
                         bool throwIfInvalid) const
{
    if (!m_unaryOp)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::unaryOp", "the CUDA kernel library was not loaded: " + m_loadError);
        }
        return false;
    }
    int result =
        m_unaryOp(source, destination, count, static_cast<int32_t>(kind), static_cast<int32_t>(operation), stream);
    if (result != 0)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::unaryOp", "kernel launch failed", static_cast<int>(result));
        }
        return false;
    }
    return true;
}

bool CudaKernel::unaryPredicateOp(const void* source,
                                  void* destination,
                                  size_t count,
                                  Dtype::Kind kind,
                                  UnaryPredicateOp operation,
                                  CUstream stream,
                                  bool throwIfInvalid) const
{
    if (!m_unaryPredicateOp)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::unaryPredicateOp", "the CUDA kernel library was not loaded: " + m_loadError);
        }
        return false;
    }
    int result = m_unaryPredicateOp(
        source, destination, count, static_cast<int32_t>(kind), static_cast<int32_t>(operation), stream);
    if (result != 0)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::unaryPredicateOp", "kernel launch failed", static_cast<int>(result));
        }
        return false;
    }
    return true;
}

bool CudaKernel::reduceOp(const void* source,
                          void* destination,
                          size_t rows,
                          size_t rowLength,
                          Dtype::Kind kind,
                          ReduceOp operation,
                          CUstream stream,
                          bool throwIfInvalid) const
{
    if (!m_reduceOp)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::reduceOp", "the CUDA kernel library was not loaded: " + m_loadError);
        }
        return false;
    }
    int result = m_reduceOp(
        source, destination, rows, rowLength, static_cast<int32_t>(kind), static_cast<int32_t>(operation), stream);
    if (result != 0)
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::CudaRuntimeError(
                "CudaKernel::reduceOp", "kernel launch failed", static_cast<int>(result));
        }
        return false;
    }
    return true;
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

    m_cast = reinterpret_cast<CastFunction>(resolveSymbol("castFunction"));
    m_copyStrided = reinterpret_cast<CopyStridedFunction>(resolveSymbol("copyStridedFunction"));
    m_scatterStrided = reinterpret_cast<ScatterStridedFunction>(resolveSymbol("scatterStridedFunction"));
    m_indexedCopy = reinterpret_cast<IndexedCopyFunction>(resolveSymbol("indexedCopyFunction"));
    m_take = reinterpret_cast<TakeFunction>(resolveSymbol("takeFunction"));
    // The binary entry points were renamed when they started taking a stride layout, so a stale kernel library with
    // the earlier contiguous-only signatures fails to resolve instead of being called with mismatched arguments.
    m_binaryOp = reinterpret_cast<BinaryOpFunction>(resolveSymbol("binaryOpStridedFunction"));
    m_binaryPredicateOp = reinterpret_cast<BinaryPredicateOpFunction>(resolveSymbol("binaryPredicateOpStridedFunction"));
    m_unaryOp = reinterpret_cast<UnaryOpFunction>(resolveSymbol("unaryOpFunction"));
    m_unaryPredicateOp = reinterpret_cast<UnaryPredicateOpFunction>(resolveSymbol("unaryPredicateOpFunction"));
    m_reduceOp = reinterpret_cast<ReduceOpFunction>(resolveSymbol("reduceOpFunction"));

    if (!missingSymbols.empty())
    {
        // Every entry point is cleared, not just the ones that failed: the library is unloaded
        // below, so a pointer that did resolve would dangle into unmapped memory.
        m_loadError = "loaded '" + libraryPath.string() + "' but could not resolve: " + missingSymbols;
        m_library.reset();
        m_cast = nullptr;
        m_copyStrided = nullptr;
        m_scatterStrided = nullptr;
        m_indexedCopy = nullptr;
        m_take = nullptr;
        m_binaryOp = nullptr;
        m_binaryPredicateOp = nullptr;
        m_unaryOp = nullptr;
        m_unaryPredicateOp = nullptr;
        m_reduceOp = nullptr;
    }
}

CudaKernel::~CudaKernel() = default;

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim
