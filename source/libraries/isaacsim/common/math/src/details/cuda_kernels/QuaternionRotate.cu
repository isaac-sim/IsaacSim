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
//
// Compiled by nvcc into the standalone `isaacsim-common-math-cuda-kernels` shared library.
// Never linked into `isaacsim-common-math` itself -- see CudaKernel.hpp.

#include "details/KernelExport.hpp"

#include <cstddef>
#include <cstdint>
#include <cuda_runtime_api.h>

namespace
{

// Rotates a vector by a unit quaternion, in the cross-product form rather than as a matrix --
// mirrors rotateVector() on the host exactly.
__device__ __forceinline__ void rotateVector(
    double qx, double qy, double qz, double qw, double vx, double vy, double vz, double& outX, double& outY, double& outZ)
{
    const double uvx = qy * vz - qz * vy;
    const double uvy = qz * vx - qx * vz;
    const double uvz = qx * vy - qy * vx;
    const double uuvx = qy * uvz - qz * uvy;
    const double uuvy = qz * uvx - qx * uvz;
    const double uuvz = qx * uvy - qy * uvx;
    outX = vx + 2.0 * (qw * uvx + uuvx);
    outY = vy + 2.0 * (qw * uvy + uuvy);
    outZ = vz + 2.0 * (qw * uvz + uuvz);
}

// rotateByQuaternion() and rotateByQuaternionInverse() share this kernel: the only difference is
// that the inverse rotates by the conjugate of the unit quaternion, applied after normalizing.
__global__ void quaternionRotateKernel(const double* quaternions,
                                       size_t quaternionCount,
                                       const double* vectors,
                                       size_t vectorCount,
                                       double* destination,
                                       size_t count,
                                       int32_t inverse)
{
    const size_t i = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (i >= count)
    {
        return;
    }
    const size_t qi = (quaternionCount == 1 ? 0 : i) * 4;
    const size_t vi = (vectorCount == 1 ? 0 : i) * 3;

    double x = quaternions[qi];
    double y = quaternions[qi + 1];
    double z = quaternions[qi + 2];
    double w = quaternions[qi + 3];
    const double length = sqrt(x * x + y * y + z * z + w * w);
    if (length == 0.0)
    {
        x = 0.0;
        y = 0.0;
        z = 0.0;
        w = 1.0;
    }
    else
    {
        x /= length;
        y /= length;
        z /= length;
        w /= length;
    }
    if (inverse)
    {
        x = -x;
        y = -y;
        z = -z;
    }

    double outX;
    double outY;
    double outZ;
    rotateVector(x, y, z, w, vectors[vi], vectors[vi + 1], vectors[vi + 2], outX, outY, outZ);
    destination[i * 3] = outX;
    destination[i * 3 + 1] = outY;
    destination[i * 3 + 2] = outZ;
}

} // namespace

ISAACSIM_COMMON_MATH_KERNEL_EXPORT cudaError_t quaternionRotateFn(const void* quaternions,
                                                                   size_t quaternionCount,
                                                                   const void* vectors,
                                                                   size_t vectorCount,
                                                                   void* destination,
                                                                   size_t count,
                                                                   int32_t inverse,
                                                                   cudaStream_t stream)
{
    if (count == 0)
    {
        return cudaSuccess;
    }
    constexpr int threadsPerBlock = 256;
    const int blocks = static_cast<int>((count + threadsPerBlock - 1) / threadsPerBlock);
    quaternionRotateKernel<<<blocks, threadsPerBlock, 0, stream>>>(
        static_cast<const double*>(quaternions), quaternionCount, static_cast<const double*>(vectors), vectorCount,
        static_cast<double*>(destination), count, inverse);
    return cudaGetLastError();
}
