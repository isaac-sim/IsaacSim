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

#include "OgnIsaacConvertRGBAToYUVDatabase.h"

#include <isaacsim/core/includes/Buffer.hpp>
#include <isaacsim/core/nodes/SemiPlanarYuv.hpp>

#include <limits>

namespace isaacsim
{
namespace core
{
namespace nodes
{

extern "C" cudaError_t rgbaToSemiPlanarYuv(uint8_t* output,
                                           cudaTextureObject_t texture,
                                           const uchar4* input,
                                           uint32_t width,
                                           uint32_t height,
                                           SemiPlanarYuvFormat format);

/// Convert a render product's RGBA8 color frame to a tightly packed semi-planar YUV buffer.
class OgnIsaacConvertRGBAToYUV
{
public:
    static bool compute(OgnIsaacConvertRGBAToYUVDatabase& db)
    {
        const uint32_t width = db.inputs.width();
        const uint32_t height = db.inputs.height();
        const uint64_t pixelCount = uint64_t(width) * height;
        const auto device = db.inputs.cudaDeviceIndex();
        const auto input = db.inputs.dataPtr();
        const auto inputSize = db.inputs.bufferSize();
        if (!input && !inputSize && !pixelCount)
        {
            // A newly attached render product can be evaluated before its first frame.
            return _discardFrame(db);
        }
        const char* encoding = db.tokenToString(db.inputs.outputEncoding());
        const auto format = parseSemiPlanarYuvFormat(encoding);
        if (!format)
        {
            db.logError("Unsupported YUV encoding '%s'", encoding);
            return _discardFrame(db);
        }
        const size_t size = getSemiPlanarYuvSize(width, height, *format);
        if (!size || size > std::numeric_limits<uint32_t>::max() || size / width > std::numeric_limits<int32_t>::max())
        {
            db.logError("Invalid dimensions %u x %u for %s", width, height, encoding);
            return _discardFrame(db);
        }
        if (device < -1 || !input || ((device == -1 || inputSize != 0) && inputSize != pixelCount * 4))
        {
            db.logError("Invalid RGBA8 input buffer for %u x %u", width, height);
            return _discardFrame(db);
        }

        auto& state = db.perInstanceState<OgnIsaacConvertRGBAToYUV>();
        uint8_t* output;
        if (device == -1)
        {
            state.m_host.resize(size);
            output = state.m_host.data();
            convertRgbToSemiPlanarYuv(output, reinterpret_cast<const uint8_t*>(input), width, height, 4, false, *format);
        }
        else
        {
            includes::ScopedDevice scopedDevice(device);
            state.m_device.setDevice(device);
            state.m_device.resize(size);
            output = state.m_device.data();
            includes::ScopedCudaTextureObject texture(inputSize == 0 ? reinterpret_cast<cudaMipmappedArray_t>(input) :
                                                                       nullptr);
            if (!output || (inputSize == 0 && !texture))
            {
                db.logError("Failed to acquire CUDA buffers for %s conversion", encoding);
                return _discardFrame(db);
            }
            const auto status = rgbaToSemiPlanarYuv(
                output, texture, inputSize ? reinterpret_cast<const uchar4*>(input) : nullptr, width, height, *format);
            if (status != cudaSuccess)
            {
                db.logError("%s conversion failed: %s", encoding, cudaGetErrorString(status));
                return _discardFrame(db);
            }
        }

        db.outputs.dataPtr() = reinterpret_cast<uint64_t>(output);
        db.outputs.cudaDeviceIndex() = device;
        db.outputs.width() = width;
        db.outputs.height() = height;
        db.outputs.bufferSize() = static_cast<uint32_t>(size);
        db.outputs.dataShape.resize(2);
        db.outputs.dataShape()[0] = static_cast<int32_t>(size / width);
        db.outputs.dataShape()[1] = width;
        db.outputs.encoding() = db.inputs.outputEncoding();
        db.outputs.execOut() = kExecutionAttributeStateEnabled;
        return true;
    }

private:
    static bool _discardFrame(OgnIsaacConvertRGBAToYUVDatabase& db)
    {
        db.outputs.execOut() = kExecutionAttributeStateDisabled;
        db.outputs.dataPtr() = 0;
        db.outputs.bufferSize() = 0;
        db.outputs.width() = 0;
        db.outputs.height() = 0;
        db.outputs.dataShape.resize(0);
        return false;
    }

    includes::HostBuffer m_host;
    includes::DeviceBuffer m_device;
};
REGISTER_OGN_NODE()

} // namespace nodes
} // namespace core
} // namespace isaacsim
