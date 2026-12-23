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

#include "RendererBackend.hpp"
#include "isaacsim/common/array/Array.hpp"
#include "isaacsim/common/interfaces/Types.hpp"
#include "ovx/dlpack/dlpack.h"

#include <isaacsim/common/array/DLPack.hpp>

#include <chrono>
#include <cstdint>
#include <exception>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace manager
{
namespace
{

/** @brief Owner of a DLPack view of a rendered image; deleting it releases the image reference. */
struct ManagedImage
{
    DLManagedTensorVersioned tensor{};
    std::shared_ptr<details::RenderedImage> image;
    std::vector<int64_t> shape;
    std::vector<int64_t> strides;
};

}
namespace details
{
common::interfaces::Result<common::array::Array> importImage(std::shared_ptr<RenderedImage> image,
                                                             std::shared_future<void> ready)
{
    auto owner = std::make_unique<ManagedImage>();
    auto* managed = owner.get();
    managed->image = std::move(image);
    managed->shape = managed->image->shape;
    managed->strides = managed->image->strides;
    auto& tensor = managed->tensor;
    tensor.version = { DLPACK_MAJOR_VERSION, DLPACK_MINOR_VERSION };
    tensor.manager_ctx = managed;
    tensor.deleter = [](DLManagedTensorVersioned* self) { delete static_cast<ManagedImage*>(self->manager_ctx); };
    tensor.flags = DLPACK_FLAG_BITMASK_READ_ONLY;
    tensor.dl_tensor.data = managed->image->data;
    tensor.dl_tensor.byte_offset = managed->image->byteOffset;
    tensor.dl_tensor.device = { static_cast<DLDeviceType>(managed->image->deviceType), managed->image->deviceId };
    tensor.dl_tensor.dtype = { managed->image->dtypeCode, managed->image->dtypeBits, managed->image->dtypeLanes };
    tensor.dl_tensor.ndim = static_cast<int32_t>(managed->shape.size());
    tensor.dl_tensor.shape = managed->shape.data();
    tensor.dl_tensor.strides = managed->strides.empty() ? nullptr : managed->strides.data();
    try
    {
        // Deferred imports reject lazy futures before accepting ownership. Keep the image owned here
        // through that validation; an absent future intentionally selects the ordinary import below.
        if (ready.valid() && ready.wait_for(std::chrono::seconds(0)) == std::future_status::deferred)
        {
            throw std::invalid_argument("Frame readiness must run independently of its consumer");
        }
        // Both import paths own this valid tensor from here on, including on failure.
        owner.release();
        if (ready.valid())
        {
            return common::array::fromDLPackVersionedDeferred(&tensor, std::move(ready));
        }
        return common::array::fromDLPackVersioned(&tensor, 0);
    }
    catch (const std::exception& exception)
    {
        return common::interfaces::Unexpected(
            common::interfaces::Status{ common::interfaces::StatusCode::eNotSupported,
                                        std::string("Frame cannot be imported: ") + exception.what(),
                                        {} });
    }
}
}
}
}
}
