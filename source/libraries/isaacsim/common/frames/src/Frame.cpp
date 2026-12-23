// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <random>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>
namespace isaacsim
{
namespace common
{
namespace frames
{
namespace
{
/** @brief Runtime buffer attribute prefix; never persisted as USD opinions. */
constexpr char g_kFrameAttribute[] = "isaacsim:render:frame";

struct ImageReferences
{
    std::mutex mutex;
    std::atomic<uint64_t> next{ 1 };
    uint64_t endpoint = (uint64_t(std::random_device{}()) << 32) | std::random_device{}();
    std::unordered_map<uint64_t, std::weak_ptr<const NativeImage>> images;
};

std::shared_ptr<ImageReferences> imageReferences()
{
    static auto s_references = std::make_shared<ImageReferences>();
    return s_references;
}

common::array::Array retainImageReference(std::shared_ptr<const NativeImage> image)
{
    if (!image)
    {
        return common::array::Array(std::vector<uint64_t>{}).reshape({ 1, 0 });
    }
    auto references = imageReferences();
    const uint64_t id = references->next.fetch_add(1);
    auto bytes = std::shared_ptr<std::byte[]>(new std::byte[2 * sizeof(uint64_t)],
                                              [references, id, image](std::byte* data)
                                              {
                                                  {
                                                      std::lock_guard<std::mutex> guard(references->mutex);
                                                      references->images.erase(id);
                                                  }
                                                  delete[] data;
                                              });
    const uint64_t identity[] = { references->endpoint, id };
    std::memcpy(bytes.get(), identity, sizeof(identity));
    {
        std::lock_guard<std::mutex> guard(references->mutex);
        references->images.emplace(id, image);
    }
    return common::array::Array::fromBuffer(std::move(bytes), sizeof(identity), { 1, 2 }, common::array::Dtype::UInt64())
        .asReadOnly();
}

}

std::string frameAttribute(const std::string& product)
{
    if (product.empty() || product.front() != '/')
    {
        throw std::invalid_argument("Expected an absolute RenderProduct path, got '" + product + "'");
    }
    std::string attribute(g_kFrameAttribute);
    attribute += ":p";
    constexpr char hex[] = "0123456789abcdef";
    for (const unsigned char c : product)
    {
        attribute += hex[c >> 4];
        attribute += hex[c & 15];
    }
    return attribute;
}
std::string frameMetadataAttribute(const std::string& product)
{
    return frameAttribute(product) + ":metadata";
}
FrameMetadata decodeFrameMetadata(const common::array::Array& metadata)
{
    if (metadata.shape() != common::array::Shape{ 1, 4 } || metadata.dtype() != common::array::Dtype::UInt64())
    {
        throw std::invalid_argument("Expected frame metadata shape (1, 4) and dtype uint64, got " +
                                    metadata.shape().toString() + " and " + metadata.dtype().toString());
    }
    const auto columns = metadata.reshape({ 4 }).get<std::vector<uint64_t>>();
    return { columns[0], columns[1], columns[2], static_cast<int64_t>(columns[3]) };
}
common::array::Array decodeFramePixels(const common::interfaces::Values& values)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.frames");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "frames.decodeFramePixels");
    const auto* arrays = std::get_if<common::interfaces::Values::ArrayList>(&values.getStorage());
    if (!arrays || arrays->size() != 4)
    {
        throw std::invalid_argument(
            "Render output must contain metadata, pixels, error and native-image reference arrays");
    }
    decodeFrameMetadata((*arrays)[0]);
    if ((*arrays)[1].ndim() < 1 || (*arrays)[1].shape()[0] != 1 || (*arrays)[2].ndim() != 2 ||
        (*arrays)[2].shape()[0] != 1 || (*arrays)[2].dtype() != common::array::Dtype::UInt8())
    {
        throw std::invalid_argument("Expected pixel shape (1, ...) and uint8 error shape (1, N), got pixel " +
                                    (*arrays)[1].shape().toString() + " and error " + (*arrays)[2].shape().toString() +
                                    " with dtype " + (*arrays)[2].dtype().toString());
    }
    if ((*arrays)[2].size())
    {
        const auto message =
            (*arrays)[2].reshape({ static_cast<int64_t>((*arrays)[2].size()) }).get<std::vector<uint8_t>>();
        throw common::interfaces::StatusError(
            { common::interfaces::StatusCode::eInternalError, std::string(message.begin(), message.end()), {} });
    }
    auto pixels = (*arrays)[1];
    return pixels.at(0);
}

std::shared_ptr<const NativeImage> decodeFrameImage(const common::interfaces::Values& values)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.frames");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "frames.decodeFrameImage");
    const auto* arrays = std::get_if<common::interfaces::Values::ArrayList>(&values.getStorage());
    if (!arrays || arrays->size() != 4)
    {
        throw std::invalid_argument("Invalid frame publication");
    }
    const auto& reference = arrays->back();
    if (reference.dtype() != common::array::Dtype::UInt64() ||
        (reference.shape() != common::array::Shape{ 1, 0 } && reference.shape() != common::array::Shape{ 1, 2 }))
    {
        throw std::invalid_argument("Expected native-image reference shape (1, 0) or (1, 2) and dtype uint64, got " +
                                    reference.shape().toString() + " and " + reference.dtype().toString());
    }
    if (!reference.size())
    {
        return {};
    }
    const auto identity = reference.reshape({ 2 }).get<std::vector<uint64_t>>();
    auto references = imageReferences();
    if (identity[0] != references->endpoint)
    {
        return {};
    }
    std::lock_guard<std::mutex> guard(references->mutex);
    const auto found = references->images.find(identity[1]);
    return found == references->images.end() ? nullptr : found->second.lock();
}

common::interfaces::Values frameValues(const common::array::Array& pixels,
                                       uint64_t generation,
                                       uint64_t inputOrdinal,
                                       uint64_t outputOrdinal,
                                       int64_t time,
                                       const std::string& error,
                                       std::shared_ptr<const NativeImage> image)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.frames");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "frames.frameValues");
    auto shape = pixels.shape().shape();
    shape.insert(shape.begin(), 1);
    return common::interfaces::Values::ArrayList{
        common::array::Array(std::vector<uint64_t>{ generation, inputOrdinal, outputOrdinal, static_cast<uint64_t>(time) })
            .reshape({ 1, 4 }),
        pixels.reshape(common::array::Shape(shape)).asReadOnly(),
        common::array::Array(std::vector<uint8_t>(error.begin(), error.end()))
            .reshape(common::array::Shape{ int64_t{ 1 }, static_cast<int64_t>(error.size()) }),
        retainImageReference(std::move(image))
    };
}
}
}
}
