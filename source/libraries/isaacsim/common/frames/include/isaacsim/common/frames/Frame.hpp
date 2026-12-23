// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <isaacsim/common/frames/Export.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <nlohmann/json.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <variant>
#include <vector>
namespace isaacsim
{
namespace common
{
namespace frames
{
/**
 * @class NativeImage
 * @brief Retained native image handle, independent of renderer implementation.
 * @details
 * Descriptor integers are borrowed in-process handles. Transfer them through an OS broker;
 * they are never meaningful when copied as JSON to another process.
 */
class NativeImage
{
public:
    virtual ~NativeImage() = default;
    /**
     * @brief Describe the platform image and its borrowed descriptors without copying pixels.
     * @return JSON description of the image and its borrowed descriptors.
     */
    virtual nlohmann::json describe() const = 0;
    /** @brief Prevent reuse after a consumer disappears without confirming completed GPU reads. */
    virtual void retire() const = 0;
};

/**
 * @brief Return the product-qualified runtime buffer attribute name.
 * @param[in] product Absolute RenderProduct path.
 * @return Attribute name that holds the frame publication of @p product.
 * @throws std::invalid_argument If @p product is empty or does not start with '/'.
 */
ISAACSIM_COMMON_FRAMES_API std::string frameAttribute(const std::string& product);
/**
 * @brief Return the attribute that holds only the metadata array of frameAttribute().
 * @details Consumers can poll this attribute to read publication identity alone.
 * @param[in] product Absolute RenderProduct path.
 * @return Attribute name that holds the metadata array of @p product.
 * @throws std::invalid_argument If @p product is empty or does not start with '/'.
 */
ISAACSIM_COMMON_FRAMES_API std::string frameMetadataAttribute(const std::string& product);

/** @brief Portable publication identity and simulation timing. */
struct FrameMetadata
{
    /** @brief Stage id of the producer's stage; frames from a replaced stage carry a different value. */
    uint64_t generation = 0;
    /** @brief Sealed stage ordinal the producer rendered. */
    uint64_t inputOrdinal = 0;
    /** @brief Ordinal the frame was published at; it identifies the capture. */
    uint64_t outputOrdinal = 0;
    /** @brief Simulation time in nanoseconds, or zero for an application-stepped stage without a clock. */
    int64_t time = 0;
};
/**
 * @brief Validate and decode the metadata array of a publication.
 * @param[in] metadata Metadata array of shape (1, 4) and dtype uint64.
 * @return Decoded publication identity and timing.
 * @throws std::invalid_argument If @p metadata is not a (1, 4) uint64 array.
 */
ISAACSIM_COMMON_FRAMES_API FrameMetadata decodeFrameMetadata(const common::array::Array& metadata);

/**
 * @brief Validate a publication and return its retained pixels.
 * @param[in] values Publication holding metadata, pixels, error and native-image reference arrays.
 * @return Pixel array with the leading publication dimension of one removed.
 * @throws std::invalid_argument If @p values is not a list of four arrays, the metadata is invalid, the pixel
 *         array has no leading dimension of one, or the error array is not a (1, N) uint8 array.
 * @throws common::interfaces::StatusError With StatusCode::eInternalError and the producer's message if the
 *         publication carries a nonempty error.
 */
ISAACSIM_COMMON_FRAMES_API common::array::Array decodeFramePixels(const common::interfaces::Values& values);

/**
 * @brief Resolve the optional retained image reference in a frame publication.
 * @details Descriptor integers are never read from attributes.
 * @param[in] values Publication holding metadata, pixels, error and native-image reference arrays.
 * @return The retained image, or null if the publication has no reference, the reference comes from another
 *         process, or the image is unknown or already released.
 * @throws std::invalid_argument If @p values is not a list of four arrays or the reference array is not a
 *         uint64 array of shape (1, 0) or (1, 2).
 */
ISAACSIM_COMMON_FRAMES_API std::shared_ptr<const NativeImage> decodeFrameImage(const common::interfaces::Values& values);

/**
 * @brief Pack metadata, pixels, a UTF-8 error and an opaque native-image reference.
 * @details
 * The reference's storage retains its image until the publication and its readers release it.
 * Metadata is a (1, 4) uint64 array [generation, input ordinal, output ordinal, simulation time bits].
 * A leading dimension of one is added to the pixels, which become a read-only view that shares storage with
 * @p pixels when @p pixels is contiguous. The error is a (1, N) uint8 array of its UTF-8 bytes.
 *
 * @param[in] pixels Rendered pixels.
 * @param[in] generation Producer generation, such as the stage identifier.
 * @param[in] inputOrdinal Ordinal of the stage state that was rendered.
 * @param[in] outputOrdinal Ordinal at which the frame is published.
 * @param[in] time Simulation time in nanoseconds.
 * @param[in] error Producer error message; empty for a successful frame.
 * @param[in] image Optional native image to retain; null for none.
 * @return Publication with the metadata, pixel, error and native-image reference arrays, in that order.
 */
ISAACSIM_COMMON_FRAMES_API common::interfaces::Values frameValues(const common::array::Array& pixels,
                                                                  uint64_t generation,
                                                                  uint64_t inputOrdinal,
                                                                  uint64_t outputOrdinal,
                                                                  int64_t time,
                                                                  const std::string& error = {},
                                                                  std::shared_ptr<const NativeImage> image = {});

/**
 * @brief Publish payload and metadata to an ordinal-addressed world, canceling incomplete publications.
 * @details The caller owns ordinal assignment and sealing.
 *
 * @tparam World World type that supplies write() and cancelArrays().
 * @param[in,out] world World that receives the publication.
 * @param[in] renderVar RenderVar path the publication is written to.
 * @param[in] product Absolute RenderProduct path that qualifies the attribute names.
 * @param[in] values Publication built by frameValues().
 * @param[in] ordinal Ordinal at which to publish.
 * @return Success, StatusCode::eInvalidArgument if @p values is not a list of four arrays, or the failure of a
 *         world write.
 * @throws std::invalid_argument If @p product is empty or does not start with '/'.
 */
template <class World>
common::interfaces::Result<void> publishFrame(World& world,
                                              const std::string& renderVar,
                                              const std::string& product,
                                              const common::interfaces::Values& values,
                                              uint64_t ordinal)
{
    const auto* arrays = std::get_if<common::interfaces::Values::ArrayList>(&values.getStorage());
    if (!arrays || arrays->size() != 4)
    {
        return common::interfaces::Unexpected(
            common::interfaces::Status{ common::interfaces::StatusCode::eInvalidArgument,
                                        "Expected metadata, pixels, error and native-image reference arrays",
                                        {} });
    }
    const auto attribute = frameAttribute(product);
    const auto metadata = frameMetadataAttribute(product);
    auto written = world.write(renderVar, attribute, values, ordinal);
    if (!written)
    {
        if (written.getError().details.count("mutation_started"))
        {
            world.cancelArrays(renderVar, attribute, ordinal);
        }
        return written;
    }
    written = world.write(renderVar, metadata, common::interfaces::Values::ArrayList{ arrays->front() }, ordinal);
    if (!written)
    {
        world.cancelArrays(renderVar, attribute, ordinal);
        if (written.getError().details.count("mutation_started"))
        {
            world.cancelArrays(renderVar, metadata, ordinal);
        }
    }
    return written;
}

/**
 * @brief Read the RenderVars a product orders at an ordinal.
 * @tparam World World type that supplies read(path, attribute, ordinal).
 * @param[in] world World to read from.
 * @param[in] product RenderProduct path.
 * @param[in] ordinal Ordinal to read at.
 * @return The ordered RenderVar paths, or an empty vector when the product orders none or is unreadable.
 */
template <class World>
std::vector<std::string> orderedRenderVars(const World& world, const std::string& product, uint64_t ordinal)
{
    auto value = world.read(product, "orderedVars", ordinal);
    if (!value)
    {
        return {};
    }
    const auto* rows = std::get_if<common::interfaces::Values::NestedStringList>(&value.getValue().getStorage());
    return rows && !rows->empty() ? rows->front() : std::vector<std::string>{};
}

/**
 * @brief Publish an output-specific failure: empty pixels and a nonempty error message.
 * @details An empty message is replaced by a default message, so the row never reads as an empty successful
 * frame. Publication follows publishFrame(); the caller reports a failed result.
 *
 * @tparam World World type that supplies write() and cancelArrays().
 * @param[in,out] world World that receives the publication.
 * @param[in] renderVar RenderVar path the publication is written to.
 * @param[in] product Absolute RenderProduct path that qualifies the attribute names.
 * @param[in] message Error message to publish.
 * @param[in] generation Producer generation, such as the stage identifier.
 * @param[in] inputOrdinal Ordinal of the stage state that was rendered.
 * @param[in] outputOrdinal Ordinal at which the failure is published.
 * @param[in] time Simulation time in nanoseconds.
 * @return Success, or the failure of publishFrame().
 * @throws std::invalid_argument If @p product is empty or does not start with '/'.
 */
template <class World>
common::interfaces::Result<void> publishFrameError(World& world,
                                                   const std::string& renderVar,
                                                   const std::string& product,
                                                   const std::string& message,
                                                   uint64_t generation,
                                                   uint64_t inputOrdinal,
                                                   uint64_t outputOrdinal,
                                                   int64_t time)
{
    const auto values = frameValues(common::array::Array(std::vector<uint8_t>{}), generation, inputOrdinal,
                                    outputOrdinal, time, message.empty() ? "Render output failed" : message);
    return publishFrame(world, renderVar, product, values, outputOrdinal);
}
}
}
}
