// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/viewports/presentation/Export.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace presentation
{
/** @brief Optional native nvJPEG provider; neither CUDA runtime nor nvJPEG is loaded until construction. */
class ISAACSIM_VIEWPORTS_PRESENTATION_API NvJpegEncoder
{
public:
    /**
     * @brief Load nvJPEG and the CUDA runtime and create an encoder on a CUDA device.
     * @details An empty candidate list falls back to isaacsim::common::cuda::getToolkitLibraryCandidates(), which
     * honors the ISAACSIM_NVJPEG_LIBRARY and ISAACSIM_CUDART_LIBRARY overrides and the platform library names.
     * @param[in] nvjpeg nvJPEG library names or paths to try in order.
     * @param[in] cudart CUDA runtime library names or paths to try in order.
     * @param[in] quality JPEG quality in [1, 100].
     * @param[in] device CUDA device ordinal that encodes, at least 0.
     * @throws std::invalid_argument If @p quality is outside [1, 100] or @p device is negative; checked before any
     *         library is loaded.
     * @throws std::runtime_error If a library cannot be loaded, a required function is missing, the CUDA device
     *         cannot be selected, including a device that does not exist, or nvJPEG initialization fails. CUDA
     *         failures are reported as std::runtime_error, not isaacsim::common::exceptions::CudaRuntimeError.
     */
    explicit NvJpegEncoder(std::vector<std::string> nvjpeg = {},
                           std::vector<std::string> cudart = {},
                           int quality = 90,
                           int device = 0);
    /**
     * @brief Call close(), discarding any exception it throws.
     * @details Nothing is logged. When the CUDA device cannot be selected, the release is retried once more and then
     * skipped without a report, leaving the GPU allocations to process exit; call close() first to observe it.
     */
    ~NvJpegEncoder();
    NvJpegEncoder(const NvJpegEncoder&) = delete;
    NvJpegEncoder& operator=(const NvJpegEncoder&) = delete;
    /**
     * @brief Encode retained CPU RGB8/RGBA8 input at the constructor's quality with 4:4:4 chroma sampling.
     * @details Alpha is discarded. Blocks until the GPU encode completes.
     * @param[in] pixels CPU uint8 array of shape (height, width, 3 or 4), with each dimension in [1, 16384].
     * @return Complete JPEG file bytes.
     * @throws std::invalid_argument If pixels does not have that shape, type or device.
     * @throws std::runtime_error If the encoder is closed, the CUDA device cannot be selected, or a CUDA or nvJPEG call
     *         fails.
     */
    std::vector<uint8_t> encode(const common::array::Array& pixels);
    /**
     * @brief Release GPU allocations and encoder state; repeated closes are harmless.
     * @throws std::runtime_error If the encoder's CUDA device cannot be selected; the destructor then retries the
     *         release and ignores failures.
     */
    void close();

private:
    class State;
    std::unique_ptr<State> m_state;
};
}
}
}
