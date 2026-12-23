// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "material_compiler.h"
#include <memory>
#include <mutex>

namespace ovr::detail {
// A renderer retains its last complete source/module set for each profile.
// Geometry and texture changes do not affect these CPU-only modules. Request
// identity includes pass options; optional coverage/shadow modules can serve
// callers requesting fewer passes. Embedded pass sources belong to this
// binary. No process-global or persistent cache, SDK state or GPU ownership.
// Returned immutable modules survive replacement. Failed compilation leaves
// the previous set usable. Concurrent callers share one preparation.
class RetainedMaterialPrograms {
  struct ForwardRequest {
    std::vector<std::string> classes;
    bool selection{},depth{},diffusePrepare{},ao{};
    std::vector<uint8_t> rasterCaptureClasses;
  };
  struct Forward {
    ForwardRequest request;
    std::shared_ptr<const CompiledMaterialPrograms> programs;
  };
  struct Lit {
    std::string dispatch;
    bool shadows{},multisample{},ao{};
    std::shared_ptr<const CompiledRasterLitPrograms> programs;
  };
  std::mutex mutex_;
  std::unique_ptr<Forward> forward_;
  std::unique_ptr<Lit> lit_;
public:
  std::shared_ptr<const CompiledMaterialPrograms> forward(
      std::span<const std::string> classes,bool selection=false,bool depth=false,
      std::span<const uint8_t> rasterCaptureClasses={},bool diffusePrepare=false,
      bool ao=false);
  std::shared_ptr<const CompiledRasterLitPrograms> rasterLit(
      std::string_view dispatch,bool shadows=false,bool multisample=false,bool ao=false);
};
} // namespace ovr::detail
