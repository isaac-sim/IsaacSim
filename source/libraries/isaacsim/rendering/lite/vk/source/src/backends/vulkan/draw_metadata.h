// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <memory>

namespace ovr::detail {
// Private renderer ownership proofs for immutable CPU planning inputs. Each
// producer must replace its identity before publishing different contents.
// These do not identify GPU buffer bindings or GPU visibility results; those
// still follow the current frame slot and camera. Empty owners preserve the
// ordinary borrowed-span comparison path.
struct DrawMetadataOwners {
  std::shared_ptr<const void> draws;
  std::shared_ptr<const void> materials;
  std::shared_ptr<const void> conditions;
};
} // namespace ovr::detail
