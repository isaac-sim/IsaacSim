// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovstage/ovstage.h>
#include <string>

namespace ovr::provider::stage {
// Empty when `instance` was made by a runtime with the released OVStage 0.4
// ABI this provider compiles against; otherwise why it was refused. Reads
// only the instance's data-plane vtable pointer and never calls through it,
// so it is safe on an instance of an older, smaller layout.
std::string released_runtime_mismatch(const ovstage_instance_t* instance);
} // namespace ovr::provider::stage
