// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_COVERAGE_MOMENT_RECORD
#define OVR_COVERAGE_MOMENT_RECORD
// Matches CoverageMomentPreparation::Record, including zero w components.
struct CoverageMomentRecord {uvec4 key,meta;vec4 values[7];};
#endif
