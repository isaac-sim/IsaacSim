#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail

./configure --prefix="$PREFIX" --shared
make -j"${CPU_COUNT:-8}"
if [[ "$target_platform" == "$build_platform" ]]; then
    make test
fi
make install
