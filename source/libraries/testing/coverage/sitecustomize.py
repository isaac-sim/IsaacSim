# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Start coverage only in the explicitly configured library test environment."""

import os

if os.environ.get("COVERAGE_PROCESS_START"):
    try:
        import coverage

        coverage.process_startup()
    except Exception:
        # Python normally prints and ignores sitecustomize errors. A broken collector must fail the CI test.
        import traceback

        traceback.print_exc()
        os._exit(1)
