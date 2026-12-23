# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Keep a CUDA stream busy, for tests of calls that must wait for work that is still queued on the device."""

from __future__ import annotations

import warp as wp


@wp.func_native("""
    unsigned long long start = clock64();
    while (clock64() - start < 100000000ULL) {}
    return 0;
""")
def _delay_cuda() -> int: ...


@wp.kernel
def _delay_cuda_stream(scratch: wp.array(dtype=wp.int32)) -> None:
    scratch[0] = _delay_cuda()


def delay_cuda_stream(scratch: wp.array, stream: wp.Stream | None = None, count: int = 1) -> None:
    """Queue busy waits on a CUDA stream and return without waiting for them.

    Each wait lasts 100 million GPU clock cycles, a few hundredths of a second.

    Args:
        scratch: One-element int32 CUDA array that the waits write to.
        stream: Stream to keep busy, or None for the current stream of the array's device.
        count: Number of waits, which run one after another.

    """
    for _ in range(count):
        wp.launch(_delay_cuda_stream, dim=1, inputs=[scratch], device=scratch.device, stream=stream)
