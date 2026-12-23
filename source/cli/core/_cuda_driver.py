# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Probe CUDA driver initialization in an isolated process."""

from __future__ import annotations

import ctypes
import os
import sys


def main() -> int:
    """Initialize the driver and report its visible compute devices.

    Returns:
        Zero on successful initialization with at least one visible device, otherwise one.
    """
    try:
        driver = ctypes.WinDLL("nvcuda.dll") if os.name == "nt" else ctypes.CDLL("libcuda.so.1")
    except OSError as error:
        print("CUDA driver unavailable; CUDA-based GPU workloads cannot run in this environment.")
        print("CPU-only examples do not require CUDA.")
        print(f"Driver library unavailable: {error}", file=sys.stderr)
        return 1
    driver.cuInit.argtypes = [ctypes.c_uint]
    driver.cuInit.restype = ctypes.c_int
    driver.cuDeviceGetCount.argtypes = [ctypes.POINTER(ctypes.c_int)]
    driver.cuDeviceGetCount.restype = ctypes.c_int
    driver.cuGetErrorName.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_char_p)]
    driver.cuGetErrorName.restype = ctypes.c_int
    count = ctypes.c_int()
    result = driver.cuInit(0)
    if not result:
        result = driver.cuDeviceGetCount(ctypes.byref(count))
    if result or not count.value:
        print(
            "No CUDA device is available; CUDA-based GPU workloads cannot run in this environment."
            if result in (0, 100)
            else "CUDA driver check failed; CUDA-based GPU workloads may fail to start."
        )
        print("CPU-only examples do not require CUDA.")
        if result:
            name = ctypes.c_char_p()
            driver.cuGetErrorName(result, ctypes.byref(name))
            print(f"CUDA error: {name.value.decode() if name.value else result}", file=sys.stderr)
        return 1
    print(f"Initialized; {count.value} device{'s' if count.value != 1 else ''} available.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
