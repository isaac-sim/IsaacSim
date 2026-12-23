# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Query the CUDA driver for a device by PCI bus id and find a CUDA Toolkit library."""

import contextlib
import io

output = io.StringIO()
with contextlib.redirect_stdout(output):
    # [start-find-device]
    from isaacsim.common.cuda import find_device, is_available, is_integrated_device

    if is_available():
        device = find_device("00000000:01:00.0")
        if device is not None:
            print(is_integrated_device(device))
    # [end-find-device]

from isaacsim.common.cuda import get_device_count

if not is_available():
    assert get_device_count() == 0 and output.getvalue() == ""
elif device is None:
    assert output.getvalue() == ""
else:
    assert 0 <= device < get_device_count()
    assert output.getvalue() == f"{is_integrated_device(device)}\n"
    assert output.getvalue() in {"True\n", "False\n"}

# [start-toolkit-candidates]
from isaacsim.common.cuda import ToolkitLibrary, get_toolkit_library_candidates

candidates = get_toolkit_library_candidates(ToolkitLibrary.NVJPEG)
# [end-toolkit-candidates]

assert candidates and all(isinstance(candidate, str) for candidate in candidates)
assert len(candidates) == len(set(candidates))
assert any("nvjpeg" in candidate for candidate in candidates)
