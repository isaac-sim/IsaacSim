# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

import pathlib
import sys

# Embed a compiled .metallib as a byte array so the Metal backend carries its
# shaders in the binary, mirroring embed_spirv.py for the Vulkan backend. The
# bytes are loaded at runtime with -[MTLDevice newLibraryWithData:error:].
source, target, symbol = sys.argv[1:]
data = pathlib.Path(source).read_bytes()
pathlib.Path(target).write_text(
    '#pragma once\n#include <cstddef>\n'
    + f'inline constexpr unsigned char {symbol}[] = {{'
    + ','.join(str(byte) for byte in data)
    + '};\n'
    + f'inline constexpr size_t {symbol}_size = {len(data)};\n')
