# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Embed SPIR-V, omitting unreferenced debug metadata in non-Debug builds."""
import argparse
import pathlib
import struct

# Core SPIR-V source/name metadata. These instructions define no result IDs.
# Keep OpString, OpLine and extended debug instructions: their IDs may be used
# elsewhere in the module. No instruction, type, decoration or ID is rewritten.
_METADATA = frozenset((2, 3, 4, 5, 6, 330))


def shader_words(data, keep_debug=False):
    if len(data) < 20 or len(data) % 4:
        raise ValueError('SPIR-V must contain a five-word header and whole words')
    words = struct.unpack(f'<{len(data) // 4}I', data)
    if words[0] != 0x07230203:
        raise ValueError('Expected little-endian SPIR-V')
    result = list(words[:5])
    offset = 5
    while offset < len(words):
        count, opcode = words[offset] >> 16, words[offset] & 0xffff
        if not count or offset + count > len(words):
            raise ValueError(f'Invalid SPIR-V instruction length at word {offset}')
        if keep_debug or opcode not in _METADATA:
            result.extend(words[offset:offset + count])
        offset += count
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=pathlib.Path)
    parser.add_argument('target', type=pathlib.Path)
    parser.add_argument('symbol')
    parser.add_argument('--configuration', default='Release')
    parser.add_argument('--material-variants', action='store_true')
    args = parser.parse_args()
    words = shader_words(args.source.read_bytes(), args.configuration.lower() == 'debug')
    enabled = None
    companion = args.source.with_suffix('.common.spv')
    if args.material_variants and companion.exists():
        enabled = shader_words(companion.read_bytes(),
                               args.configuration.lower() == 'debug')
    blend = None
    blend_source = args.source.with_suffix('.blend.spv')
    if enabled is not None and blend_source.exists():
        blend = shader_words(blend_source.read_bytes(),
                             args.configuration.lower() == 'debug')
    multisample = multisample_common = None
    multisample_cached = multisample_cached_common = None
    multisample_source = args.source.with_suffix('.surface-msaa.spv')
    multisample_common_source = args.source.with_suffix('.surface-msaa.common.spv')
    if args.material_variants and multisample_source.exists():
        multisample = shader_words(multisample_source.read_bytes(),
                                   args.configuration.lower() == 'debug')
        multisample_common = shader_words(multisample_common_source.read_bytes(),
                                          args.configuration.lower() == 'debug')
        multisample_cached = shader_words(
            args.source.with_suffix('.surface-msaa-cached.spv').read_bytes(),
            args.configuration.lower() == 'debug')
        multisample_cached_common = shader_words(
            args.source.with_suffix('.surface-msaa-cached.common.spv').read_bytes(),
            args.configuration.lower() == 'debug')
    output = '#pragma once\n#include <cstdint>\n'
    if enabled is not None:
        output += f'// ovr_common_material_variant: {args.symbol}\n'
    if blend is not None:
        output += f'// ovr_common_blend_variant: {args.symbol}\n'
    if multisample is not None:
        output += f'// ovr_surface_msaa_variant: {args.symbol}\n'
    for suffix, data in [('', words), ('_enabled', enabled), ('_blend', blend),
                         ('_surface_msaa', multisample),
                         ('_surface_msaa_enabled', multisample_common),
                         ('_surface_msaa_cached', multisample_cached),
                         ('_surface_msaa_cached_enabled', multisample_cached_common)]:
        if data is not None:
            output += (f'inline constexpr uint32_t {args.symbol}{suffix}_spv[] = {{\n'
                       + ','.join(hex(word) for word in data) + '\n};\n')
    args.target.write_text(output)


if __name__ == '__main__':
    main()
