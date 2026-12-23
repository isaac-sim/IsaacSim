# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Index the enabled material variants emitted by embed_spirv.py.

This is shader binary packaging; GLSL and renderer C++ sources are not rewritten.
The owning CMake target supplies the complete generated-header dependency list.
"""
import argparse
import pathlib
import re


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target', type=pathlib.Path)
    parser.add_argument('--manifest', required=True, type=pathlib.Path)
    args = parser.parse_args()
    entries = []
    blends = []
    multisamples = []
    headers = [pathlib.Path(name) for name in
               args.manifest.read_text(encoding='utf-8').splitlines() if name]
    for header in sorted(set(headers)):
        content = header.read_text()
        match = re.search(r'^// ovr_common_material_variant: (\w+)$',
                          content, re.MULTILINE)
        if match:
            entries.append((header.name, match[1]))
            if re.search(r'^// ovr_common_blend_variant: (\w+)$', content, re.MULTILINE):
                blends.append(match[1])
            if re.search(r'^// ovr_surface_msaa_variant: (\w+)$', content, re.MULTILINE):
                multisamples.append(match[1])
    if not entries:
        raise ValueError('No fixed-material shader variants were generated')
    code = ['// Generated shader binary index.\n',
            '#include "shader_material_variants.h"\n']
    code.extend(f'#include "{header}"\n' for header, _ in entries)
    code.append('namespace ovr::detail {\n'
                'std::span<const uint32_t> commonMaterialShader('
                'std::span<const uint32_t> source, bool forwardBlend) {\n')
    if blends:
        code.append('  if(forwardBlend) {\n')
        code.extend(f'    if(source.data()=={symbol}_spv)return {symbol}_blend_spv;\n'
                    for symbol in blends)
        code.append('  }\n')
    code.extend(f'  if(source.data()=={symbol}_spv)return {symbol}_enabled_spv;\n'
                for _, symbol in entries)
    for symbol in multisamples:
        code.append(f'  if(source.data()=={symbol}_surface_msaa_spv)'
                    f'return {symbol}_surface_msaa_enabled_spv;\n'
                    f'  if(source.data()=={symbol}_surface_msaa_cached_spv)'
                    f'return {symbol}_surface_msaa_cached_enabled_spv;\n')
    code.append('  return source;\n}\n'
                'std::span<const uint32_t> surfaceMultisampleShader('
                'std::span<const uint32_t> source, bool cached) {\n')
    for symbol in multisamples:
        code.append(f'  if(source.data()=={symbol}_spv)'
                    f'return cached ? std::span<const uint32_t>({symbol}_surface_msaa_cached_spv)'
                    f' : std::span<const uint32_t>({symbol}_surface_msaa_spv);\n'
                    f'  if(source.data()=={symbol}_enabled_spv)'
                    f'return cached ? std::span<const uint32_t>({symbol}_surface_msaa_cached_enabled_spv)'
                    f' : std::span<const uint32_t>({symbol}_surface_msaa_enabled_spv);\n')
    code.append('  return {};\n}\n'
                'std::string_view materialShaderLabel(std::span<const uint32_t> source) {\n')
    for _, symbol in entries:
        code.append(f'  if(source.data()=={symbol}_spv)return "{symbol}";\n'
                    f'  if(source.data()=={symbol}_enabled_spv)return "{symbol}.common";\n')
    for symbol in blends:
        code.append(f'  if(source.data()=={symbol}_blend_spv)return "{symbol}.common-blend";\n')
    for symbol in multisamples:
        code.append(f'  if(source.data()=={symbol}_surface_msaa_spv)'
                    f'return "{symbol}.surface-msaa";\n'
                    f'  if(source.data()=={symbol}_surface_msaa_enabled_spv)'
                    f'return "{symbol}.surface-msaa.common";\n'
                    f'  if(source.data()=={symbol}_surface_msaa_cached_spv)'
                    f'return "{symbol}.surface-msaa.cached";\n'
                    f'  if(source.data()=={symbol}_surface_msaa_cached_enabled_spv)'
                    f'return "{symbol}.surface-msaa.cached.common";\n')
    code.append('  return "unindexed";\n}\n}\n')
    result = ''.join(code)
    # A non-material compute header can change without changing this index.
    # Preserve its timestamp so incremental GI work does not recompile the
    # translation unit containing every common graphics shader binary.
    if not args.target.exists() or args.target.read_text() != result:
        args.target.write_text(result)


if __name__ == '__main__':
    main()
