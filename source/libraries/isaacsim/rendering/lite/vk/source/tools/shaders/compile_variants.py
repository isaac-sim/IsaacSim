# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Compile normal and fixed-material GLSL variants with the same stage options.

These are ordinary GLSL compiler invocations. No shader or C++ source is rewritten.
Companion SPIR-V modules are consumed immediately by embed_spirv.py into one header.
"""
import argparse
import pathlib
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--compiler', required=True)
    parser.add_argument('--validator', required=True)
    parser.add_argument('arguments', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.arguments
    if command and command[0] == '--':
        command = command[1:]
    if '-o' not in command or command.index('-o') + 1 >= len(command):
        parser.error('A shader output is required')
    output = pathlib.Path(command[command.index('-o') + 1])
    companion = output.with_suffix('.common.spv')
    blend = output.with_suffix('.blend.spv')
    multisample = output.with_suffix('.surface-msaa.spv')
    multisample_common = output.with_suffix('.surface-msaa.common.spv')
    multisample_cached = output.with_suffix('.surface-msaa-cached.spv')
    multisample_cached_common = output.with_suffix('.surface-msaa-cached.common.spv')
    sources = [pathlib.Path(a).name for a in command
               if a.endswith(('.vert', '.frag', '.comp'))]
    paired = any(s in ('mesh.frag', 'minimal.frag', 'surface_preview.frag', 'shadow.frag',
                        'ao.frag', 'visibility_receiver.frag', 'surface_id.frag',
                        'capture.frag', 'mesh.vert', 'ao.vert', 'depth.vert',
                        'shadow.vert', 'surface_id.vert', 'environment_source_depth.vert',
                        'capture.vert', 'shadow_capture.vert',
                        'diffuse_irradiance_update.comp', 'diffuse_visibility.comp')
                 for s in sources)
    if paired:
        ordinary = [a for a in command if a != '-DOVR_COMMON_MATERIAL_RECORDS=1']
        subprocess.run([args.compiler, *ordinary], check=True)
        enabled = command.copy()
        enabled[enabled.index('-o') + 1] = str(companion)
        subprocess.run([args.compiler, *enabled], check=True)
        subprocess.run([args.validator, '--target-env', 'vulkan1.3',
                        str(companion)], check=True)
    else:
        companion.unlink(missing_ok=True)
        subprocess.run([args.compiler, *command], check=True)
    # Only the HDR forward transparency path uses the shared color/emission
    # decoder. Opaque resolve retains its independently measured register layout.
    forward_blend = (paired and 'mesh.frag' in sources
                     and '-DOVR_HDR_SCENE_COLOR=1' in command
                     and 'comp' not in command
                     and not any(a.startswith(('-DOVR_SURFACE_', '-DOVR_DIRECT_LIGHT_'))
                                 for a in command))
    if forward_blend:
        enabled = command.copy()
        enabled[enabled.index('-o') + 1] = str(blend)
        subprocess.run([args.compiler, '-DOVR_COMMON_FORWARD_BLEND=1', *enabled], check=True)
        subprocess.run([args.validator, '--target-env', 'vulkan1.3', str(blend)], check=True)
    else:
        blend.unlink(missing_ok=True)

    # Only final color consumes multisample identities. Single-pixel material,
    # history and visibility captures keep their independently qualified 1x ABI.
    # These companions retain the exact ordinary/common material implementation.
    defines = {a.split('=', 1)[0][2:] for a in command if a.startswith('-D')}
    resolve = ('OVR_SURFACE_RESOLVE' in defines or
               ('surface_preview.frag' in sources and
                'OVR_FORWARD_PREVIEW' not in defines))
    single_pixel = {
        'OVR_SURFACE_COMPUTE', 'OVR_SURFACE_VISIBILITY_CAPTURE',
        'OVR_SURFACE_VISIBILITY_CLASSIFY', 'OVR_SURFACE_VISIBILITY_RECONSTRUCT',
        'OVR_SURFACE_VISIBILITY_QUEUED_RESOLVE', 'OVR_SURFACE_MATERIAL_CAPTURE',
        'OVR_SURFACE_MATERIAL_READ', 'OVR_SURFACE_TEMPORAL',
        'OVR_ENVIRONMENT_RESULT_REUSE', 'OVR_REFLECTION_GUIDES',
        'OVR_AREA_SHADOW_CACHE', 'OVR_DIFFUSE_RECEIVER_CACHE',
        'OVR_DIRECT_LIGHT_CAPTURE', 'OVR_DIRECT_LIGHT_READ', 'OVR_SOFTWARE_SKY',
    }
    grouped = (resolve and bool(set(sources) &
                               {'mesh.frag', 'minimal.frag', 'surface_preview.frag'})
               and 'comp' not in command and not defines.intersection(single_pixel))
    if grouped:
        for target, common, cached in (
                (multisample, False, False), (multisample_common, True, False),
                (multisample_cached, False, True),
                (multisample_cached_common, True, True)):
            enabled = command.copy() if common else [
                a for a in command if a != '-DOVR_COMMON_MATERIAL_RECORDS=1']
            enabled[enabled.index('-o') + 1] = str(target)
            # Receiver descriptors do not exist in shadow-off frames. A runtime
            # specialization branch is insufficient to remove their static use.
            features = ['-DOVR_SURFACE_MSAA=1']
            if cached:
                features.append('-DOVR_VISIBILITY_MSAA=1')
            subprocess.run([args.compiler, *features, *enabled],
                           check=True)
            subprocess.run([args.validator, '--target-env', 'vulkan1.3',
                            str(target)], check=True)
    else:
        multisample.unlink(missing_ok=True)
        multisample_common.unlink(missing_ok=True)
        multisample_cached.unlink(missing_ok=True)
        multisample_cached_common.unlink(missing_ok=True)


if __name__ == '__main__':
    main()
