# Third-party and separately licensed components

NVIDIA-authored software is licensed as described in [LICENSE](LICENSE).
Files carrying their own license notices retain those terms. The following
notices accompany copied code and dependencies used by the build. Dependency
source downloaded by a build also retains its upstream notices.

| Component | License / retained notice |
| --- | --- |
| meshoptimizer 1.3 | [MIT](docs/licenses/meshoptimizer.txt) |
| LTC tables, revision `31e5e96b54f98f33098f8503003119ba2231a1c6` | [Custom terms and paper attribution](docs/licenses/LTC.txt) |
| stb_image 2.30 | [MIT](docs/licenses/stb_image.txt); the complete original alternatives remain in [stb_image.h](src/provider/compat/ovgl/gl_core/stb_image.h) |
| TinyEXR 1.0.13, including embedded OpenEXR routines | [BSD notices](docs/licenses/TinyEXR.txt) |
| libpng 1.6.59 | [PNG Reference Library licenses](docs/licenses/libpng.txt) |
| zlib-ng 2.3.3 | [Zlib](docs/licenses/zlib-ng.txt) |
| glslang 15.1.0 | [Full upstream license text, including file-specific terms](docs/licenses/glslang.txt) |
| SPIRV-Tools, revision `4d2f0b40bfe290dea6c6904dafdf7fd8328ba346` | [Apache-2.0](docs/licenses/SPIRV-Tools.txt) |
| SPIRV-Headers, revision `3f17b2af6784bfa2c5aa5dbb8e0e74a607dd8b3b` | [Khronos and file-specific terms](docs/licenses/SPIRV-Headers.txt) |
| MDL-derived GLSL texture routines | [BSD-3-Clause notice](docs/licenses/MDL-derived-shaders.txt); original notices also remain in the source files |

## LTC attribution

The lighting implementation uses lookup data from **Real-Time Polygonal-Light
Shading with Linearly Transformed Cosines**, Eric Heitz, Jonathan Dupuy,
Stephen Hill and David Neubelt, ACM Transactions on Graphics (Proceedings of
ACM SIGGRAPH 2016), 35(4), 2016.
[Project page](https://eheitzresearch.wordpress.com/415-2/).

## Copied and adapted source

The OVGL compatibility helpers carry their existing Apache-2.0 notices.
Their local provenance is recorded in [the compatibility README](src/provider/compat/README.md).

The MurmurHash3 x64_128 implementation in
[src/provider/scene/collection/textures.cpp](src/provider/scene/collection/textures.cpp)
is attributed to Austin Appleby (public domain). The local adaptation uses
`memcpy` for unaligned block loads.

The MDL-derived GLSL sampling and texture-filter routines are ports of SDK
`mdlrt_texture.cpp`; their BSD notices remain in
[mdl_runtime.glsl](materials/shader/glsl/mdl_runtime.glsl),
[texture_filter.glsl](src/shaders/texture_filter.glsl), and
[texture_replay.glsl](materials/mdl/experiments/glsl-runtime/texture_replay.glsl).

SDKs, platform drivers and Python packages obtained separately remain subject
to their respective terms. This project's license does not grant rights to
those separately supplied components.
