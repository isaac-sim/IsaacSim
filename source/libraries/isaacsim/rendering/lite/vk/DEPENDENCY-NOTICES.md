# Renderer dependencies in Isaac Sim

`isaacsim-rendering-lite-vk-THIRD_PARTY_NOTICES.md` is the renderer source's own notice. Its links into `docs/licenses/` and to
`stb_image.h` name files of that source tree. Isaac Sim builds the provider against the Pixi packages below and ships
their license texts beside these notices under the names listed here. Where the versions differ from that notice,
these are the versions Isaac Sim ships.

| Component | Version | License text shipped |
| --- | --- | --- |
| meshoptimizer, and its cluster LOD header | 1.3 | `meshoptimizer-1.3-LICENSE.txt` |
| LTC tables | revision `31e5e96b54f98f33098f8503003119ba2231a1c6` | `ltc-tables-LICENSE` |
| stb_image | 2.30 | `stb-LICENSE` |
| TinyEXR, including embedded OpenEXR routines | 1.0.13 | `tinyexr-LICENSE` and `tinyexr-OpenEXR-NOTICE` |
| libpng | 1.6.59 | `libpng-1.6.59-LICENSE.txt` |
| zlib (in place of zlib-ng) | 1.4 | `libzlib-1.4-LICENSE.txt` |
| glslang | 16.6.0 | `glslang-16.6.0-LICENSE.txt` |
| SPIRV-Tools | 2026.4 | `SPIRV-Tools-2026.4-LICENSE.txt` |
| SPIRV-Headers | 1.4.363.0 | `SPIRV-Headers-1.4.363.0-LICENSE.txt` |
| MDL SDK | Pixi `mdl-sdk` | `mdl-sdk-LICENSE.md`, `mdl-sdk-LICENSE_IMAGES.md` and `mdl-sdk-LICENSE_THIRDPARTY.md` |
| MDL-derived GLSL texture routines | Vulkan renderer source | `isaacsim-rendering-lite-vk-MDL-derived-shaders.txt` |
