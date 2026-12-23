# Provider compatibility code

This directory contains renderer-owned scene, asset, UDIM and frame-scheduling
helpers used by the OVRTX provider. The helpers under `ovgl/` and `backend/`
originated in the Apache-2.0-licensed OVGL implementation in Kit rendering
revision `0d52360258845e1681173bb2d8433b2f02a7dee7`; their license notices
remain in the source files. `ovgl/gl_core/stb_image.h` is stb_image v2.30 and
contains its own MIT/public-domain license terms.

These are implementation files in the raster engine, not a Kit source package
or an OVRTX ABI surface. The normal CMake build never reads a Kit checkout or
compares these files against a Kit revision. The remaining `ovgl` names are
internal migration names; scene records are consumed by the Vulkan/Metal
adapter, and the provider exports only the selected OVRTX SDK ABI. Changes to
these files are reviewed and tested with the renderer like other first-party
changes.
