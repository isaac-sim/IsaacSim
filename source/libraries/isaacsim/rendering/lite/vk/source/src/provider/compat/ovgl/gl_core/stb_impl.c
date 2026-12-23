// SPDX-License-Identifier: Apache-2.0
/* stb_image implementation unit for ovgl.
 *
 * The original nanousd-opengl-renderer defined STB_IMAGE_IMPLEMENTATION inside
 * material.c (the nanousd material loader, which ovgl does NOT vendor). The GL
 * core (gpu_opengles.c) still references stbi_loadf / stbi_image_free for HDR
 * environment-map loading, so we provide the implementation in its own TU. */
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
