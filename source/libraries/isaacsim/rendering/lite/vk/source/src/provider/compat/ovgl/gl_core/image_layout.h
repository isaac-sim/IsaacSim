// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <limits.h>
#include <stddef.h>
#include "stb_image.h"

/* Validate before stb allocates decoded storage; compressed byte limits alone
 * do not constrain a hostile image header's dimensions. */
static inline int ovgl_image_layout(const unsigned char* bytes, size_t size,
                                    size_t pixel_bytes, int* width, int* height)
{
    int channels = 0;
    const size_t max_decoded = 512u * 1024u * 1024u;
    return bytes && size && size <= INT_MAX && pixel_bytes &&
        stbi_info_from_memory(bytes, (int)size, width, height, &channels) &&
        *width > 0 && *height > 0 &&
        (size_t)*width <= max_decoded / pixel_bytes / (size_t)*height;
}
