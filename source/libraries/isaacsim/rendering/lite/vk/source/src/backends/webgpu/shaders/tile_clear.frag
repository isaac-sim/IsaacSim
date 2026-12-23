#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// WebGPU clears whole attachments only. Vulkan clears one shadow atlas tile
// with vkCmdClearAttachments; this writes the clear depth across the tile's
// viewport instead.
layout(set=2,binding=0,std140) uniform Tile {vec4 depth;} tile;
void main() { gl_FragDepth=tile.depth.x; }
