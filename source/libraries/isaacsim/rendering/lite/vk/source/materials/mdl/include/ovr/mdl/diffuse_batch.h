// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/mdl/diffuse_shader.h>
#include <span>

namespace ovr::mdl {
struct DiffuseRecord {
  uint32_t shaderClass{}, argumentWord{};
};
struct DiffuseResource {
  // Index into DiffuseBatch::images, or UINT32_MAX for an invalid MDL texture.
  uint32_t image{}, width{}, height{}, gammaBits{};
};
struct DiffuseBatch {
  // Immutable after upload/submission; retain the batch for in-flight
  // consumers. Records preserve input order. Equal source and shared snapshot
  // identities are stored once. No SDK handles or copied image pixels are
  // retained.
  std::vector<DiffuseRecord> records;
  std::vector<std::string> shaderClasses;
  std::vector<uint8_t> arguments;
  std::vector<DiffuseResource> resources;
  std::vector<std::shared_ptr<const ProgramImage>> images;
};
// Exactly one owner per slot. A raster program uses the same diffuse coverage
// class and image table, with an additional PBR payload for visible shading.
struct MaterialProgramSlot {
  std::shared_ptr<const DiffuseProgram> diffuse;
  std::shared_ptr<const RasterProgram> raster;
};
// Data-only counterpart of a material program. A null owner and kind zero
// select the ordinary instance material; live kinds use the shared fixed
// record schema. The batch retains images, not the input packet owners.
struct CommonMaterialSlot {
  std::shared_ptr<const ProgramBindings> bindings;
  uint32_t kind{};
};
// Assemble a complete owned upload batch. Records start on 16-byte boundaries;
// header resource bases address `resources` in entries, not bytes. Resources
// map local MDL texture indices to shared images. Bind the image's native
// format without hardware sRGB conversion: the shared material sampler applies
// gamma. Equal local resource tables share a range; data edits never specialize
// source. Returns only on full success; input programs and existing batches are
// untouched. No SDK calls, shader compilation, baking, or GPU allocation.
DiffuseBatch prepareDiffuseBatch(std::span<const DiffuseProgram>);
// Scene-owned variant. Repeated owners share argument records as well as code
// and images; input order is preserved. Does not clone ProgramBindings or hold
// the input program owners after return. Null records are rejected.
DiffuseBatch prepareSharedDiffuseBatch(
    std::span<const std::shared_ptr<const DiffuseProgram>>);
// Mixed scene batch. Source images, resource tables and identical program
// owners are shared across both kinds; input order and record lifetimes match
// prepareSharedDiffuseBatch. Invalid or ambiguous slots are rejected.
DiffuseBatch prepareSharedMaterialBatch(std::span<const MaterialProgramSlot>);
// Uses the same image/resource relocation and argument packing, without
// emitting material-class source or compiling shaders.
DiffuseBatch prepareCommonMaterialBatch(std::span<const CommonMaterialSlot>);
} // namespace ovr::mdl
