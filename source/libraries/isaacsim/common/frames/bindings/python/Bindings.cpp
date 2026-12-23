// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
NB_MODULE(_bindings, module)
{
    namespace frames = isaacsim::common::frames;
    module.doc() = "Native helpers that name and decode frame publications of render products.";
    nanobind::class_<frames::FrameMetadata>(
        module, "FrameMetadata", "Publication identity and simulation timing decoded from a frame's metadata array.")
        .def_ro("generation", &frames::FrameMetadata::generation, "Producer generation, such as the stage identifier.")
        .def_ro("input_ordinal", &frames::FrameMetadata::inputOrdinal, "Ordinal of the stage state that was rendered.")
        .def_ro("output_ordinal", &frames::FrameMetadata::outputOrdinal, "Ordinal at which the frame was published.")
        .def_ro("time", &frames::FrameMetadata::time, "Simulation time of the rendered state in nanoseconds.");
    module.def("decode_frame_metadata", &frames::decodeFrameMetadata, nanobind::arg("metadata"),
               R"doc(Decode the metadata array of a frame publication.

Args:
    metadata: The ``(1, 4)`` uint64 metadata array read from :func:`frame_metadata_attribute`.

Returns:
    The decoded publication identity and timing.

Raises:
    ValueError: If the array does not have the metadata shape and dtype.)doc");
    module.def("frame_metadata_attribute", &frames::frameMetadataAttribute, nanobind::arg("product"),
               R"doc(Return the attribute that holds only the metadata array of a product's frames.

Args:
    product: Absolute RenderProduct path.

Returns:
    Name of the attribute that holds the product's frame metadata array.

Raises:
    ValueError: If the product path is not absolute.)doc");
    module.def("frame_attribute", &frames::frameAttribute, nanobind::arg("product"),
               R"doc(Return the product-qualified runtime buffer attribute name.

Args:
    product: Absolute RenderProduct path.

Returns:
    Name of the attribute that holds the product's frame publication.

Raises:
    ValueError: If the product path is not absolute.)doc");
}
