# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Capture a monochrome SPG image and colored segmentation of a red cube."""

import argparse
from pathlib import Path

from isaacsim import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("--test", action="store_true", help="Check the saved files and labels and run headlessly.")
args, _ = parser.parse_known_args()
simulation_app = SimulationApp({"headless": args.test})

import carb.settings
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.replicator.core as rep
from isaacsim.sensors.experimental.rtx import RtxCamera, SPGNode
from pxr import UsdGeom

OUTPUT_DIR = (Path.cwd() / "_out_monochrome_spg").resolve()


class MonochromeSegmentationWriter(rep.Writer):
    """Write one render product's grayscale images and colored semantic segmentation.

    Args:
        output_dir: Directory for the images and color-to-class label maps.
    """

    def __init__(self, output_dir: str) -> None:
        self.version = "1.0.0"
        # Request grayscale pixels and a color-coded class mask from the same camera.
        self.annotators = [
            "LdrGrayscale",
            rep.AnnotatorRegistry.get_annotator(
                "semantic_segmentation",
                init_params={"colorize": True},
            ),
        ]
        # Save images and labels through Replicator's background `DiskBackend` I/O.
        self.backend = rep.backends.get("DiskBackend")
        self.backend.initialize(output_dir=output_dir)
        self._frame_id = 0

    def write(self, data: dict) -> None:
        """Schedule image and label writes for the captured frame.

        Args:
            data: Annotator outputs for the single attached render product.
        """
        frame = f"{self._frame_id:06d}"
        segmentation = data["semantic_segmentation"]
        # The SPG kernel produces RGBA with equal RGB channels. Save one channel.
        self.backend.schedule(
            rep.functional.write_image,
            path=f"mono/{frame}.png",
            data=np.asarray(data["LdrGrayscale"])[..., 0].copy(),
        )
        self.backend.schedule(
            rep.functional.write_image,
            path=f"segmentation/{frame}.png",
            data=np.asarray(segmentation["data"]).copy(),
        )
        # Save the color-to-class mapping needed to interpret the segmentation image.
        self.backend.schedule(
            rep.functional.write_json,
            path=f"labels/{frame}.json",
            data=segmentation["info"]["idToLabels"],
        )
        self._frame_id += 1


def run_example() -> None:
    """Capture one labeled monochrome frame using a Sensor Processing Graph."""
    # Enable Sensor Processing Graph (SPG) image processing after GPU rendering.
    app_utils.enable_extension("omni.rtx.spg")
    settings = carb.settings.get_settings()
    settings.set("/rtx/spg/enabled", True)
    settings.set("/rtx/post/dlss/execMode", 2)
    rep.orchestrator.set_capture_on_play(False)

    # Load the default stage, including its ground plane and lighting.
    stage_utils.create_new_stage(template="default stage")
    cube = rep.functional.create.cube(position=(0, 0, 0.5), parent="/World", name="RedCube")
    UsdGeom.Gprim(cube).CreateDisplayColorAttr().Set([(1.0, 0.0, 0.0)])
    # Label the cube so semantic segmentation can identify its pixels.
    rep.functional.modify.semantics(cube, {"class": "cube"}, mode="add")

    # A render product pairs this camera with the image resolution to capture.
    camera = rep.functional.create.camera(position=(5, 5, 5), look_at=(0, 0, 0), parent="/World", name="Camera")
    camera_sensor = RtxCamera(str(camera.GetPath()))
    render_product = rep.create.render_product(camera, (512, 512))

    # Locate the bundled grayscale GPU code and the Lua script that launches it.
    extension_path = Path(app_utils.get_extension_path("isaacsim.sensors.experimental.rtx"))
    kernel = extension_path / "data" / "spg" / "kernels" / "GrayscaleKernel.cu"
    # Add one SPG step that reads the color image and produces a grayscale image.
    camera_sensor.author_spg(
        SPGNode(
            "GrayscaleKernel",
            str(kernel),
            sub_identifier="grayscale",
            inputs=["LdrColor"],
            outputs=["LdrGrayscale"],
        ),
        # Route `LdrColor` through the kernel to `LdrGrayscale`.
        connections=[
            ("LdrColor", "GrayscaleKernel.inputs:LdrColor"),
            ("GrayscaleKernel.outputs:LdrGrayscale", "LdrGrayscale"),
        ],
        render_product=render_product.path,
    )
    # Expose the grayscale output as an annotator so Replicator writers can read it.
    rep.AnnotatorRegistry.register_annotator_from_aov(
        aov="LdrGrayscale", output_data_type=np.uint8, output_channels=4, is_gpu_enabled=True
    )
    # Attach a manually triggered writer to keep both image outputs paired.
    rep.writers.register_writer(MonochromeSegmentationWriter)
    writer = rep.writers.get(
        "MonochromeSegmentationWriter",
        init_params={"output_dir": str(OUTPUT_DIR)},
        render_products=[render_product.path],
        trigger=None,
    )
    try:
        # Apply the scene and sensor setup before requesting the capture.
        app_utils.update_app()

        # Request one paired sample and render its capture frame.
        writer.schedule_write()
        rep.orchestrator.step(delta_time=0.0, rt_subframes=8)
        # Finish the background disk writes before releasing the capture resources.
        rep.orchestrator.wait_until_complete()
        print(f"Saved monochrome image, colored segmentation, and labels to {OUTPUT_DIR}")
    finally:
        writer.detach()
        render_product.destroy()


run_example()

# <start-sdg-monochrome-sensor-spg-test>
if args.test:
    import json

    app_utils.enable_extension("isaacsim.test.utils")
    app_utils.enable_extension("isaacsim.replicator.examples")
    from isaacsim.test.utils.file_validation import validate_folder_contents
    from isaacsim.test.utils.image_comparison import compare_images_in_directories

    if not validate_folder_contents(
        path=OUTPUT_DIR,
        recursive=True,
        expected_counts={"png": 2, "json": 1},
        fail_on_empty_files=True,
    ):
        raise AssertionError(f"Expected two images and one label map under {OUTPUT_DIR}")

    golden_dir = (
        Path(app_utils.get_extension_path("isaacsim.replicator.examples"))
        / "isaacsim"
        / "replicator"
        / "examples"
        / "tests"
        / "data"
        / "golden"
        / "_out_monochrome_spg"
    )
    # Allow small shading differences while keeping the class-mask comparison tight.
    mean_diff_tolerances = {"mono": 5.0, "segmentation": 0.1}
    for modality, tolerance in mean_diff_tolerances.items():
        comparison = compare_images_in_directories(
            golden_dir=str(golden_dir / modality),
            test_dir=str(OUTPUT_DIR / modality),
            path_pattern=r"^000000\.png$",
            allclose_rtol=None,
            allclose_atol=None,
            mean_tolerance=tolerance,
            print_all_stats=False,
        )
        if not comparison["all_passed"]:
            raise AssertionError(f"{modality} golden image comparison failed (mean tolerance={tolerance})")

    labels = json.loads((OUTPUT_DIR / "labels" / "000000.json").read_text())
    if not any(label.get("class") == "cube" for label in labels.values()):
        raise AssertionError("Cube class is absent from label map")
    print("[SDG][Test][PASS] Monochrome SPG capture and colored segmentation validated.")
# <end-sdg-monochrome-sensor-spg-test>

simulation_app.close()
