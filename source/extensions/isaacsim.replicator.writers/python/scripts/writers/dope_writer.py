# SPDX-FileCopyrightText: Copyright (c) 2022-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Writer for the DOPE (Deep Object Pose Estimation) dataset format."""

import io
import json
from typing import Any

import carb
import numpy as np
import omni.graph.core as og
from omni.replicator.core import AnnotatorRegistry, BackendDispatch, Writer, WriterRegistry
from omni.syntheticdata import SyntheticData

NodeTemplate, NodeConnectionTemplate = SyntheticData.NodeTemplate, SyntheticData.NodeConnectionTemplate
_ONCE_SYNC_GATE_NODE_TYPE = "omni.replicator.core.OgnRationalTimeSyncGateOnce"


class _NumpyEncoder(json.JSONEncoder):
    """JSON encoder that handles numpy arrays by converting them to lists."""

    def default(self, obj: Any) -> Any:
        """Serialize numpy arrays to JSON-compatible lists.

        Args:
            obj: The object to serialize. If it's a numpy array, converts to list.

        Returns:
            JSON-serializable representation of the object.
        """
        if isinstance(obj, np.ndarray):
            return obj.tolist()
        return json.JSONEncoder.default(self, obj)


__version__ = "0.0.1"


class DOPEWriter(Writer):
    """Basic writer capable of writing built-in annotator groundtruth.

    .. deprecated::
        This class has been deprecated and will be removed in the next major release.

    Args:
        output_dir: Output directory string that indicates the directory to save the results.
            If use_s3 == True, this will be the bucket name.
        class_name_to_index_map: Dictionary mapping class names to their corresponding indices.
        semantic_types: List of semantic types to consider when filtering annotator data.
        image_output_format: String that indicates the format of saved RGB images.
        use_s3: Boolean value that indicates whether output will be written to s3 bucket.
        bucket_name: Name of the S3 bucket when using S3 output.
        endpoint_url: Custom endpoint URL for S3 service.
        s3_region: AWS region for S3 bucket.

    Example:
        .. code-block:: python

            >>> import omni.replicator.core as rep
            >>> camera = rep.create.camera()
            >>> render_product = rep.create.render_product(camera, (512, 512))
            >>> writer = rep.WriterRegistry.get("DOPEWriter")
            >>> import carb
            >>> tmp_dir = carb.tokens.get_tokens_interface().resolve("${temp}/rgb")
            >>> writer.initialize(output_dir=tmp_dir, class_name_to_index_map=class_name_to_index_map)
            >>> writer.attach([render_product])
            >>> rep.orchestrator.run()
    """

    def __init__(
        self,
        output_dir: str,
        class_name_to_index_map: dict,
        semantic_types: list[str] = None,
        image_output_format: str = "png",
        use_s3: bool = False,
        bucket_name: str = "",
        endpoint_url: str = "",
        s3_region: str = "us-east-1",
    ) -> None:
        carb.log_warn(
            "Deprecation warning: DOPEWriter has been deprecated and will be removed in the next major release."
        )

        self._output_dir = output_dir
        self._frame_id = 0
        self._image_output_format = image_output_format
        self._last_frame_is_valid = True
        self.annotators = []
        self.class_to_index = class_name_to_index_map
        self.index_to_class = {i: c for c, i in class_name_to_index_map.items()}

        self.use_s3 = use_s3

        if self.use_s3:
            if len(bucket_name) < 3 or len(bucket_name) > 63:
                raise Exception(
                    "Name of s3 bucket must be between 3 and 63 characters long. Please pass in a new bucket name to --output_folder."
                )

            self.backend = BackendDispatch(
                output_dir=output_dir,
                key_prefix=output_dir,
                bucket=bucket_name,
                region=s3_region,
                endpoint_url=endpoint_url,
                overwrite=True,
            )
        else:
            self.backend = BackendDispatch({"paths": {"out_dir": output_dir}}, overwrite=True)

        self._backend = self.backend  # Kept for backwards compatibility

        # Specify the semantic types that will be included in output
        if semantic_types is None:
            semantic_types = ["class"]

        # RGB
        self.annotators.append(AnnotatorRegistry.get_annotator("rgb"))

        # Pose Data
        self.annotators.append(AnnotatorRegistry.get_annotator("dope", init_params={"semanticTypes": semantic_types}))

        # Object labels, keyed by the same semantic ids as the `bounding_box_3d` input of the `dope` annotator
        self.annotators.append(AnnotatorRegistry.get_annotator("bounding_box_3d"))

    def register_pose_annotator(config_data: dict) -> None:
        """Register the DOPE pose annotator.

        Args:
            config_data: General writer configuration used to initialize annotator parameters.
        """  # noqa: DOC102,DOC103,DOC106
        # The once-per-frame gate avoids re-firing at an unchanged sync time, which the action graph executor
        # reports as illegal cycle connections; older Replicator versions only provide the stock gate
        sync_gate_node_type = (
            _ONCE_SYNC_GATE_NODE_TYPE
            if og.get_node_type(_ONCE_SYNC_GATE_NODE_TYPE).is_valid()
            else "omni.graph.action.RationalTimeSyncGate"
        )
        AnnotatorRegistry.register_annotator_from_node(
            name="DopeSync",
            input_rendervars=[
                NodeConnectionTemplate(
                    "PostProcessDispatcher",
                    render_product_idxs=(),
                    attributes_mapping={
                        "outputs:referenceTimeNumerator": "inputs:rationalTimeNumerator",
                        "outputs:referenceTimeDenominator": "inputs:rationalTimeDenominator",
                    },
                ),
                NodeConnectionTemplate("CameraParams", attributes_mapping={"outputs:exec": "inputs:execIn"}),
                NodeConnectionTemplate("InstanceMapping", attributes_mapping={"outputs:exec": "inputs:execIn"}),
                NodeConnectionTemplate("bounding_box_3d", attributes_mapping={"outputs:exec": "inputs:execIn"}),
            ],
            node_type_id=sync_gate_node_type,
        )
        # Register annotator for Replicator telemetry tracking
        (
            AnnotatorRegistry._default_annotators.append("DopeSync")
            if "DopeSync" not in AnnotatorRegistry._default_annotators
            else None
        )

        AnnotatorRegistry.register_annotator_from_node(
            name="dope",
            input_rendervars=[
                NodeConnectionTemplate("DopeSync", attributes_mapping={"outputs:execOut": "inputs:exec"}),
                "CameraParams",
                "InstanceMapping",
                NodeConnectionTemplate("bounding_box_3d", attributes_mapping={"outputs:data": "inputs:boundingBox3d"}),
            ],
            node_type_id="isaacsim.replicator.writers.Dope",
            init_params={
                "width": config_data["WIDTH"],
                "height": config_data["HEIGHT"],
                "cameraRotation": np.array(config_data["CAMERA_ROTATION"]),
            },
            output_data_type=np.dtype(
                [
                    ("semanticId", "<u4"),
                    ("visibility", "<f4"),
                    ("location", "<f4", (3,)),
                    ("rotation", "<f4", (4,)),  # Quaternion
                    ("projected_cuboid", "<f4", (9, 2)),  # Includes Center
                ]
            ),
            output_is_2d=False,
        )
        # Register annotator for Replicator telemetry tracking
        (
            AnnotatorRegistry._default_annotators.append("dope")
            if "dope" not in AnnotatorRegistry._default_annotators
            else None
        )

    def setup_writer(config_data: dict, writer_config: dict) -> Any:
        """Initialize writer and attach render product.

        Args:
            config_data: A dictionary containing the general configurations for the script.
            writer_config: A dictionary containing writer-specific configurations.

        Returns:
            Initialized DOPE writer instance.
        """  # noqa: DOC102,DOC103
        writer = WriterRegistry.get("DOPEWriter")
        writer.initialize(
            output_dir=writer_config["output_folder"],
            class_name_to_index_map=config_data["CLASS_NAME_TO_INDEX"],
            use_s3=writer_config["use_s3"],
            bucket_name=writer_config["bucket_name"],
            endpoint_url=writer_config["endpoint_url"],
        )

        return writer

    def write(self, data: dict) -> None:
        """Write function called from the OgnWriter node on every frame to process annotator output.

        Args:
            data: A dictionary containing the annotator data for the current frame.
        """
        if not self._check_frame_validity(data):
            print(f"No training data in frame {self._frame_id} (object(s) fully occluded), skipping writing..")
            return

        for annotator in data:
            annotator_split = annotator.split("-")
            render_product_path = ""
            multi_render_prod = 0
            # multiple render_products
            if len(annotator_split) > 1:
                multi_render_prod = 1
                render_product_name = annotator_split[-1]
                render_product_path = f"{render_product_name}/"

            if annotator.startswith("rgb"):
                if multi_render_prod:
                    render_product_path += "rgb/"
                self._write_rgb(data, render_product_path, annotator)

            if annotator.startswith("dope"):
                bbox_annotator = annotator.replace("dope", "bounding_box_3d", 1)
                self._write_dope(data, render_product_path, annotator, bbox_annotator)

        self._frame_id += 1

    def _write_rgb(self, data: dict, render_product_path: str, annotator: str) -> None:
        image_id = f"{self._frame_id:06d}"

        file_path = f"{render_product_path}{image_id}.{self._image_output_format}"
        self._backend.write_image(file_path, data[annotator])

    def _write_dope(self, data: dict, render_product_path: str, annotator: str, bbox_annotator: str) -> None:
        image_id = f"{self._frame_id:06d}"

        dope_data = data[annotator]["data"]
        id_to_labels = data[bbox_annotator]["info"]["idToLabels"]

        objects = []

        for object in dope_data:
            labels = id_to_labels.get(str(object["semanticId"]), id_to_labels.get(int(object["semanticId"])))
            class_name = self._class_name_from_labels(labels)
            if class_name is None:
                continue
            class_name = f"0{class_name.lstrip('_')}" if class_name[0] == "_" else class_name

            groundtruth = {
                "class": class_name,
                "visibility": object["visibility"].astype(np.float64),
                "location": object["location"].astype(np.float64),
                "quaternion_wxyz": object["rotation"].astype(np.float64),
                "projected_cuboid": object["projected_cuboid"].astype(np.float64),
            }

            objects.append(groundtruth)

        output = {"camera_data": {}, "objects": objects}  # TO-DO: Add camera_data. This is not used for training script

        file_path = f"{render_product_path}{image_id}.json"
        buf = io.BytesIO()
        buf.write(json.dumps(output, indent=2, cls=_NumpyEncoder).encode())
        self._backend.write_blob(file_path, buf.getvalue())

    @staticmethod
    def _class_name_from_labels(labels: dict | None) -> str | None:
        """Return the class name from one bounding-box ``idToLabels`` entry.

        Prefers the ``class`` semantic type and falls back to the first non-empty type.

        Args:
            labels: Mapping of semantic type to label for one object.

        Returns:
            Class name, or None when no usable label is present.
        """
        if not labels:
            return None
        if labels.get("class"):
            return str(labels["class"])
        return next((str(value) for value in labels.values() if value), None)

    def _check_frame_validity(self, data: dict) -> bool:
        """Check and flag frame as valid if training data is present in the frame.

        Args:
            data: The frame data to check.

        Returns:
            True if frame is valid, False otherwise.
        """
        # Keys are suffixed with the render product name (`dope-<name>`) when multiple render products are attached
        self._last_frame_is_valid = any(
            val["visibility"] > 0.0
            for annotator, annotator_data in data.items()
            if annotator.startswith("dope") and isinstance(annotator_data, dict) and "data" in annotator_data
            for val in annotator_data["data"]
        )
        return self._last_frame_is_valid

    def is_last_frame_valid(self) -> bool:
        """Check if the last frame was valid (training data was present).

        Returns:
            True if the last frame was valid, False otherwise.
        """
        return self._last_frame_is_valid
