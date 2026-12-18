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

"""Capture the retained end state of a benchmark after timing stops, without advancing it.

``CaptureSession`` pauses the timeline once and guards the simulation clock and physics step
count: any capture that would advance them raises. Collectors attach probes to the workload's
existing render products and sensors; they never create replacement sensors, change resolution,
or switch the rendering mode, and they detach on errors.

- Cameras (``capture_images``) render while paused, so a writer attached after timing copies a
  fresh frame of the retained scene: RGB, metric depth, or instance segmentation.
- RTX lidar and radar do not render at a held time. ``capture_point_clouds`` reads the scan each
  product retained and requires it to be the last scan completed by the measurement end.
- PhysX raycasts and articulations are read directly (``capture_raycasts``, ``collect_*_endpoints``).
"""

from __future__ import annotations

import math
import time
from collections.abc import Sequence
from typing import Any

import numpy as np
from isaacsim.benchmark.services.validation_references import (
    depth_statistics,
    heading_from_quaternion,
    instance_coverage,
    return_statistics,
    visible_instances,
)

__all__ = [
    "DEFAULT_TIMEOUT_S",
    "TRANSFORM_TOLERANCE",
    "describe_product",
    "descriptions_match",
    "check_products",
    "CaptureSession",
    "capture_images",
    "capture_point_clouds",
    "capture_raycasts",
    "collect_robot_endpoints",
    "collect_articulation_endpoints",
]

DEFAULT_TIMEOUT_S = 60.0
"""Wall-clock budget of one capture."""
TRANSFORM_TOLERANCE = 1e-5
"""Absolute tolerance on transform entries and camera calibration when comparing sensor descriptions."""
_TIME_TOLERANCE_S = 1e-6
# Paused updates without a new scan after which a sensor's last scan is taken as settled.
_SETTLED_UPDATES = 2


def describe_product(stage: Any, path: str, anchor: str | None = None) -> dict:
    """Describe a render product's sensor, its pose, and its calibration.

    Args:
        stage: USD stage.
        path: Render-product path.
        anchor: Prim that carries the sensor (for example a robot chassis); the transform is then
            relative to it instead of the world.

    Returns:
        Product path, sensor path and type, resolution, output rate, transform, and camera calibration.

    Raises:
        ValueError: If the product does not have exactly one existing sensor, or the anchor is missing.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_capture as capture

        product = capture.describe_product(stage, "/Render/RenderProduct_Replicator")
    """
    from isaacsim.benchmark.services.fixed_step_start import SENSOR_RATE_ATTRIBUTES
    from pxr import Gf, Usd, UsdGeom, UsdRender

    product = UsdRender.Product(stage.GetPrimAtPath(path))
    targets = product.GetCameraRel().GetTargets() if product else []
    if len(targets) != 1 or not stage.GetPrimAtPath(targets[0]):
        raise ValueError(f"Expected one existing sensor on render product {path}")
    sensor = stage.GetPrimAtPath(targets[0])
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    transform = cache.GetLocalToWorldTransform(sensor)
    description = {
        "path": path,
        "sensor": str(targets[0]),
        "sensor_type": sensor.GetTypeName(),
        "resolution": [int(value) for value in product.GetResolutionAttr().Get()],
        "rate_hz": _read_effective_rate(sensor, SENSOR_RATE_ATTRIBUTES),
    }
    if anchor is not None:
        if not stage.GetPrimAtPath(anchor):
            raise ValueError(f"Missing sensor anchor: {anchor}")
        transform = Gf.Matrix4d(transform) * cache.GetLocalToWorldTransform(stage.GetPrimAtPath(anchor)).GetInverse()
        description["anchor"] = anchor
    description["transform"] = np.asarray(transform, dtype=np.float64).ravel().tolist()
    camera = UsdGeom.Camera(sensor)
    if camera:
        description["calibration"] = [
            float(camera.GetFocalLengthAttr().Get()),
            float(camera.GetHorizontalApertureAttr().Get()),
            float(camera.GetVerticalApertureAttr().Get()),
            *map(float, camera.GetClippingRangeAttr().Get()),
        ]
    return description


def _read_effective_rate(prim: Any, names: Sequence[str]) -> float | None:
    """Return a sensor's output rate in Hz, including schema fallbacks, or None if it has none."""
    for name in names:
        attribute = prim.GetAttribute(name)
        value = attribute.Get() if attribute else None
        if isinstance(value, (int, float)) and math.isfinite(value) and value > 0:
            return float(value)
    return None


def descriptions_match(actual: dict, expected: dict, tolerance: float = TRANSFORM_TOLERANCE) -> bool:
    """Compare sensor descriptions: identities exactly, transform and calibration within a tolerance.

    Args:
        actual: Observed description.
        expected: Description recorded during loading.
        tolerance: Absolute tolerance on transform and calibration entries.

    Returns:
        Whether the descriptions agree.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_capture as capture

        unchanged = capture.descriptions_match(capture.describe_product(stage, product["path"]), product)
    """
    if set(actual) != set(expected):
        return False
    for key, value in actual.items():
        if key in ("transform", "calibration"):
            first, second = np.asarray(value, dtype=np.float64), np.asarray(expected[key], dtype=np.float64)
            if first.shape != second.shape or not np.allclose(first, second, rtol=0, atol=tolerance):
                return False
        elif value != expected[key]:
            return False
    return True


def check_products(report: Any, stage: Any, products: Sequence[dict]) -> None:
    """Check that every sensor kept the identity, pose, and calibration it had during loading.

    Args:
        report: Validation report.
        stage: USD stage.
        products: Descriptions recorded during loading with ``describe_product``.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_capture as capture

        capture.check_products(report, stage, products)
    """
    for index, expected in enumerate(products):
        actual = describe_product(stage, expected["path"], expected.get("anchor"))
        report.check(
            f"product_{index}_configuration",
            descriptions_match(actual, expected),
            f"Sensor changed since loading: {expected['sensor']}",
        )


class CaptureSession:
    """Pause the retained end state and guard it while validation probes capture outputs.

    Pausing does not step physics. The session records the end time and physics step count, and
    every update it performs must leave both unchanged. Attached writers are detached on exit;
    detach errors become the incomplete check ``probe_cleanup``.

    Args:
        report: Validation report receiving ``benchmark_end_*`` metrics.
        timeout_seconds: Wall-clock budget for the session's captures.

    Raises:
        RuntimeError: If pausing advanced the simulation.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_capture as capture

        with capture.CaptureSession(report) as session:
            capture.capture_images(report, session, products, rgb=True)
    """

    def __init__(self, report: Any, timeout_seconds: float = DEFAULT_TIMEOUT_S) -> None:
        import isaacsim.core.experimental.utils.app as app_utils
        import omni.timeline
        from isaacsim.core.simulation_manager import SimulationManager

        if not (math.isfinite(timeout_seconds) and timeout_seconds > 0):
            raise ValueError("Capture timeout must be finite and positive")
        self.report = report
        # No isaacsim.core.experimental.utils.app helper reads the current timeline time.
        self.timeline = omni.timeline.get_timeline_interface()
        self._steps = SimulationManager.get_num_physics_steps
        self.end_time = self.timeline.get_current_time()
        self.end_steps = self._steps()
        if app_utils.is_playing():
            app_utils.pause()
        self.check_unchanged()
        self.deadline = time.monotonic() + timeout_seconds
        self.updates = 0
        self._writers: list[Any] = []
        report.metrics.update(benchmark_end_sim_time_s=self.end_time, benchmark_end_physics_steps=self.end_steps)

    def __enter__(self) -> CaptureSession:
        """Return the session for use in a ``with`` block."""
        return self

    def __exit__(self, *exc_info: object) -> None:
        """Close the session, detaching every writer it attached."""
        self.close()

    @property
    def expired(self) -> bool:
        """Whether the wall-clock budget is spent.

        Example:

        .. code-block:: python

            while not session.expired:
                session.update()
        """
        return time.monotonic() >= self.deadline

    def check_unchanged(self) -> None:
        """Raise if the simulation time or the physics step count moved since the measurement end.

        Raises:
            RuntimeError: If the retained state advanced.

        Example:

        .. code-block:: python

            session.check_unchanged()
        """
        if self.timeline.get_current_time() != self.end_time or self._steps() != self.end_steps:
            raise RuntimeError("Validation capture advanced the simulation")

    def attach(self, writer: Any, path: str) -> None:
        """Attach a writer to one existing render product; the session owns its cleanup.

        Args:
            writer: Replicator writer.
            path: Render-product path.

        Example:

        .. code-block:: python

            session.attach(writer, "/Render/RenderProduct_Replicator")
        """
        self._writers.append(writer)
        writer.attach([path], trigger=None)

    def update(self) -> None:
        """Render one paused frame for every attached writer.

        Raises:
            RuntimeError: If the update advanced the simulation.

        Example:

        .. code-block:: python

            session.update()
        """
        import omni.replicator.core as rep

        for writer in self._writers:
            writer.schedule_write()
        rep.orchestrator.step(delta_time=0.0, pause_timeline=True, wait_for_render=True)
        self.updates += 1
        self.check_unchanged()

    def close(self) -> None:
        """Detach every attached writer, keeping cleanup errors in the report.

        Example:

        .. code-block:: python

            session.close()
        """
        while self._writers:
            writer = self._writers.pop()
            try:
                writer.detach()
            except Exception as error:  # noqa: BLE001
                self.report.incomplete("probe_cleanup", f"{type(error).__name__}: {error}")
        self.report.metrics["validation_capture_updates"] = self.updates


def _copy(value: Any) -> Any:
    """Copy an annotator value while the writer owns the native buffer."""
    if isinstance(value, dict):
        return {key: _copy(item) for key, item in value.items()}
    if hasattr(value, "numpy"):
        value = value.numpy()
    return np.array(value, copy=True) if isinstance(value, np.ndarray) else value


def _make_writer(annotators: Sequence[tuple[str, dict]]) -> Any:
    """Create a writer that keeps the first payload in which every annotator delivered data."""
    import omni.replicator.core as rep

    class _CopyWriter(rep.Writer):
        def __init__(self) -> None:
            # Explicit indices attach these instances directly instead of registry clones.
            self.annotators = [
                rep.AnnotatorRegistry.get_annotator(name, init_params=params or None, render_product_idxs=[0])
                for name, params in annotators
            ]
            self.names = [name for name, _ in annotators]
            self.data_structure = "renderProduct"
            self.payload: dict | None = None

        def write(self, data: dict) -> None:
            """Keep the first complete payload that holds every requested output."""
            if self.payload is not None:
                return
            for payload in data.get("renderProducts", {}).values():
                copied = {name: _copy(payload.get(name)) for name in self.names}
                values = [item.get("data") if isinstance(item, dict) else item for item in copied.values()]
                # Instance labels arrive top level in the payload; the first frame can have none.
                labels = copied.get("instance_id_segmentation", {}) or {}
                if all(isinstance(value, np.ndarray) and value.size for value in values) and (
                    "instance_id_segmentation" not in copied or labels.get("idToLabels")
                ):
                    self.payload = copied
                    return

    return _CopyWriter()


def capture_images(
    report: Any,
    session: CaptureSession,
    products: Sequence[dict],
    *,
    rgb: bool = False,
    depth: str | None = None,
    segmentation: bool = False,
    reference_products: Sequence[int] | None = None,
) -> None:
    """Render the retained scene once more from each camera product and record its outputs.

    Artifacts per reference product ``i``: ``product_<i>_rgba.png`` (golden RGB), ``product_<i>_depth_m.npy``
    (metric depth), and ``product_<i>_class_coverage.json`` (pixel fraction per prim path). The other
    products only render their first output and are checked for a delivered frame; with ``rgb``, also for
    the expected layout and a non-empty image.

    Args:
        report: Validation report.
        session: Paused capture session.
        products: Camera product descriptions.
        rgb: Capture the ``rgb`` annotator.
        depth: Depth annotator to capture, such as ``DepthSensorDistance``; None skips depth.
        segmentation: Capture ``instance_id_segmentation`` and check that labeled instances are visible.
        reference_products: Positions of the products whose outputs become reference artifacts; None means
            every product. A benchmark that scales its camera count keeps references for a fixed camera.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_capture as capture

        with capture.CaptureSession(report) as session:
            capture.capture_images(report, session, products, rgb=True, segmentation=True)
    """
    from PIL import Image

    annotators = [("rgb", {})] if rgb else []
    if depth:
        annotators.append((depth, {}))
    if segmentation:
        annotators.append(("instance_id_segmentation", {"colorize": False}))
    if not annotators or not products:
        raise ValueError("Image capture requires products and at least one output")
    # Unsupported by design: tick-rate cameras (--tick-rate > 0) are not validated; official configs use 0.
    timed = [product["path"] for product in products if product.get("rate_hz")]
    if timed:
        raise ValueError(f"Cameras with an output rate render only as time advances; cannot capture paused: {timed}")
    referenced = set(range(len(products)) if reference_products is None else reference_products)
    if not referenced <= set(range(len(products))):
        raise ValueError(f"Reference products {sorted(referenced)} are not among {len(products)} products")
    checked_only = annotators[:1]
    writers = []
    for index, product in enumerate(products):
        writer = _make_writer(annotators if index in referenced else checked_only)
        session.attach(writer, product["path"])
        writers.append(writer)
    while any(writer.payload is None for writer in writers) and not session.expired:
        session.update()
    missing = []
    for index, (product, writer) in enumerate(zip(products, writers)):
        if writer.payload is None:
            missing.append(product["path"])
            continue
        width, height = product["resolution"]
        if rgb:
            image = writer.payload["rgb"]["data"]
            valid = image.dtype == np.uint8 and image.shape == (height, width, 4)
            report.check(f"product_{index}_rgba_layout", valid, f"Received {image.shape} {image.dtype}")
            report.check(f"product_{index}_rgba_nonempty", valid and bool(image[..., :3].any()), "Black image")
            if valid and index in referenced:
                path = report.directory / f"product_{index}_rgba.png"
                Image.fromarray(image).save(path)
                report.add_artifact(path)
        if index not in referenced:
            continue
        if depth:
            values = np.squeeze(writer.payload[depth]["data"])
            statistics = depth_statistics(values)
            report.metrics.update({f"product_{index}_{key}": value for key, value in statistics.items()})
            report.check(
                f"product_{index}_depth_values", statistics["invalid_depth_count"] == 0, "NaN or negative depth"
            )
            report.check(f"product_{index}_depth_returns", statistics["valid_depth_count"] > 0, "No valid depth")
            report.save_array(f"product_{index}_depth_m", values)
        if segmentation:
            output = writer.payload["instance_id_segmentation"]
            coverage = instance_coverage(output["data"], output["idToLabels"])
            visible = visible_instances(coverage)
            report.metrics[f"product_{index}_visible_instances"] = len(visible)
            report.metrics[f"product_{index}_visible_instance_fraction"] = sum(visible.values())
            report.check(f"product_{index}_instances_visible", bool(visible), "No labeled instance is in view")
            report.save_json(f"product_{index}_class_coverage", {**coverage, "product": product["path"]})
    if missing:
        report.incomplete("all_products_captured", f"No complete output before the deadline: {missing}")
    else:
        report.check("all_products_captured", True)


def _read_scan(annotator: Any) -> dict | None:
    """Copy the retained scan of a ``GenericModelOutput`` annotator, or None before the first scan."""
    from isaacsim.sensors.experimental.rtx import parse_generic_model_output_data
    from isaacsim.sensors.experimental.rtx.generic_model_output import CoordsType, ElementFlags, Modality

    data = annotator.get_data(do_array_copy=True)
    raw = data.get("data") if isinstance(data, dict) else data
    if raw is None or not np.asarray(raw).size:
        return None
    gmo = parse_generic_model_output_data(raw)
    count = int(gmo.numElements)
    coordinates = np.column_stack([np.asarray(values)[:count] for values in (gmo.x, gmo.y, gmo.z)]).astype(np.float32)
    spherical = gmo.elementsCoordsType == CoordsType.SPHERICAL
    # Validity follows the point-cloud extractor node: the VALID flag (lidar only) and, in
    # spherical coordinates, a positive distance.
    valid = np.ones(count, dtype=bool)
    if gmo.modality == Modality.LIDAR:
        valid &= (np.asarray(gmo.flags)[:count] & int(ElementFlags.VALID)) != 0
    if spherical:
        valid &= coordinates[:, 2] >= 1e-6
    return {
        "count": count,
        "frame_end_ns": int(gmo.frameEnd.timestampNs),
        "timestamp_ns": int(gmo.timestampNs),
        "spherical": spherical,
        "returns": coordinates[valid],
    }


def capture_point_clouds(
    report: Any, session: CaptureSession, products: Sequence[dict], indices: Sequence[int] | None = None
) -> None:
    """Record the last scan each RTX lidar or radar product completes with the timeline held at the end.

    A newly attached ``GenericModelOutput`` annotator returns the product's retained scan. Which scan is
    retained depends on pipeline latency (on multi-GPU hosts the last rendered frame's scan is already
    out; on one GPU it arrives an update later), so paused updates run until no product's scan changes
    for ``_SETTLED_UPDATES`` updates. The updates do not wait for a render: a lidar product renders no new
    frame at a held time, and no other product (such as a viewport) is required to render. Time is held,
    so this settles on the same scan on every machine: the last one the final rendered frame completes.
    That scan must end within one output period of the measurement end (``product_<i>_scan_at_end``).
    Only coarse statistics are recorded: return counts and range quantiles of the valid returns.

    Args:
        report: Validation report.
        session: Paused capture session.
        products: Lidar or radar product descriptions with ``rate_hz``.
        indices: Product index of each entry in artifact and check names; defaults to its position.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_capture as capture

        with capture.CaptureSession(report) as session:
            capture.capture_point_clouds(report, session, lidar_products)
    """
    import omni.replicator.core as rep

    # RTX sensors run on the timeline clock; the settled scan ends within one period of the end.
    windows = [
        (session.end_time - period, session.end_time + period)
        for period in (1.0 / (product["rate_hz"] or math.inf) for product in products)
    ]
    probes, scans = [], {}
    try:
        for product in products:
            annotator = rep.AnnotatorRegistry.get_annotator("GenericModelOutput", render_product_idxs=[0])
            probes.append(annotator)
            annotator.attach([product["path"]])
        previous, settled = None, 0
        while True:
            for index in range(len(products)):
                scan = _read_scan(probes[index])
                if scan is not None:
                    scans[index] = scan
            ends = [scans[index]["frame_end_ns"] if index in scans else None for index in range(len(products))]
            settled = settled + 1 if ends == previous and None not in ends else 0
            if settled >= _SETTLED_UPDATES or session.expired:
                break
            previous = ends
            # Let the renderer deliver the scans in flight, with time held. RTX lidar products do not render
            # a new frame at a held time, so waiting for a render could only end at Replicator's render-wait
            # limit when no other product renders; the settling loop and the session deadline bound this instead.
            rep.orchestrator.step(delta_time=0.0, pause_timeline=True, wait_for_render=False)
            session.updates += 1
            session.check_unchanged()
    finally:
        for annotator in probes:
            try:
                annotator.detach()
            except Exception as error:  # noqa: BLE001
                report.incomplete("probe_cleanup", f"{type(error).__name__}: {error}")
    names = [f"product_{index}" for index in (indices if indices is not None else range(len(products)))]
    for index, (product, name) in enumerate(zip(products, names, strict=True)):
        scan = scans.get(index)
        if scan is None:
            report.incomplete(f"{name}_scan_at_end", f"No scan retained by {product['path']}")
            continue
        end = scan["frame_end_ns"] * 1e-9
        lower, upper = windows[index]
        report.metrics.update(
            {
                f"{name}_return_count": scan["count"],
                f"{name}_scan_end_ns": scan["frame_end_ns"],
                **{f"{name}_{key}": value for key, value in return_statistics(_ranges(scan)).items()},
            }
        )
        report.check(
            f"{name}_scan_at_end",
            lower + _TIME_TOLERANCE_S < end <= upper + _TIME_TOLERANCE_S,
            f"Scan ended at {end} s, not within one output period of the end ({lower}, {upper}] s",
        )
        report.check(f"{name}_finite_returns", bool(np.isfinite(scan["returns"]).all()), "Nonfinite returns")
        report.check(f"{name}_nonempty_returns", len(scan["returns"]) > 0, "The scan has no valid return")


def _ranges(scan: dict) -> np.ndarray:
    """Return the finite range of each valid return, from spherical or Cartesian coordinates."""
    returns = scan["returns"].astype(np.float64)
    ranges = returns[:, 2] if scan["spherical"] else np.linalg.norm(returns, axis=1)
    return ranges[np.isfinite(ranges)]


def capture_raycasts(report: Any, paths: Sequence[str], min_range: float, max_range: float) -> None:
    """Record the last PhysX raycast readings without an update.

    Args:
        report: Validation report.
        paths: Raycast sensor prim paths.
        min_range: Minimum sensor range in meters.
        max_range: Maximum sensor range in meters; readings at it are misses.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_capture as capture

        capture.capture_raycasts(report, ["/World/PhysxLidar_0"], min_range=0.4, max_range=100.0)
    """
    from isaacsim.sensors.experimental.physics import Raycast, RaycastSensor

    for index, path in enumerate(paths):
        data = RaycastSensor(Raycast(path, reset_xform_op_properties=False)).get_data()
        depths = report.save_array(f"sensor_{index}_ranges_m", np.asarray(data["depths"]))
        hits = (depths >= min_range) & (depths < max_range)
        report.metrics[f"sensor_{index}_hit_count"] = int(np.count_nonzero(hits))
        report.metrics[f"sensor_{index}_hit_fraction"] = float(np.mean(hits)) if hits.size else 0.0
        finite = all(np.isfinite(np.asarray(data[key])).all() for key in ("depths", "hit_positions"))
        report.check(f"sensor_{index}_finite_values", bool(depths.size) and finite, "Empty or nonfinite readings")
        report.check(f"sensor_{index}_geometry_visible", bool(hits.any()), "No ray hit the scene")


def _record_robot(report: Any, index: int, values: dict[str, Any], wheel_error: Any = None) -> bool:
    """Save one robot's end state and return whether it is finite."""
    finite = True
    for name, value in values.items():
        array = report.save_array(f"robot_{index}_{name}", np.asarray(value))
        finite &= bool(array.size) and bool(np.isfinite(array).all())
    report.save_array(f"robot_{index}_heading_rad", [heading_from_quaternion(values["orientation_wxyz"])])
    if wheel_error is not None:
        error = np.asarray(wheel_error, dtype=np.float64)
        report.metrics[f"robot_{index}_wheel_tracking_error_max_radps"] = float(np.max(np.abs(error)))
    return finite


def collect_robot_endpoints(
    report: Any, robots: Sequence[Any], expected_count: int, wheel_targets: Sequence[float] | None = None
) -> None:
    """Record the end state of single-articulation robots without stepping or resetting them.

    Args:
        report: Validation report.
        robots: ``SingleArticulation``-style robots; wheel tracking uses ``get_wheel_velocities``.
        expected_count: Number of robots the workload created.
        wheel_targets: Commanded wheel velocities in rad/s, if the robots are driven.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_capture as capture

        capture.collect_robot_endpoints(report, robots, len(robots), wheel_targets=[0.0, 5.0])
    """
    report.check("robot_count", len(robots) == expected_count > 0, f"{len(robots)} of {expected_count} robots")
    finite = True
    for index, robot in enumerate(robots):
        position, orientation = robot.get_world_pose()
        values = {
            "position_m": position,
            "orientation_wxyz": orientation,
            "joint_position_native": robot.get_joint_positions(),
            "joint_velocity_native": robot.get_joint_velocities(),
            "root_linear_velocity_mps": robot.get_linear_velocity(),
            "root_angular_velocity_radps": robot.get_angular_velocity(),
        }
        error = None
        if wheel_targets is not None:
            error = np.asarray(robot.get_wheel_velocities(), dtype=np.float64) - np.asarray(wheel_targets)
        finite &= _record_robot(report, index, values, error)
    report.check("endpoint_state_finite", finite, "Empty or nonfinite robot state")


def collect_articulation_endpoints(
    report: Any,
    robots: Any,
    expected_count: int,
    wheel_names: Sequence[str] | None = None,
    wheel_targets: Sequence[float] | None = None,
) -> None:
    """Record the end state of an articulation view without stepping or resetting it.

    Args:
        report: Validation report.
        robots: ``isaacsim.core.experimental.prims.Articulation`` view.
        expected_count: Number of robots the workload created.
        wheel_names: Driven wheel joints, if any.
        wheel_targets: Commanded velocities of ``wheel_names`` in rad/s.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_capture as capture

        capture.collect_articulation_endpoints(report, robots, 2, ["left_wheel", "right_wheel"], [5.0, -5.0])
    """
    count = len(robots)
    report.check("robot_count", count == expected_count > 0, f"{count} of {expected_count} robots")
    positions, orientations = (value.numpy() for value in robots.get_world_poses())
    linear, angular = (value.numpy() for value in robots.get_velocities())
    joints, velocities = robots.get_dof_positions().numpy(), robots.get_dof_velocities().numpy()
    wheels = None
    if wheel_names:
        indices = robots.get_dof_indices(list(wheel_names))
        wheels = robots.get_dof_velocities(dof_indices=indices).numpy() - np.asarray(wheel_targets)
    finite = True
    for index in range(count):
        values = {
            "position_m": positions[index],
            "orientation_wxyz": orientations[index],
            "joint_position_native": joints[index],
            "joint_velocity_native": velocities[index],
            "root_linear_velocity_mps": linear[index],
            "root_angular_velocity_radps": angular[index],
        }
        finite &= _record_robot(report, index, values, None if wheels is None else wheels[index])
    report.check("endpoint_state_finite", finite, "Empty or nonfinite robot state")
