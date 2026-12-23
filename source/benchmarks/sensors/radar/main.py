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

"""Profile ovrtx running a ring of RTX radars.

Places ``--num-sensors`` ``OmniRadar`` prims around the authored environment, steps their ``PointCloud`` render
products for ``--num-frames`` frames, and reads the detections back each frame.

A radar emits detections at its own scan rate, so a step only produces a frame once a scan completes. With the
default 10 Hz rate the generic WPM DMAT model is specified at and the default 1/60 s step, that is one frame every
six steps, so keep ``--num-frames`` well above six or the run will not cover a whole scan. Raising ``--frame-rate``
degenerates the model's scan pattern -- the sensor keeps emitting frames but they carry no detections -- so the run
fails rather than reporting a time for empty work.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import tempfile
import time
from collections.abc import Callable, Mapping, Sequence
from contextlib import ExitStack
from fractions import Fraction
from pathlib import Path
from typing import TYPE_CHECKING, Any

sys.dont_write_bytecode = True

from isaacsim.performance.benchmarking import benchmark  # noqa: E402

if TYPE_CHECKING:
    import numpy as np

DEFAULT_OUTPUT_DIR = Path(
    os.environ.get("ISAACSIM_BENCHMARK_OUTPUT_DIR") or Path(tempfile.gettempdir()) / "isaacsim-benchmarks"
).expanduser()


def _positive_int(text: str) -> int:
    """Convert one argument to an integer of at least one.

    Args:
        text: Command-line text to convert.

    Returns:
        The parsed integer.

    Raises:
        ArgumentTypeError: The value is less than one.
    """
    value = int(text)
    if value < 1:
        raise argparse.ArgumentTypeError(f"{text} is not an integer of at least 1")
    return value


def positive_float(text: str) -> float:
    """Convert one argument to a number greater than zero.

    Args:
        text: Command-line text to convert.

    Returns:
        The parsed number.

    Raises:
        ArgumentTypeError: The value is not greater than zero.
    """
    value = float(text)
    if value <= 0.0:
        raise argparse.ArgumentTypeError(f"{text} is not a number greater than zero")
    return value


def parse_arguments(
    identifier: str,
    description: str,
    *,
    sensor_count: int = 1,
    frame_count: int = 1000,
    resolution: tuple[int, int] = (1280, 720),
    extend: Callable[[argparse.ArgumentParser], None] | None = None,
    argv: list[str] | None = None,
) -> argparse.Namespace:
    """Parse the benchmark command line."""
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument(
        "--num-sensors",
        dest="sensor_count",
        type=_positive_int,
        default=sensor_count,
        help="Number of sensors to place.",
    )
    parser.add_argument(
        "--num-frames", dest="frame_count", type=_positive_int, default=frame_count, help="Number of measured frames."
    )
    parser.add_argument(
        "--warmup-frames",
        type=int,
        choices=(1,),
        default=1,
        help="Fixed to one: the first renderer step completes shader compilation and initial loading.",
    )
    parser.add_argument(
        "--resolution",
        nargs=2,
        type=_positive_int,
        default=list(resolution),
        metavar=("WIDTH", "HEIGHT"),
        help="Render product resolution in pixels.",
    )
    parser.add_argument(
        "--time-step",
        dest="delta_time",
        type=positive_float,
        default=1.0 / 60.0,
        help="Simulated time between rendered frames, in seconds.",
    )
    parser.add_argument(
        "--readback",
        choices=("none", "cpu", "cuda"),
        default=None,
        help="Device for per-frame readback (default: cuda, or cpu with --driver sensor-participant); 'none' "
        "renders without reading results.",
    )
    parser.add_argument(
        "--driver",
        choices=("direct", "sensor-participant"),
        default="direct",
        help="'direct' steps an ovrtx.Renderer from the benchmark (default). 'sensor-participant' steps a simulation "
        "in which an isaacsim.sensors.participant renders the sensors, as applications do.",
    )
    parser.add_argument(
        "--renderer",
        choices=("full.rtx",),
        default="full.rtx",
        help="Renderer library that the sensor participant's provider loads. Only OVRTX renders this sensor.",
    )
    parser.add_argument(
        "--gpus",
        dest="active_cuda_gpus",
        default=None,
        metavar="INDICES",
        help="Comma-separated CUDA device indices for the renderer, for example '0,1'.",
    )
    parser.add_argument(
        "--renderer-profiling",
        action="store_true",
        help="Let the renderer emit its own internal profiling events alongside the benchmark's. Adds overhead.",
    )
    parser.add_argument(
        "--capture-collector",
        action="store_true",
        help="Save continuous warmup/measurement resource samples; requires ovperf-collector.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=DEFAULT_OUTPUT_DIR / f"{identifier.rsplit('.', 1)[-1]}_result.json",
        help="Result JSON path. The renderer log is written beside it.",
    )
    parser.add_argument(
        "--scene",
        default=None,
        metavar="PATH_OR_URL",
        help="USD file or URL sublayered under the authored environment. Sensors are always authored on top.",
    )
    parser.add_argument(
        "--print-stage",
        action="store_true",
        help="Print the composed USDA and exit without creating a renderer.",
    )
    parser.add_argument(
        "--export-stage",
        nargs="?",
        const="",
        default=None,
        metavar="PATH",
        help="Write the composed USDA to PATH, or to <output-parent>/<name>_stage.usda when PATH is omitted, then "
        "carry on with the run. The written layer is openable in usdview.",
    )
    # Capture common options before adding sensor-specific ones.
    shared = frozenset(vars(parser.parse_args([])))
    if extend is not None:
        extend(parser)
    parsed = parser.parse_args(argv)
    participant = parsed.driver == "sensor-participant"
    if parsed.readback is None:
        parsed.readback = "cpu" if participant else "cuda"
    update_rate = None
    if participant:
        # The participant creates its renderer with default settings and publishes outputs in host memory.
        unsupported = [
            option
            for option, given in (
                ("--readback cuda", parsed.readback == "cuda"),
                ("--gpus", parsed.active_cuda_gpus is not None),
                ("--renderer-profiling", parsed.renderer_profiling),
            )
            if given
        ]
        if unsupported:
            parser.error(f"--driver sensor-participant does not support {', '.join(unsupported)}")
        from isaacsim.common.interfaces import RationalRate

        try:
            update_rate = RationalRate.from_hz(1.0 / parsed.delta_time)
        except ValueError as error:
            parser.error(f"--time-step {parsed.delta_time} has no exact update rate: {error}")

    # Check defaults too: argparse skips type conversion for non-string defaults.
    output = parsed.output.expanduser()
    if output.parent.is_symlink():
        parser.error(f"--output parent must not be a symbolic link: {output.parent}")

    name = identifier.rsplit(".", 1)[-1]
    export_stage = None
    if parsed.export_stage is not None:
        export_stage = Path(parsed.export_stage) if parsed.export_stage else output.parent / f"{name}_stage.usda"

    sensor_options = ", ".join(
        f"{key}=" + ("+".join(str(item) for item in value) if isinstance(value, (list, tuple)) else str(value))
        for key, value in sorted(vars(parsed).items())
        if key not in shared
    )

    parsed.output = output
    parsed.identifier = identifier
    parsed.name = name
    parsed.resolution = tuple(parsed.resolution)
    parsed.export_stage = export_stage
    parsed.sensor_options = sensor_options
    # The exact rate of one sensor participant update per --time-step.
    parsed.update_rate = update_rate
    return parsed


def render_vars_by_name(frame: Any) -> dict[str, Any]:
    """Map one frame's render variables by the name authored on each RenderVar prim."""
    return {str(path).rsplit("/", 1)[-1]: render_var for path, render_var in frame.render_vars.items()}


def is_host_device(device: Any) -> bool:
    """Report whether a mapping device puts the data in host memory."""
    import ovrtx

    return device == ovrtx.Device.CPU


def to_array(source: Any, device: Any, *, host: bool = False) -> Any:
    """View DLPack data as an array, optionally copying CUDA data to the host."""
    import ovrtx

    if device == ovrtx.Device.CUDA:
        import warp

        array = warp.from_dlpack(source)
        return array.numpy() if host else array
    import numpy

    return numpy.from_dlpack(source)


_OBSTACLE_RADII = (6.0, 11.0, 17.0, 24.0)


_OBSTACLES_PER_RING = 9


_OBSTACLE_MATERIALS = ("Concrete", "Steel", "Plastic")


def sensor_ring_poses(count: int, *, radius: float = 0.0, height: float = 1.5) -> tuple[np.ndarray, np.ndarray]:
    """Return batched translations and xyzw orientations for a horizontal sensor ring.

    Args:
        count: Number of sensors.
        radius: Ring radius in scene units.
        height: Height above the origin in scene units.

    Returns:
        Translation and quaternion arrays in sensor order.
    """
    import numpy as np
    from pxr import Gf

    translations, orientations = [], []
    for index in range(count):
        yaw = index * 360.0 / count
        radians = math.radians(yaw)
        translations.append((radius * math.cos(radians), radius * math.sin(radians), height))
        # Convert XYZ Euler angles (90, 0, -90 + yaw) to xyzw quaternions.
        rotation = Gf.Rotation(Gf.Vec3d.XAxis(), 90.0) * Gf.Rotation(Gf.Vec3d.ZAxis(), -90.0 + yaw)
        quaternion = rotation.GetQuat()
        orientations.append((*quaternion.GetImaginary(), quaternion.GetReal()))
    return np.asarray(translations), np.asarray(orientations)


def environment_usda() -> str:
    """Author the ground, lighting, and obstacles every benchmark renders against."""
    obstacles: list[str] = []
    index = 0
    for ring, radius in enumerate(_OBSTACLE_RADII):
        for step in range(_OBSTACLES_PER_RING):
            # Offset each ring so obstacles do not shadow each other along a single bearing.
            radians = math.radians(step * 360.0 / _OBSTACLES_PER_RING + ring * 18.0)
            width = 0.8 + 0.3 * (step % 3)
            tall = 1.2 + 0.6 * ((step + ring) % 4)
            material = _OBSTACLE_MATERIALS[index % len(_OBSTACLE_MATERIALS)]
            obstacles.append(f"""    def Cube "Obstacle_{index:02d}" (
        prepend apiSchemas = ["MaterialBindingAPI"]
    )
    {{
        double size = 1
        double3 xformOp:translate = {_vector((radius * math.cos(radians), radius * math.sin(radians), tall / 2.0))}
        double3 xformOp:scale = {_vector((width, width, tall))}
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
        rel material:binding = </World/Materials/{material}>
    }}""")
            index += 1
    materials = "\n\n".join(_nonvisual_material(name) for name in ("Asphalt", *_OBSTACLE_MATERIALS))
    obstacle_block = "\n\n".join(obstacles)
    return f"""    def Scope "Materials"
    {{
{materials}
    }}

    def DistantLight "SunLight"
    {{
        float inputs:angle = 1
        float inputs:intensity = 3000
        double3 xformOp:rotateXYZ = (55, 0, 20)
        uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
    }}

    def DomeLight "SkyLight"
    {{
        float inputs:intensity = 400
    }}

    def Cube "Ground" (
        prepend apiSchemas = ["MaterialBindingAPI"]
    )
    {{
        double size = 1
        double3 xformOp:translate = (0, 0, -0.5)
        double3 xformOp:scale = (80, 80, 1)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
        rel material:binding = </World/Materials/Asphalt>
    }}

{obstacle_block}
"""


def compose_stage(sensor_layer: str, *, scene: str | None = None) -> str:
    """Compose one benchmark stage from its sensors, its render products, and its environment."""
    from pxr import Sdf

    if scene is None:
        header = """#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "World"
{
"""
        world = header + environment_usda() + "}\n"
        layer = Sdf.Layer.CreateAnonymous()
        layer.ImportFromString(world)
    else:
        from isaacsim.context.usd import make_scene_root_layer

        # Stage metadata does not compose through sublayers, so the root carries the scene's own; the scene stays its
        # sublayer, so that its relative asset paths still resolve.
        layer = make_scene_root_layer(scene)
    # Copy only this benchmark's authored sensor rig.
    authored = Sdf.Layer.CreateAnonymous()
    authored.ImportFromString(sensor_layer)
    for path in ("/Sensors", "/Render"):
        Sdf.CopySpec(authored, path, layer, path)
    return layer.ExportToString()


def _nonvisual_material(name: str) -> str:
    """Author a material whose only purpose is to label a surface for the non-visual sensors."""
    base = name.lower()
    return f"""        def Material "{name}"
        {{
            token omni:simready:nonvisual:base = "{base}"
            token omni:simready:nonvisual:coating = "none"
            token[] omni:simready:nonvisual:attributes = ["none"]
            custom string inputs:nonvisual:base = "{base}"
            custom string inputs:nonvisual:coating = "none"
            custom string inputs:nonvisual:attributes = "none"
        }}"""


def _vector(values: tuple[float, ...]) -> str:
    """Format a numeric tuple as a USDA vector literal."""
    # Trigonometry on the sensor ring yields negative zeros, which format as an "-0" literal.
    return "(" + ", ".join(f"{value if value else 0.0:g}" for value in values) + ")"


FrameReader = Callable[[Any, Any | None], Mapping[str, float]]


# Reads the counters of the output frames that one sensor participant update published.
OutputReader = Callable[[Sequence[Any]], Mapping[str, float]]


_POPULATION_ORDINAL = 1

# Renderer startup and the first render compile shaders, which takes minutes against a cold cache.
PARTICIPANT_TIMEOUT_NS = 420_000_000_000


_DEFAULT_COUNTER_UNIT = "count"


def run_benchmark(
    arguments: argparse.Namespace,
    *,
    sensor_layer: str,
    product_paths: tuple[str, ...],
    read_frame: FrameReader,
    renderer_config: Mapping[str, Any] | None = None,
    payload_counter: str | None = None,
    counter_units: Mapping[str, str] | None = None,
    outputs: Sequence[tuple[str, str, Sequence[str] | None]] = (),
    read_outputs: OutputReader | None = None,
) -> int:
    """Measure a sensor rig over the requested number of frames and write the run's result.

    Args:
        arguments: Parsed command line.
        sensor_layer: Authored sensors, render products and physics scene as USDA.
        product_paths: RenderProducts in sensor order.
        read_frame: Counters of one directly rendered frame.
        renderer_config: Extra ``ovrtx.RendererConfig`` settings of direct runs.
        payload_counter: Counter whose measured total must be positive with CPU readback.
        counter_units: Units of counters other than plain counts.
        outputs: ``(RenderVar path, sourceName, fields)`` that the sensor participant driver reads.
        read_outputs: Counters of the frames that one sensor participant update published.

    Returns:
        Zero if the run is valid, otherwise one.
    """
    stage_text = compose_stage(sensor_layer, scene=arguments.scene)
    if arguments.export_stage is not None:
        arguments.export_stage.parent.mkdir(parents=True, exist_ok=True)
        arguments.export_stage.write_text(stage_text)
        print(f"Stage written to {arguments.export_stage}", flush=True)
    if arguments.print_stage:
        print(stage_text, end="")
        return 0

    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    if arguments.driver == "sensor-participant":
        workflow = _define_participant_benchmark(
            arguments,
            outputs=outputs,
            read_outputs=read_outputs,
            payload_counter=payload_counter,
            counter_units=counter_units,
            stage_text=stage_text,
        )
    else:
        workflow = _define_benchmark(
            arguments,
            product_paths=product_paths,
            read_frame=read_frame,
            renderer_config=renderer_config,
            payload_counter=payload_counter,
            counter_units=counter_units,
            stage_text=stage_text,
        )
    document = benchmark.run(
        workflow,
        output=arguments.output,
        capture_collector=arguments.capture_collector,
    )
    document["environment"]["cache_policy"] = "shared"
    arguments.output.write_text(
        json.dumps(document, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8"
    )
    return 0 if document["status"]["valid"] else 1


def record_renderer_settings(output: Path) -> None:
    """Write the authored RenderProduct controls to ``renderer-settings.json``.

    An existing audit file is overwritten. Runtime-global settings are not inspected.

    Args:
        output: Existing directory that receives the settings audit.

    Raises:
        OSError: If the settings audit cannot be written.

    Example:

        .. code-block:: python

            from pathlib import Path

            record_renderer_settings(Path("."))
            print(Path("renderer-settings.json").is_file())
            # True
    """
    audit = {
        "render_product_authored": {
            "omni:rtx:rt:ecoMode:enabled": False,
            "omni:rtx:quality": 100,
            "omni:rtx:waitForEvents": ["AllLoadingFinished", "OnlyOnFirstRequest"],
        },
        "cache_policy": "shared",
        "global_settings_policy": "renderer_defaults",
        "verification_scope": "authored_render_product_only",
    }
    (output / "renderer-settings.json").write_text(json.dumps(audit, indent=2) + "\n", encoding="utf-8")


def _define_benchmark(
    arguments: argparse.Namespace,
    *,
    product_paths: tuple[str, ...],
    read_frame: FrameReader,
    renderer_config: Mapping[str, Any] | None = None,
    payload_counter: str | None = None,
    counter_units: Mapping[str, str] | None = None,
    stage_text: str,
) -> type:
    """Declare the rig's measured workflow to the benchmarking library."""

    class SensorBenchmark:
        """Render one ovrtx sensor rig for one frame per measured sample."""

        def __init__(
            self,
            sensor_count: int = arguments.sensor_count,
            width: int = arguments.resolution[0],
            height: int = arguments.resolution[1],
            delta_time_s: float = arguments.delta_time,
            readback: str = arguments.readback,
            active_cuda_gpus: str | None = arguments.active_cuda_gpus,
            renderer_profiling: bool = arguments.renderer_profiling,
            cache_policy: str = "shared",
            scene: str | None = arguments.scene,
            sensor_options: str = arguments.sensor_options,
        ) -> None:
            self._delta_time_s = delta_time_s
            self._readback = readback
            self._active_cuda_gpus = active_cuda_gpus
            self._renderer_profiling = renderer_profiling
            self._products = set(product_paths)
            self._renderer: Any = None
            self._stage: Any = None
            self._device: Any = None
            self._steps = 0
            self._frames_produced = 0
            self._payload_recorded = False
            self._payload_total = 0.0

        def setup(self) -> None:
            """Create the renderer and populate it with the composed stage."""
            import ovrtx
            import ovstage

            # Register sensor schemas before populating the stage.
            ovrtx.register_schema_paths()
            self._device = {"cpu": ovrtx.Device.CPU, "cuda": ovrtx.Device.CUDA, "none": None}[self._readback]
            config = ovrtx.RendererConfig(
                log_file_path=str(arguments.output.parent / f"{arguments.name}_ovrtx.log"),
                active_cuda_gpus=self._active_cuda_gpus,
                enable_profiling=self._renderer_profiling or None,
                **(renderer_config or {}),
            )
            with benchmark.measure("renderer_create"):
                self._renderer = ovrtx.Renderer(config=config)
                self._stage = ovstage.Stage(f"benchmark.{arguments.name}")
                self._renderer.attach_ovstage(self._stage)
            record_renderer_settings(arguments.output.parent)

            with benchmark.measure("stage_population"):
                ovstage.population.open_usd_from_string(
                    self._stage,
                    stage_text,
                    ordinal=_POPULATION_ORDINAL,
                    domains=ovstage.PopulationDomain.RENDERING,
                )
                # Publish the populated stage before stepping the renderer.
                self._stage.advance_write_floor(ordinal=_POPULATION_ORDINAL).wait()

        def run(self) -> None:
            """Render one frame through every sensor and read back what it produced."""
            self._steps += 1
            # Exclude warmup output so validation cannot pass on scans produced only during warmup.
            measured = self._steps > arguments.warmup_frames
            with benchmark.measure("step"):
                stepped = self._renderer.step(
                    render_products=self._products,
                    delta_time=self._delta_time_s,
                    ordinal=_POPULATION_ORDINAL,
                )
            read = 0
            with benchmark.measure("readback"):
                for product in stepped.values():
                    for frame in product.frames:
                        read += 1
                        for label, value in read_frame(frame, self._device).items():
                            benchmark.record(label, value, (counter_units or {}).get(label, _DEFAULT_COUNTER_UNIT))
                            if measured and label == payload_counter:
                                self._payload_recorded = True
                                self._payload_total += value
            if measured:
                self._frames_produced += read
            benchmark.record("sensor_frames", float(read), _DEFAULT_COUNTER_UNIT)
            # Release the step result and its output buffers before renderer teardown.
            del stepped

        def validate(self) -> bool:
            """Report whether the measured frames carried sensor data.

            Returns:
                ``True`` when the measured frames carried sensor data.

            Raises:
                RuntimeError: The renderer produced no sensor frames, or every produced frame was empty.
            """
            if self._frames_produced == 0:
                raise RuntimeError(
                    f"The renderer produced no sensor frame in {arguments.frame_count} steps. A sensor that scans "
                    f"slower than the step rate needs more steps to complete one, so raise --num-frames or the "
                    f"sensor's own rate."
                )
            if payload_counter is not None and self._payload_recorded and self._payload_total == 0.0:
                raise RuntimeError(
                    f"The renderer produced {self._frames_produced} sensor frames but every one was empty "
                    f"({payload_counter} stayed at zero). The sensor configuration is not producing data, so "
                    f"the run would measure empty work. Check the sensor's rate against what its model supports."
                )
            return True

        def teardown(self) -> None:
            """Release the renderer and the stage."""
            # Destroy the renderer first so it can detach the stage.
            if self._renderer is not None:
                self._renderer.destroy()
                self._renderer = None
            if self._stage is not None:
                self._stage.destroy()
                self._stage = None

    return benchmark.workflow(
        arguments.identifier,
        component="full.rtx",
        resources=("cpu", "gpu"),
        metrics=("gpu", "process", "simulation"),
        warmup_frames=arguments.warmup_frames,
        measured_frames=arguments.frame_count,
        # Resolve simulated time from the run parameter, not its default.
        simulated_time="delta_time_s",
    )(SensorBenchmark)


def _define_participant_benchmark(
    arguments: argparse.Namespace,
    *,
    outputs: Sequence[tuple[str, str, Sequence[str] | None]],
    read_outputs: OutputReader,
    payload_counter: str | None = None,
    counter_units: Mapping[str, str] | None = None,
    stage_text: str,
) -> type:
    """Declare the workflow that renders the sensors through a sensor participant in a simulation."""

    class ParticipantSensorBenchmark:
        """Step a simulation in which a sensor participant renders every sensor.

        Each update is one ``simulation.step`` of ``delta_time_s``, after which the benchmark reads every output frame
        that the participant published to the stage.
        """

        def __init__(
            self,
            sensor_count: int = arguments.sensor_count,
            width: int = arguments.resolution[0],
            height: int = arguments.resolution[1],
            delta_time_s: float = arguments.delta_time,
            readback: str = arguments.readback,
            driver: str = arguments.driver,
            renderer: str = arguments.renderer,
            # This sensor never steps physics; the parameter matches the camera and lidar results.
            step_physics: bool = False,
            cache_policy: str = "shared",
            scene: str | None = arguments.scene,
            sensor_options: str = arguments.sensor_options,
        ) -> None:
            self._readback = readback
            self._renderer_name = renderer
            self._resources = ExitStack()
            self._context: Any = None
            self._simulation: Any = None
            self._clock: Any = None
            self._selections: list[Any] = []
            self._frame_ids: dict[str, int] = {}
            self._steps = 0
            self._frames_produced = 0
            self._invalid_frames = 0
            self._published_outputs: set[str] = set()
            self._payload_total = 0.0
            self._previous_start_ns: int | None = None
            self._intervals_ms: list[float] = []
            self._measurement_start: dict[str, float | int] = {}

        def setup(self) -> None:
            """Populate the stage, attach the sensor participant and complete the activation at time zero.

            Raises:
                StatusError: The renderer library cannot be loaded, or the simulation fails to start.
            """
            from isaacsim.context.local import make_local_context
            from isaacsim.context.usd import Backend, make_usd_context
            from isaacsim.rendering.full.rtx import RENDERER_ID, RtxConfig
            from isaacsim.sensors.outputs import SIMPLE_FIELD, OutputSelection
            from isaacsim.sensors.participant import make_participant
            from isaacsim.sensors.rendered import make_render_provider
            from isaacsim.simulation import FrameClock, make_simulation

            # The renderer library, imported above, registers its schemas before the stage exists.
            config = RtxConfig()
            rate = arguments.update_rate
            context = make_usd_context(Backend.OVSTAGE)
            self._resources.callback(context.close)
            with benchmark.measure("stage_population"):
                context.create_from_string(stage_text)
            # The benchmark reads the frames through a local context over the stage, as applications do.
            self._context = make_local_context(context.stage_id, Backend.OVSTAGE)
            self._resources.callback(self._context.close)
            with benchmark.measure("renderer_create"):
                sensors = make_participant(
                    context=context,
                    rate=rate,
                    name=f"{arguments.identifier}.sensors",
                    providers={RENDERER_ID: make_render_provider(config)},
                )
            self._simulation = self._resources.enter_context(
                make_simulation(
                    context.stage_id,
                    startup_timeout_ns=PARTICIPANT_TIMEOUT_NS,
                    activation_timeout_ns=PARTICIPANT_TIMEOUT_NS,
                )
            )
            self._simulation.create()
            self._simulation.attach_participant("sensors", sensors, position=2)
            # Without readback, read only each frame's validity and identity. `None` fields read a simple output.
            self._selections = [
                OutputSelection(path, list(fields or [SIMPLE_FIELD]) if self._readback == "cpu" else [])
                for path, _, fields in outputs
            ]
            self._clock = FrameClock(rate)
            # The activation at time zero renders nothing: no simulation time has elapsed.
            with benchmark.measure("simulation_start"):
                self._simulation.step(self._clock.next_interval_ns())
            record_renderer_settings(arguments.output.parent)

        def run(self) -> None:
            """Advance the simulation by one update and read the scans that it newly published."""
            from isaacsim.sensors.outputs import read_output_frames

            started_ns = time.perf_counter_ns()
            measured = self._steps >= arguments.warmup_frames
            if measured:
                if self._previous_start_ns is None:
                    self._measurement_start = {"simulation_time_ns": self._simulation.current_time}
                else:
                    interval_ms = round((started_ns - self._previous_start_ns) / 1_000_000.0, 6)
                    self._intervals_ms.append(interval_ms)
                    benchmark.record("update_start_interval_ms", interval_ms, "ms")
                self._previous_start_ns = started_ns
            with benchmark.measure("simulation_step"):
                self._simulation.step(self._clock.next_interval_ns())
            with benchmark.measure("readback"):
                published = []
                for frame in read_output_frames(self._context, self._selections).frames:
                    # A frame is new when its `frameId` changed, as it does when the radar completes a scan.
                    if frame.frame_id is None or frame.frame_id == self._frame_ids.get(frame.path):
                        continue
                    self._frame_ids[frame.path] = frame.frame_id
                    if frame.valid:
                        published.append(frame)
                        if measured:
                            self._published_outputs.add(frame.path)
                    elif measured:
                        self._invalid_frames += 1
                counters = read_outputs(published) if self._readback == "cpu" and published else {}
            for label, value in counters.items():
                benchmark.record(label, value, (counter_units or {}).get(label, _DEFAULT_COUNTER_UNIT))
                if measured and label == payload_counter:
                    self._payload_total += value
            produced = len(published)
            if measured:
                self._frames_produced += produced
            benchmark.record("sensor_frames", float(produced), _DEFAULT_COUNTER_UNIT)
            self._steps += 1

        def validate(self) -> bool:
            """Write the workload audit and validate update, frame and timing counts.

            Returns:
                Whether the updates, the measured simulation time, the start intervals and, with CPU readback, the
                payload are as expected.

            Raises:
                RuntimeError: An output published no valid frame during measurement.
            """
            measured_time_ns = self._simulation.current_time - self._measurement_start.get("simulation_time_ns", 0)
            rate = arguments.update_rate
            expected_time_ns = round(arguments.frame_count * 1e9 * rate.denominator / rate.numerator)
            silent = sorted({path for path, _, _ in outputs} - self._published_outputs)
            audit = {
                "reference": "synthetic_sensor_participant_v1",
                "workload": "synthetic",
                "driver": "sensor-participant",
                "renderer": self._renderer_name,
                "step_physics": False,
                "warmup_updates": arguments.warmup_frames,
                "measurement_start": self._measurement_start,
                "measured_updates": arguments.frame_count,
                "frames_every_update": False,
                "measured_sensor_frames": self._frames_produced,
                "measured_invalid_frames": self._invalid_frames,
                "measured_outputs_without_frames": silent,
                "measured_simulation_time_ns": measured_time_ns,
                "retained_start_intervals": len(self._intervals_ms),
                "update_start_intervals_ms": self._intervals_ms,
                "scene": arguments.scene,
                "physics_device": None,
                "readback": self._readback,
                "remaining_differences": [
                    "The sensor participant creates its renderer with default settings: GPU selection, renderer "
                    "profiling and the renderer log are not configured.",
                    "Each update includes the participant's copy of every output to the stage in host memory.",
                    "Renderer settings such as --motion-bvh apply only to direct runs.",
                ],
            }
            (arguments.output.parent / f"{arguments.name}_workload.json").write_text(json.dumps(audit, indent=2) + "\n")
            if silent:
                raise RuntimeError(
                    f"{len(silent)} of {len(outputs)} sensor outputs published no valid frame in "
                    f"{arguments.frame_count} updates: {', '.join(silent)}. A sensor that scans slower than the "
                    "update rate needs more updates to complete one, so raise --num-frames."
                )
            return (
                self._steps == arguments.warmup_frames + arguments.frame_count
                # Exact deadlines round to whole nanoseconds, one per update at most.
                and abs(measured_time_ns - expected_time_ns) <= arguments.frame_count
                and len(self._intervals_ms) == arguments.frame_count - 1
                and (self._readback != "cpu" or self._payload_total > 0)
            )

        def teardown(self) -> None:
            """Stop the simulation, then release the stage."""
            self._resources.close()

    return benchmark.workflow(
        arguments.identifier,
        component="sensors",
        resources=("cpu", "gpu"),
        metrics=("gpu", "process", "simulation"),
        warmup_frames=arguments.warmup_frames,
        measured_frames=arguments.frame_count,
        simulated_time="delta_time_s",
    )(ParticipantSensorBenchmark)


CHANNELS = ("Coordinates", "Counts", "Flags", "RCS", "RadialVelocityMs")


VALID_FLAG = 0x40


def _extend(parser: argparse.ArgumentParser) -> None:
    """Add the radar-specific options."""
    parser.add_argument(
        "--frame-rate",
        type=positive_float,
        default=10.0,
        help="Scan rate in Hz. The generic WPM DMAT model is specified at 10 Hz and degenerates above it.",
    )
    parser.add_argument(
        "--coords-type",
        choices=("CARTESIAN", "SPHERICAL"),
        default="CARTESIAN",
        help="Coordinate representation of the returned detections.",
    )
    parser.add_argument(
        "--frame-of-reference",
        choices=("SENSOR", "WORLD"),
        default="SENSOR",
        help="Frame the returned detections are expressed in.",
    )
    parser.add_argument(
        "--motion-bvh",
        choices=("auto", "enable", "disable"),
        default="auto",
        help="Motion BVH mode, which governs how the sensor pipeline handles moving geometry.",
    )


def _author(count: int, options: argparse.Namespace) -> tuple[str, tuple[str, ...]]:
    """Create the sensor batch and its output prims through the sensor API.

    Args:
        count: Number of sensors.
        options: Sensor configuration from the command line.

    Returns:
        Authored sensor layer and ordered product paths.
    """
    import numpy as np
    from isaacsim.client.prims.sensors.rendered import RadarSensor
    from isaacsim.common.interfaces import RationalRate
    from isaacsim.context.usd import Backend, make_usd_context

    context = make_usd_context(Backend.OPENUSD)
    context.create()
    try:
        paths = [f"/Sensors/Radar_{index:03d}" for index in range(count)]
        products = [f"/Render/RadarProduct_{index:03d}" for index in range(count)]
        sensors = RadarSensor.define(
            context,
            paths,
            product_paths=products,
            outputs=["PointCloud"],
            output_channels={"PointCloud": ["Coordinates", "Counts", "Flags", "RCS", "RadialVelocityMs"]},
            provider=RadarSensor.DEFAULT_PROVIDER if options.driver == "sensor-participant" else None,
        )
        frame_rate = Fraction(str(options.frame_rate))
        sensors.set_frame_rates(RationalRate(frame_rate.numerator, frame_rate.denominator))
        sensors.set_configuration("omni:sensor:WpmDmat:elementsCoordsType", options.coords_type)
        sensors.set_configuration("omni:sensor:WpmDmat:outputFrameOfReference", options.frame_of_reference)
        translations, orientations = sensor_ring_poses(count)
        sensors.set_local_poses(translations=translations, orientations=orientations)
        render_products = sensors.get_render_products()
        for name, type_name, value in [
            ("omni:rtx:waitForEvents", "token[]", [["AllLoadingFinished", "OnlyOnFirstRequest"]] * count),
            ("omni:rtx:quality", "int", np.array([100], dtype=np.int32)),
            ("omni:rtx:rt:ecoMode:enabled", "bool", np.array([False])),
        ]:
            render_products.create_attribute(name, type_name)
            render_products.set_attribute_values(name, value)
        return context.export_to_string(), tuple(render_products.paths)
    finally:
        context.close()


def _read_frame(frame: Any, device: Any | None) -> Mapping[str, float]:
    """Map one radar point cloud and report the detections it carries."""
    if device is None:
        return {}
    with render_vars_by_name(frame)["PointCloud"].map(device=device) as pointcloud:
        # Counts is a single int32 and bounds every per-detection channel, which are allocated for the worst case.
        delivered = int(to_array(pointcloud["Counts"], device, host=True)[0])
        coordinates = to_array(pointcloud["Coordinates"], device)
        radial_velocity = to_array(pointcloud["RadialVelocityMs"], device)
        rcs = to_array(pointcloud["RCS"], device)
        counters = {"detections": float(delivered), "coordinate_components": float(coordinates.shape[0] * delivered)}
        if is_host_device(device):
            flags = to_array(pointcloud["Flags"], device)[:delivered]
            counters["valid_detections"] = float((flags & VALID_FLAG).astype(bool).sum())
            if delivered > 0:
                counters["max_abs_radial_velocity_ms"] = float(abs(radial_velocity[:delivered]).max())
                counters["mean_rcs_dbsm"] = float(rcs[:delivered].mean())
        return counters


def _read_outputs(frames: Sequence[Any]) -> Mapping[str, float]:
    """Count the detections of the point clouds that one sensor participant update published."""
    detections = 0
    valid = 0
    rcs_total = 0.0
    max_velocity = 0.0
    for frame in frames:
        # Counts bounds every per-detection channel, which is published at the sensor's capacity.
        delivered = int(frame.field("Counts").numpy().reshape(-1)[0])
        detections += delivered
        valid += int((frame.field("Flags").numpy().reshape(-1)[:delivered] & VALID_FLAG).astype(bool).sum())
        if delivered:
            velocity = frame.field("RadialVelocityMs").numpy().reshape(-1)[:delivered]
            max_velocity = max(max_velocity, float(abs(velocity).max()))
            rcs_total += float(frame.field("RCS").numpy().reshape(-1)[:delivered].sum())
    counters = {
        "detections": float(detections),
        "coordinate_components": float(3 * detections),
        "valid_detections": float(valid),
    }
    if detections > 0:
        counters["max_abs_radial_velocity_ms"] = max_velocity
        counters["mean_rcs_dbsm"] = rcs_total / detections
    return counters


def main() -> int:
    """Run the radar benchmark."""
    arguments = parse_arguments("benchmarks.sensors.radar", __doc__ or "", extend=_extend)
    sensor_layer, paths = _author(arguments.sensor_count, arguments)
    return run_benchmark(
        arguments,
        sensor_layer=sensor_layer,
        product_paths=paths,
        read_frame=_read_frame,
        renderer_config={"motion_bvh": arguments.motion_bvh},
        payload_counter="detections",
        counter_units={"max_abs_radial_velocity_ms": "m/s", "mean_rcs_dbsm": "dBsm"},
        # The sensor API names each RenderVar after its source, below its product.
        outputs=[
            (f"{path}/PointCloud", "PointCloud", ("Counts", "Coordinates", "RadialVelocityMs", "RCS", "Flags"))
            for path in paths
        ],
        read_outputs=_read_outputs,
    )


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130) from None
