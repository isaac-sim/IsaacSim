# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Count the frames that read the complete stage while physics or a Python execution writes it.

A simulation stage records at each seal which kinds of writes its renderers' change-range reads may miss. A frame
whose window the record certifies reads only its changes, so a participant that keeps writing the values it wrote
before costs no complete read after the run starts, while one that reports changing the stage's structure costs one
every frame.
"""

import re
from collections.abc import Callable, Iterator
from contextlib import closing

import numpy as np
import pytest
from isaacsim import simulation as orchestration
from isaacsim.common.frames import decode_frame_metadata, frame_attribute
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.rendering import manager, registration
from isaacsim_test import SIMULATION_STAGE_HEADER

gl = pytest.importorskip("isaacsim.rendering.lite.gl")

STEP_NS = 16_666_667
FRAMES = 24
# Frames before the run counts as started: the first frame reads the stage, and so may the first frame after the first
# physics publication, which may give poses their first values.
WARMUP_FRAMES = 4

# Falling bodies over a ground slab, a cube that a Python execution moves, and a light, seen from above by the
# renderer's product and by a reference product. Only /BodyA shows in the right half of the image.
SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "PhysicsScene" {}
def Cube "Ground" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
 double size = 1
 double3 xformOp:translate = (0, 0, -0.1)
 double3 xformOp:scale = (30, 30, 0.2)
 uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
}
def Cube "BodyA" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]) {
 double size = 0.5
 float physics:mass = 1
 double3 xformOp:translate = (1.5, 0.5, 3)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Cube "BodyB" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]) {
 double size = 0.5
 float physics:mass = 1
 double3 xformOp:translate = (-2, 1, 4)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Cube "Mover" {
 double size = 1
 double3 xformOp:translate = (-3, -3, 1)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def DistantLight "Sun" {
 float inputs:intensity = 3000
 float3 xformOp:rotateXYZ = (35, 25, 0)
 uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
}
def Camera "Camera" {
 double3 xformOp:translate = (0, 0, 14)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderVar "Color" {
 string sourceName = "LdrColor"
}
def RenderVar "Depth" {
 string sourceName = "DistanceToImagePlaneSD"
}
def RenderProduct "Product" {
 rel camera = </Camera>
 rel orderedVars = [</Color>, </Depth>]
 int2 resolution = (128, 96)
}
def RenderVar "ReferenceColor" {
 string sourceName = "LdrColor"
}
def RenderVar "ReferenceDepth" {
 string sourceName = "DistanceToImagePlaneSD"
}
def RenderProduct "Reference" {
 rel camera = </Camera>
 rel orderedVars = [</ReferenceColor>, </ReferenceDepth>]
 int2 resolution = (128, 96)
}
"""


def _render_frames(
    participants: list[object],
    monkeypatch: pytest.MonkeyPatch,
    capfd: pytest.CaptureFixture[str],
    on_frame: Callable[[UsdContext], None] | None = None,
) -> tuple[list[int], str]:
    """Render :data:`FRAMES` frames of :data:`SCENE` after ``participants`` and compare the last with a fresh renderer.

    Args:
        participants: Participants that write the stage, in order, before the renderer in each frame.
        monkeypatch: Enables the provider core's scene-update diagnostics.
        capfd: Captures the diagnostics.
        on_frame: Called with the stage after each frame, while the simulation runs.

    Returns:
        The input ordinal of each published frame, in order, and the diagnostics.
    """
    monkeypatch.setenv("OVR_PROFILE_NATIVE_PHASES", "1")
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        config = manager.RendererConfig()
        config.render_products = ["/Product"]
        config.provider_config = gl.GlConfig()
        inputs: list[int] = []
        capfd.readouterr()
        with orchestration.make_simulation(
            stage.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        ) as simulation:
            simulation.create()
            for position, participant in enumerate(participants, start=1):
                simulation.attach_participant(f"writer_{position}", participant, position=position)
            simulation.attach_participant("renderer", manager.make_renderer(config), position=len(participants) + 1)
            for _ in range(FRAMES):
                simulation.step(STEP_NS)
                metadata = decode_frame_metadata(stage.read("/Color", frame_attribute("/Product"))[0].numpy())
                inputs.append(metadata.input_ordinal)
                if on_frame is not None:
                    on_frame(stage)
            frames = {var: stage.read(var, frame_attribute("/Product")) for var in ("/Color", "/Depth")}
            frames = {var: (values[0].numpy().copy(), values[1].numpy()[0].copy()) for var, values in frames.items()}
            simulation.stop()
        diagnostics = capfd.readouterr().err
        _assert_matches_a_fresh_renderer(stage, frames)
    finally:
        stage.close()
    return inputs, diagnostics


def _assert_matches_a_fresh_renderer(stage: UsdContext, frames: dict[str, tuple[np.ndarray, np.ndarray]]) -> None:
    """Check that the renderer's last frames match those a fresh renderer renders of the same stage.

    A library attaches one renderer to a stage at a time, so the reference renders after the simulation closed. Naming
    the library through the generic configuration gives it a renderer of its own rather than the closed one.

    Args:
        stage: Stage the renderer rendered.
        frames: The renderer's last frames of /Color and /Depth, as (metadata, values).
    """
    config = manager.RendererConfig()
    config.render_products = ["/Reference"]
    config.provider_config = registration.ProviderConfig(gl.GlConfig().library)
    with manager.StageRenderer(stage.stage_id, config) as reference:
        reference.render()
        for var, reference_var, tolerance in (("/Color", "/ReferenceColor", 1.0), ("/Depth", "/ReferenceDepth", 1e-3)):
            metadata, values = frames[var]
            reference_values = stage.read(reference_var, frame_attribute("/Reference"))
            # Nothing writes the scene after the last step, so the reference renders what the last frame rendered.
            assert (
                decode_frame_metadata(reference_values[0]).input_ordinal
                >= decode_frame_metadata(metadata).output_ordinal
            )
            np.testing.assert_allclose(
                values.astype(np.float64), reference_values[1].numpy()[0].astype(np.float64), atol=tolerance
            )


def _physics_config(engine: str) -> PhysicsConfig:
    """Return the configuration of a physics participant, or skip the test when the engine is not installed.

    Args:
        engine: ``"physx"`` or ``"newton"``.

    Returns:
        The configuration.
    """
    config = PhysicsConfig()
    config.engine = engine
    if engine == "newton":
        newton = pytest.importorskip("isaacsim.physics_engines.newton")
        config.engine_config = newton.NewtonConfig(device="cpu", use_cuda_graph=False)
    else:
        pytest.importorskip("isaacsim.physics_engines.physx")
    return config


def _complete_reads(inputs: list[int], diagnostics: str) -> tuple[int, int]:
    """Count the complete stage reads of the frames before and after :data:`WARMUP_FRAMES`.

    Args:
        inputs: Input ordinal of each published frame.
        diagnostics: The provider core's scene-update diagnostics.

    Returns:
        The complete reads at or below the input ordinal of the last warmup frame, and those after it.
    """
    # Every complete read, also one whose snapshot diff renders as a delta.
    ordinals = [int(ordinal) for ordinal in re.findall(r"^OVRSCENEACQUIRE ordinal=(\d+)$", diagnostics, re.MULTILINE)]
    assert ordinals, diagnostics[-2000:]
    warm = inputs[WARMUP_FRAMES - 1]
    return sum(ordinal <= warm for ordinal in ordinals), sum(ordinal > warm for ordinal in ordinals)


@pytest.mark.parametrize("engine", ["physx", "newton"])
def test_physics_frames_read_the_complete_stage_at_most_once_after_the_first(
    engine: str, monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str]
) -> None:
    """Render falling bodies from their changes once physics publishes, with at most one complete read at its start.

    The first publication may give the bodies' poses their first values, which costs one complete read. Each later
    publication continues the run's transform journal, so OVPhysX frames take it without proving their window.

    Args:
        engine: Physics engine.
        monkeypatch: Enables the provider core's scene-update diagnostics.
        capfd: Captures the diagnostics.
    """
    with closing(make_physics(_physics_config(engine))) as physics:
        inputs, diagnostics = _render_frames([physics], monkeypatch, capfd)
    warmup, later = _complete_reads(inputs, diagnostics)
    assert warmup <= 2 and later == 0, (warmup, later, inputs)
    if engine == "physx":
        # The frames after the start take the journal with no residual proof: the record certifies their poses.
        journal = re.findall(r"^OVRJOURNAL ordinal=(\d+) entries=\S+ .* proof_ms=(\S+) ", diagnostics, re.MULTILINE)
        unproven = {int(ordinal) for ordinal, proof in journal if proof == "0.000"}
        assert set(inputs[WARMUP_FRAMES:]) <= unproven, (inputs, journal)


def test_physics_frames_take_the_journal_unproven_while_a_reader_subscribes_to_velocities(
    monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str]
) -> None:
    """Take the transform journal without proving its window while OVPhysX also publishes the bodies' velocities.

    A read of the bodies' velocities from a context outside the simulation during a free run makes each later physics
    output publish them into the stage. Those rows are no scene input, so they change no watermark and the frames after
    the start still take the journal unproven.

    Args:
        monkeypatch: Enables the provider core's scene-update diagnostics.
        capfd: Captures the diagnostics.
    """
    import time

    from isaacsim.context.local import make_local_context

    monkeypatch.setenv("OVR_PROFILE_NATIVE_PHASES", "1")
    bodies = ["/BodyA", "/BodyB"]
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        config = manager.RendererConfig()
        config.render_products = ["/Product"]
        config.provider_config = gl.GlConfig()
        with (
            closing(make_physics(_physics_config("physx"))) as physics,
            orchestration.make_simulation(
                stage.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
            ) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as reader,
        ):
            simulation.create()
            simulation.attach_participant("physics", physics, position=1)
            simulation.attach_participant("renderer", manager.make_renderer(config), position=2)
            simulation.play()
            deadline = time.monotonic() + 60
            while simulation.current_time < 2 * STEP_NS and time.monotonic() < deadline:
                time.sleep(0.01)
            # During the free run the engine serves this read, which subscribes the bodies' velocities.
            reader.read(bodies, "physics:velocity")
            simulation.pause()
            assert simulation.wait_until_paused(timeout_ns=60_000_000_000)
            simulation.step(STEP_NS)
            published = stage.read(bodies, "physics:velocity").numpy().copy()
            capfd.readouterr()
            inputs: list[int] = []
            for _ in range(FRAMES):
                simulation.step(STEP_NS)
                metadata = decode_frame_metadata(stage.read("/Color", frame_attribute("/Product"))[0].numpy())
                inputs.append(metadata.input_ordinal)
            # The bodies fall throughout, so stored velocities that changed are physics' publications.
            later = stage.read(bodies, "physics:velocity").numpy()
            simulation.stop()
        diagnostics = capfd.readouterr().err
    finally:
        stage.close()
    assert not np.allclose(published, later), (published, later)
    journal = re.findall(r"^OVRJOURNAL ordinal=(\d+) entries=\S+ .* proof_ms=(\S+) ", diagnostics, re.MULTILINE)
    unproven = {int(ordinal) for ordinal, proof in journal if proof == "0.000"}
    assert set(inputs[WARMUP_FRAMES:]) <= unproven, (inputs, journal)


@pytest.mark.parametrize("engine", ["physx", "newton"])
def test_frames_after_a_view_removes_a_body_match_a_fresh_renderer(
    engine: str, monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str]
) -> None:
    """Render a body that a participant removes while physics keeps publishing its pose, as a fresh renderer does.

    The engine still simulates the body, so its next publications write the removed prim's pose again. The first frame
    whose input holds the removal reads the complete stage and no longer shows the body, and neither do the frames
    after it.

    Args:
        engine: Physics engine.
        monkeypatch: Enables the provider core's scene-update diagnostics.
        capfd: Captures the diagnostics.
    """
    from isaacsim.common.interfaces import ISimulationView
    from isaacsim.simulation import PythonParticipant

    def remove_a_body(view: ISimulationView) -> Iterator[None]:
        for _ in range(FRAMES // 2):
            yield
        view.remove_prim("/BodyA")
        while True:
            yield

    # Whether each frame shows a prim above the ground in the right half of the image, where only /BodyA shows.
    shows_body: list[bool] = []
    structure: list[int] = []

    def observe(stage: UsdContext) -> None:
        depth = stage.read("/Depth", frame_attribute("/Product"))[1].numpy()[0]
        # The camera is 14 units above the ground's top.
        shows_body.append(bool((depth[:, depth.shape[1] // 2 :] < 13.9).any()))
        record = stage.read("/_IsaacSimStageInputs", "_isaacsim:stageInputWatermarks").numpy().reshape(-1)
        structure.append(int(record[4]))

    with closing(make_physics(_physics_config(engine))) as physics:
        inputs, diagnostics = _render_frames([PythonParticipant(remove_a_body), physics], monkeypatch, capfd, observe)
    # The record's structure watermark is the removal's ordinal once the removal is sealed.
    removal = structure[-1]
    assert removal > inputs[WARMUP_FRAMES - 1], (structure, inputs)
    first = next(index for index, ordinal in enumerate(inputs) if ordinal >= removal)
    assert shows_body[first - 1] and not any(shows_body[first:]), (first, shows_body)
    acquired = {int(ordinal) for ordinal in re.findall(r"^OVRSCENEACQUIRE ordinal=(\d+)$", diagnostics, re.MULTILINE)}
    assert inputs[first] in acquired, (inputs[first], sorted(acquired))


@pytest.fixture
def python_engine() -> Iterator[Callable[[type], str]]:
    """Register Python executions as physics engines for the test.

    Yields:
        Function that registers an execution type and returns the engine name to configure.
    """
    from isaacsim.physics.registration import SimulationBackend, register_simulation, unregister_simulation
    from isaacsim.usd import ovstage as usd_ovstage

    registered: list[tuple[int, str]] = []

    def register(execution: type) -> str:
        import ovstage

        name = f"complete-reads-test-{len(registered)}"
        backend = SimulationBackend()
        backend.execution_factory = execution
        simulation_id = register_simulation(backend, name)
        try:
            # A simulation starts an engine on a stage imported from USD only once it registered a population.
            usd_ovstage.register_population(name, ovstage.population.Desc())
        except BaseException:
            unregister_simulation(simulation_id)
            raise
        registered.append((simulation_id, name))
        return name

    try:
        yield register
    finally:
        for simulation_id, name in registered:
            usd_ovstage.unregister_population(name)
            unregister_simulation(simulation_id)


class MoverExecution:
    """Python physics execution that moves /Mover a little further at each output, writing its local transform.

    It publishes from the stage's native writes, as an engine does, and reports nothing about them.
    """

    def __init__(self) -> None:
        self._stage = None
        self._paths = None
        self._path_list = None
        self._query = None
        self._attribute = None
        self._frame = 0

    def initialize(self, stage_pointer: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
        """Borrow the stage and prepare the write of /Mover.

        Args:
            stage_pointer: Native stage the host lends.
            stage_id: Stage identifier.
            input_ordinal: Sealed input version.
            output_ordinal: Reserved output version.
        """
        import ovstage
        from isaacsim.usd.ovstage import borrow_stage

        self._stage = borrow_stage(stage_pointer)
        self._paths = ovstage.PathDictionary(self._stage)
        self._path_list = self._paths.create_path_list_from_strings(["/Mover"])
        self._query = self._stage.query_from_path_list(self._path_list)
        self._attribute = self._paths.intern_token("omni:xform")

    def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int) -> bool:
        """Write /Mover's next local transform at the output version.

        Args:
            time: Simulation time.
            elapsed: Time since the previous activation.
            input_ordinal: Sealed input version.
            output_ordinal: Reserved output version.

        Returns:
            Whether the activation wrote an output.
        """
        import ovstage

        if elapsed <= 0:
            return False
        self._frame += 1
        transform = np.eye(4)
        transform[3, :3] = (-3.0 + 0.1 * self._frame, -3.0, 1.0)
        self._stage.write_attribute(
            self._query,
            self._attribute,
            output_ordinal,
            transform.reshape(1, 16),
            is_array=False,
            semantic=ovstage.AttributeSemantic.MATRIX,
        ).wait()
        return True

    def close(self) -> None:
        """Release the write's query before its path list, then the borrowed stage."""
        if self._query is not None:
            self._stage.release_query(self._query).wait()
            self._paths.destroy_path_list(self._path_list)
        if self._stage is not None:
            self._stage.destroy()


class StructureReportingExecution(MoverExecution):
    """Moves /Mover as :class:`MoverExecution` does, but reports that each output may change the stage's structure."""

    def last_output_writes(self) -> str:
        """Report what the latest output may have written.

        Returns:
            ``"structure"``: prims or pairs may have appeared or left.
        """
        return "structure"


def test_physics_frames_never_take_the_journal_alone_while_another_engine_writes(
    python_engine: Callable[[type], str], monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str]
) -> None:
    """Render a cube that a Python execution moves beside OVPhysX bodies as a fresh renderer does.

    The execution writes values natively before the journal's producer in each frame, and the renderer renders after
    both at their rate. Each frame after the start offers the renderer the journal, and none may take it without
    proving its window, which holds the execution's write. Whether such a frame then reads only its changes or the
    complete stage is not part of the guarantee.

    Args:
        python_engine: Registers the execution as a physics engine.
        monkeypatch: Enables the provider core's scene-update diagnostics.
        capfd: Captures the diagnostics.
    """
    mover = PhysicsConfig()
    mover.engine = python_engine(MoverExecution)
    mover.rate = RationalRate(60)
    with closing(make_physics(_physics_config("physx"))) as physics, closing(make_physics(mover)) as moving:
        inputs, diagnostics = _render_frames([moving, physics], monkeypatch, capfd)
    journal = dict(re.findall(r"^OVRJOURNAL ordinal=(\d+) (.*)$", diagnostics, re.MULTILINE))
    assert {str(ordinal) for ordinal in inputs[WARMUP_FRAMES:]} <= journal.keys(), (inputs, journal)
    unproven = {ordinal: line for ordinal, line in journal.items() if " proof_ms=0.000 " in line}
    assert not unproven, unproven


@pytest.mark.parametrize("execution", [MoverExecution, StructureReportingExecution], ids=["unreported", "structure"])
def test_a_python_execution_reports_whether_its_frames_read_the_complete_stage(
    execution: type,
    python_engine: Callable[[type], str],
    monkeypatch: pytest.MonkeyPatch,
    capfd: pytest.CaptureFixture[str],
) -> None:
    """Read only a Python execution's changes, unless it reports that its outputs may change the stage's structure.

    An execution without ``last_output_writes`` writes the values it wrote before, as an engine does once it started,
    so its frames read only their changes. One that reports structure for every output makes every frame read the
    complete stage.

    Args:
        execution: Execution type.
        python_engine: Registers the execution as a physics engine.
        monkeypatch: Enables the provider core's scene-update diagnostics.
        capfd: Captures the diagnostics.
    """
    config = PhysicsConfig()
    config.engine = python_engine(execution)
    config.rate = RationalRate(60)
    with closing(make_physics(config)) as physics:
        inputs, diagnostics = _render_frames([physics], monkeypatch, capfd)
    warmup, later = _complete_reads(inputs, diagnostics)
    published = len(set(inputs[WARMUP_FRAMES:]))
    assert published >= FRAMES - WARMUP_FRAMES - 2, inputs
    if execution is MoverExecution:
        assert warmup <= 2 and later == 0, (warmup, later, inputs)
    else:
        # Each frame holds an output that may have changed the structure, so each reads the complete stage.
        assert later >= published, (warmup, later, inputs)
