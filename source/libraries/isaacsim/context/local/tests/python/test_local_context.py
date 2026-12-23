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

"""Test the local context."""

import json
import subprocess
import sys
import tempfile
import threading
import time
from collections.abc import Iterator
from contextlib import ExitStack
from pathlib import Path

import isaacsim.physics.registration as registration
import isaacsim_test
import numpy as np
import pytest
from isaacsim.common.interfaces import IContext, IPrim, IStage, Query
from isaacsim.context.local import (
    LocalContext,
    StatusCode,
    StatusError,
    make_local_context,
    run_command_statistics,
)
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.physics.manager import EntityView, PhysicsManager
from isaacsim.physics_engines import physx
from isaacsim_test import SIMULATION_STAGE_HEADER, simulation_stage_header

_USDA = SIMULATION_STAGE_HEADER + """def Xform "World"
{
    def Cube "Cube"
    {
    }
}
"""


def test_context_is_a_stage() -> None:
    """Verify the context derives from the stage interface and the factory constructs it."""
    assert isinstance(make_local_context(), LocalContext)
    assert issubclass(LocalContext, IStage)
    assert issubclass(LocalContext, IContext)
    assert issubclass(LocalContext, IPrim)


def test_finalize_requires_a_stage() -> None:
    """Verify finalizing without a stage fails and leaves the context in authoring."""
    context = LocalContext()
    assert context.stage_id == -1
    assert context.stage_pointer == 0
    with pytest.raises(StatusError) as error:
        context.finalize()
    assert error.value.code == StatusCode.PRECONDITION_FAILED
    with pytest.raises(StatusError) as error:
        context.close()
    assert error.value.code == StatusCode.PRECONDITION_FAILED


def test_author_finalize_and_close() -> None:
    """Verify authored content moves to the simulation stage, and closing returns to authoring."""
    context = LocalContext()
    context.create_from_string(_USDA)
    assert not context.is_simulating
    authoring_pointer = context.stage_pointer
    assert context.stage_id != -1
    assert context.read(["/World", "/World/Cube"], "usd-prim-type") == ["Xform", "Cube"]
    assert "Cube" in context.export_to_string()

    context.finalize()
    assert context.is_simulating
    context.finalize()
    assert context.stage_id != -1
    assert context.stage_pointer not in (0, authoring_pointer)
    assert context.read(["/World", "/World/Cube"], "usd-prim-type") == ["Xform", "Cube"]
    assert "/World" in context.read("/", "usd-children")[0]

    for operation in (context.save, context.export_to_string):
        with pytest.raises(StatusError) as error:
            operation()
        assert error.value.code == StatusCode.NOT_SUPPORTED

    context.close()
    assert not context.is_simulating
    assert context.stage_id == -1
    context.create()
    with pytest.raises(StatusError) as error:
        context.create()
    assert error.value.code == StatusCode.PRECONDITION_FAILED


def test_borrowed_ovstage_stage_starts_simulating_and_stays_open() -> None:
    """Verify a borrowed OVStage stage is shared with its owner and only detached on close."""
    owner = make_usd_context(Backend.OVSTAGE)
    owner.create_from_string(_USDA)
    context = make_local_context(owner.stage_id, Backend.OVSTAGE)
    assert context.is_simulating
    assert (context.stage_id, context.stage_pointer) == (owner.stage_id, owner.stage_pointer)
    context.define_prim("/World/Sphere", "Sphere")
    assert owner.read(["/World/Cube", "/World/Sphere"], "usd-prim-type") == ["Cube", "Sphere"]

    context.close()
    assert not context.is_simulating
    assert context.stage_id == -1
    assert owner.read("/World/Cube", "usd-prim-type") == ["Cube"]
    del context
    make_local_context(owner.stage_id, Backend.OVSTAGE)  # released at once
    assert owner.read("/World/Cube", "usd-prim-type") == ["Cube"]


def test_borrowed_openusd_stage_finalizes_into_an_owned_stage() -> None:
    """Verify a borrowed OpenUSD stage is authored in place and left open after finalize."""
    owner = make_usd_context(Backend.OPENUSD)
    owner.create_from_string(_USDA)
    context = make_local_context(owner.stage_id, Backend.OPENUSD)
    assert not context.is_simulating
    assert context.stage_pointer == owner.stage_pointer
    context.define_prim("/World/Sphere", "Sphere")
    context.finalize()
    assert context.is_simulating
    assert context.stage_pointer != owner.stage_pointer
    assert context.read(["/World/Cube", "/World/Sphere"], "usd-prim-type") == ["Cube", "Sphere"]
    assert owner.read("/World/Sphere", "usd-prim-type") == ["Sphere"]
    context.close()
    assert (context.is_simulating, context.stage_id) == (False, -1)

    # Closing or releasing during authoring only detaches the borrowed stage.
    authoring = make_local_context(owner.stage_id, Backend.OPENUSD)
    authoring.close()
    assert authoring.stage_id == -1
    make_local_context(owner.stage_id, Backend.OPENUSD)  # released at once
    assert owner.read("/World/Sphere", "usd-prim-type") == ["Sphere"]


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
def test_borrowing_needs_an_open_stage(backend: Backend) -> None:
    """Verify borrowing an unknown or closed stage of the backend fails with NOT_FOUND.

    Args:
        backend: USD runtime of the borrowed stage.
    """
    owner = make_usd_context(backend)
    owner.create()
    closed = owner.stage_id
    owner.close()
    for stage_id in (-1, closed):
        with pytest.raises(StatusError) as error:
            make_local_context(stage_id, backend)
        assert error.value.code == StatusCode.NOT_FOUND


def test_create_and_save_files(tmp_path: Path) -> None:
    """Verify the authoring stage is created from and saved to USD files.

    Args:
        tmp_path: Temporary directory for the USD files.
    """
    source = tmp_path / "source.usda"
    source.write_text(_USDA)
    destination = tmp_path / "destination.usda"

    context = LocalContext()
    context.create(str(source))
    assert context.read(["/World/Cube"], "usd-prim-type") == ["Cube"]
    context.save(str(destination))
    context.save()
    assert 'def Cube "Cube"' in destination.read_text()


def test_inherited_stage_operations_in_both_phases() -> None:
    """Verify the context exposes the inherited stage operations, before and after finalize."""
    context = LocalContext()
    context.create()
    try:
        context.define_prim("/World/Body", "Cube")
        context.define_prim(["/World/Moved", "/World/Removed"], "Xform")
        context.move_prim("/World/Moved", "/World/Target")
        context.remove_prim("/World/Removed")
        context.create_prim_attribute("/World/Body", "custom:value", "float")
        assert context.apply_api("/World/Body", "PhysicsRigidBodyAPI") == [True]
        assert context.has_api("/World/Body", "PhysicsRigidBodyAPI") == [True]
        assert context.is_a("/World/Body", "Gprim") == [True]
        context.set_parameter("stage", "time-codes-per-second", 30.0)
        assert context.get_parameter("stage", "time-codes-per-second") == pytest.approx(30.0)
        assert context.get_variant_sets("/World/Body") == [{}]
        assert context.get_prim_attribute_connections("/World/Body", "custom:value") == [[]]
        context.remove_prim_attribute("/World/Body", "custom:value")

        context.finalize()
        assert context.read(["/World/Body", "/World/Target"], "usd-prim-type") == ["Cube", "Xform"]
        assert context.is_a("/World/Body", "Gprim") == [True]
        context.define_prim("/World/Simulated", "Xform")
        assert context.read("/World/Simulated", "usd-prim-type") == ["Xform"]
        with pytest.raises(StatusError) as error:
            context.remove_prim("/World/Missing")
        assert error.value.code == StatusCode.NOT_FOUND
    finally:
        context.close()


@pytest.mark.parametrize(
    "metadata",
    ['upAxis = "Y"', "metersPerUnit = 0.01", "kilogramsPerUnit = 0.001", None],
    ids=["y-up", "centimeters", "grams", "unauthored"],
)
def test_finalize_refuses_a_stage_outside_the_convention_and_stays_authoring(metadata: str | None) -> None:
    """Verify finalize refuses a stage that is not Z-up in meters and kilograms, and the context keeps authoring.

    Args:
        metadata: The one root layer field that departs from the convention, or None for a stage without metadata.
    """
    fields = {"upAxis": '"Z"', "metersPerUnit": "1", "kilogramsPerUnit": "1"}
    if metadata is not None:
        name, value = metadata.split(" = ")
        fields[name] = value
    header = "" if metadata is None else "(" + "; ".join(f"{name} = {value}" for name, value in fields.items()) + ")"
    context = LocalContext()
    context.create_from_string(f'#usda 1.0\n{header}\ndef Xform "World"\n{{\n}}\n')
    try:
        authoring_stage = context.stage_id
        with pytest.raises(StatusError) as raised:
            context.finalize()
        assert raised.value.code == StatusCode.INVALID_ARGUMENT
        assert str(raised.value).startswith("Cannot finalize the authored stage. The stage is not a simulation stage")
        assert not context.is_simulating
        assert context.stage_id == authoring_stage
        context.define_prim("/World/Authored", "Xform")

        # Correcting the metadata through the stage parameters lets the stage finalize.
        context.set_parameter("stage", "up-axis", "Z")
        context.set_parameter("stage", "meters-per-unit", 1.0)
        context.set_parameter("stage", "kilograms-per-unit", 1.0)
        context.finalize()
        assert context.is_simulating
        assert context.read("/World/Authored", "usd-prim-type") == ["Xform"]
    finally:
        context.close()


def test_finalize_reads_the_stage_metadata_of_a_layer_stack_as_usd_does(tmp_path: Path) -> None:
    """Verify finalize and OVStage create give a stage with sublayers one verdict, from the stage's own metadata.

    USD reads stage metadata from the root and session layers only, although finalize merges the sublayers into one
    layer, so a sublayer's metadata neither fixes nor breaks the stage.

    Args:
        tmp_path: Temporary directory for the sublayers.
    """
    z_up = tmp_path / "zup.usda"
    z_up.write_text(SIMULATION_STAGE_HEADER + 'def Xform "A" {}\n')
    y_up = tmp_path / "yup.usda"
    y_up.write_text('#usda 1.0\n(upAxis = "Y"; metersPerUnit = 0.01; kilogramsPerUnit = 2)\ndef Xform "B" {}\n')
    only_sublayer = f"#usda 1.0\n(subLayers = [@{z_up.as_posix()}@])\n"
    root_over_sublayer = f'#usda 1.0\n(upAxis = "Z"; metersPerUnit = 1; subLayers = [@{y_up.as_posix()}@])\n'

    refused = make_usd_context(Backend.OVSTAGE)
    with pytest.raises(StatusError) as created:
        refused.create_from_string(only_sublayer)
    context = LocalContext()
    context.create_from_string(only_sublayer)
    try:
        with pytest.raises(StatusError) as finalized:
            context.finalize()
        for raised in (created, finalized):
            assert raised.value.code == StatusCode.INVALID_ARGUMENT
            assert 'it has upAxis = "Y", metersPerUnit = 0.01, kilogramsPerUnit = 1' in str(raised.value)
        assert not context.is_simulating
    finally:
        context.close()

    accepted = make_usd_context(Backend.OVSTAGE)
    accepted.create_from_string(root_over_sublayer)
    accepted.close()
    context = LocalContext()
    context.create_from_string(root_over_sublayer)
    try:
        context.finalize()
        assert context.read("/", "usd-metadata:upAxis") == ["Z"]
        # The sublayer's kilogramsPerUnit does not apply: the stage reads USD's fallback, 1.
        assert context.read("/", "usd-metadata:kilogramsPerUnit").numpy().ravel().tolist() == [1.0]
        assert context.read("/B", "usd-prim-type") == ["Xform"]
    finally:
        context.close()


def _close_while_another_thread_calls_the_context() -> None:
    """Close the simulation phase, with Python-owned rows on its stage, while another thread keeps calling it."""
    # The other thread may be between calls when `close()` releases the rows, so each attempt can miss a deadlock.
    for _ in range(20):
        context = LocalContext()
        context.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Prim"\n{\n}\n')
        context.finalize()
        context.write("/Prim", "multi", (np.zeros((1, 3), np.float32), np.zeros((1, 2), np.float32)))
        stop = threading.Event()
        calls = 0

        def call() -> None:
            nonlocal calls
            while not stop.is_set():
                # Holds the interpreter lock while it waits for the context.
                try:
                    context.remove_prim_attribute("/Prim", "absent")
                except StatusError:
                    pass
                calls += 1

        caller = threading.Thread(target=call, daemon=True)
        caller.start()
        try:
            while calls == 0:
                time.sleep(0.001)
            context.close()
        finally:
            stop.set()
            caller.join()


def test_close_does_not_deadlock_with_a_call_that_holds_the_interpreter_lock() -> None:
    """Check `close()` lets an overlapping call that holds the GIL finish while it releases rows that Python owns."""
    isaacsim_test.run_in_subprocess(__file__, "_close_while_another_thread_calls_the_context")


def _call_the_context_while_it_closes() -> None:
    """Call reads and edits from another thread while the simulation phase closes, and collect unexpected failures.

    Each call may fail as it does before the close, such as with NOT_SUPPORTED on OVStage, or as after it.
    """
    unexpected: list[str] = []
    for _ in range(50):
        context = LocalContext()
        context.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Prim"\n{\n    float x = 1\n}\n')
        context.finalize()
        stop = threading.Event()
        calls = 0
        operations = (
            lambda: context.get_parameter("stage", "meters-per-unit"),
            lambda: context.is_a("/Prim", "Xform"),
            lambda: context.get_variant_sets("/Prim"),
            lambda: context.read("/Prim", "x"),
            lambda: context.write("/Prim", "x", np.array([2.0], np.float32)),
            lambda: context.create_prim_attribute("/Prim", "y", "float"),
        )

        expected = [{StatusCode.PRECONDITION_FAILED} for _ in operations]
        for codes, operation in zip(expected, operations, strict=True):
            try:
                operation()
            except StatusError as error:
                codes.add(error.code)

        def call() -> None:
            nonlocal calls
            while not stop.is_set():
                for codes, operation in zip(expected, operations, strict=True):
                    try:
                        operation()
                    except StatusError as error:
                        if error.code not in codes:
                            unexpected.append(f"{error.code}: {error}")
                calls += 1

        caller = threading.Thread(target=call, daemon=True)
        caller.start()
        try:
            while calls == 0:
                time.sleep(0.001)
            context.close()
        finally:
            stop.set()
            caller.join()
    assert not unexpected, unexpected[:3]


def test_calls_that_overlap_close_complete_or_fail_as_after_it() -> None:
    """Check reads and edits that overlap `close()` return, or raise PRECONDITION_FAILED, and never crash or hang."""
    isaacsim_test.run_in_subprocess(__file__, "_call_the_context_while_it_closes")


def test_writes_during_a_run_are_input_to_the_run() -> None:
    """Verify attribute writes while a simulation runs over the stage read back after a step, and structure fails."""
    from concurrent.futures import ThreadPoolExecutor

    from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation

    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def Cube "Cube"\n{\n    double size = 1\n}\n')
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("component", position=1)
            view = simulation.bind_view(SimulationViewContext("component", rate=RationalRate(60)))
            with ThreadPoolExecutor(max_workers=1) as workers:

                def run() -> None:
                    while view.step():
                        pass

                pending = workers.submit(run)
                try:
                    simulation.step(1_000_000)
                    context.write("/Cube", "size", np.array([3.0]))
                    simulation.step(1_000_000)
                    assert context.read("/Cube", "size").numpy().ravel().tolist() == [3.0]
                    with pytest.raises(StatusError) as error:
                        context.define_prim("/Sphere", "Sphere")
                    assert error.value.code == StatusCode.NOT_SUPPORTED
                    # Names reserved for simulation input are refused at the call, alone or in a batch.
                    for write in (
                        lambda: context.write("/Cube", "isaacsim:input:x", np.array([1.0])),
                        lambda: context.write_batch(
                            [
                                (["/Cube"], "size", np.array([4.0])),
                                (["/Cube"], "isaacsim:input:x", np.array([1.0])),
                            ]
                        ),
                    ):
                        with pytest.raises(StatusError) as error:
                            write()
                        assert error.value.code == StatusCode.INVALID_ARGUMENT
                    simulation.step(1_000_000)
                    assert context.read("/Cube", "size").numpy().ravel().tolist() == [3.0]
                finally:
                    simulation.stop()
                    pending.result(timeout=5)
    finally:
        context.close()


def test_starting_values_are_given_before_the_start_or_while_paused_after_a_step() -> None:
    """Give a run its starting values in each of the ways the simulation guide describes, and read them back.

    A value authored before the first start, and an untimed batch of attributes the stage lacks before it, which is the
    run's input at time zero, read as of time zero. A write at a time is refused in every state, with nothing applied. Once a
    step has sealed time zero, while paused, an untimed batch of stage attributes is the next input: unchanged until the
    next step, and read at that step's time.
    """
    from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation

    tick = 1_000_000
    prim = 'def Xform "A"\n{\n    double authored = 0\n    double paused = 0\n    double also = 0\n}\n'
    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + prim)
    context.finalize()
    try:
        # 1. Authored before the first start.
        context.write("/A", "authored", np.array([1.0]))
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("holder", position=1)
            holder = simulation.bind_view(SimulationViewContext("holder", rate=RationalRate(1000)))
            worker = threading.Thread(target=lambda: [None for _ in iter(holder.step, False)])
            worker.start()
            try:
                # 2. An untimed batch of attributes the stage lacks before the first start is the run's input at time
                # zero; two columns, so the batch is not handed to a single write.
                context.write_batch([(["/A"], "zero", np.array([2.0])), (["/A"], "first", np.array([5.0]))])
                # A write at a time is refused whole, before the first start too.
                with pytest.raises(StatusError) as error:
                    context.write("/A", "paused", np.array([9.0]), time=0)
                assert error.value.code == StatusCode.INVALID_ARGUMENT
                simulation.step(tick)
                for name, value in (("authored", 1.0), ("zero", 2.0), ("first", 5.0)):
                    assert context.read("/A", name, time=0).numpy().ravel().tolist() == [value], name
                _, times = context.read_with_timestamps("/A", "zero")
                assert list(times) == [0]
                # 3. While paused after a step, an untimed batch is the next input; a write at a time is refused.
                with pytest.raises(StatusError) as error:
                    context.write_batch([(["/A"], "paused", np.array([9.0]))], time=2 * tick)
                assert error.value.code == StatusCode.INVALID_ARGUMENT
                context.write_batch([(["/A"], "paused", np.array([3.0])), (["/A"], "also", np.array([4.0]))])
                for name in ("paused", "also"):
                    assert context.read("/A", name).numpy().ravel().tolist() == [0.0], f"{name} before the next step"
                simulation.step(tick)
                for name, value in (("paused", 3.0), ("also", 4.0)):
                    assert context.read("/A", name, time=2 * tick).numpy().ravel().tolist() == [value], name
            finally:
                simulation.stop()
                worker.join(timeout=30)
            assert not worker.is_alive(), "the holder did not end with the run"
    finally:
        context.close()


def test_a_batch_before_the_first_start_is_admitted_column_by_column_as_its_single_write_is() -> None:
    """Admit each column of a batch before the first start as its single write is admitted.

    A batch of attributes no selected prim has is the run's input at time zero. A column that only some selected prims
    have refuses the whole batch with NOT_FOUND, as its single write is refused. A column that every selected prim has,
    by a stored value or a schema's declaration, refuses the batch with the scalar-fallback detail, so its columns are
    written one by one: authored at once, typed by the schema, and kept when written again before the start.
    """
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view) -> Iterator[None]:
        while True:
            yield

    scene = (
        'def Xform "A"\n{\n    double size = 1\n    double weight = 1\n}\n'
        'def Xform "B"\n{\n}\ndef Xform "C"\n{\n}\ndef DomeLight "L"\n{\n}\n'
    )
    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + scene)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("p", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            # None of the selected prims has the attribute: time-zero input.
            context.write_batch([(["/B"], "x", np.array([3.0])), (["/C"], "y", np.array([4.0]))])
            # Only some selected prims have it: refused whole, as the single write is (which reports the missing
            # engine instead where none is registered), with nothing applied.
            with pytest.raises(StatusError) as error:
                context.write(["/A", "/B"], "weight", np.array([2.0, 3.0]))
            assert error.value.code in (StatusCode.NOT_FOUND, StatusCode.PRECONDITION_FAILED), error.value
            with pytest.raises(StatusError) as error:
                context.write_batch(
                    [(["/A", "/B"], "weight", np.array([2.0, 3.0])), (["/C"], "other", np.array([1.0]))]
                )
            assert error.value.code == StatusCode.NOT_FOUND, error.value
            assert "Prim '/B' has no attribute 'weight'" in str(error.value)
            # Every selected prim has it, by a stored value or by its schema: the scalar-fallback refusal.
            for batch in (
                [(["/A"], "size", np.array([6.0])), (["/A"], "weight", np.array([6.0]))],
                [(["/L"], "guideRadius", np.array([2.5])), (["/C"], "other", np.array([1.0]))],
            ):
                with pytest.raises(StatusError) as error:
                    context.write_batch(batch)
                assert dict(error.value.details).get("scalar_fallback"), error.value
            assert context.read("/A", "size").numpy().ravel().tolist() == [1.0]
            # Written one by one, they are authored at once, so a later write replaces an earlier one, and a value the
            # schema declares is typed by it.
            context.write("/A", "size", np.array([6.0]))
            context.write("/A", "size", np.array([9.0]))
            context.write("/L", "guideRadius", np.array([2.5]))
            assert context.read("/A", "size").numpy().ravel().tolist() == [9.0]
            simulation.step(1_000_000)
            assert context.read("/B", "x", time=0).numpy().ravel().tolist() == [3.0]
            assert context.read("/C", "y", time=0).numpy().ravel().tolist() == [4.0]
            assert context.read("/A", "size").numpy().ravel().tolist() == [9.0]
            assert context.read("/A", "weight").numpy().ravel().tolist() == [1.0]
            with pytest.raises(StatusError):
                context.read("/B", "weight")
            assert context.read_typed(["/L"], "guideRadius", timestamps=True).type_name == "float"
            simulation.stop()
    finally:
        context.close()


def test_a_batch_before_the_first_start_refuses_a_partly_held_engine_column_and_runs_only_named_prims() -> None:
    """Refuse a partly held engine column whole, and keep a predicate's batch on the scalar-fallback route.

    Engine data that only some selected prims have refuses the batch with NOT_FOUND, as a plain attribute does, so no
    earlier column is applied, whether or not an engine is registered. A batch selecting its prims by a predicate is
    not the run's input at time zero even where no prim has its attributes: it keeps the scalar-fallback refusal that
    the same batch of a held attribute gets, so its columns are written one by one.
    """
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view) -> Iterator[None]:
        while True:
            yield

    scene = (
        'def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])\n{\n    double size = 0.2\n}\n'
        'def Xform "Plain"\n{\n}\ndef Cube "Box"\n{\n    double size = 1\n}\n'
    )
    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + scene)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("p", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            with pytest.raises(StatusError) as error:
                context.write_batch(
                    [
                        (["/Plain"], "lead", np.array([1.0])),
                        (["/Body", "/Plain"], "physics:velocity", np.zeros((2, 3), np.float32)),
                    ]
                )
            assert error.value.code == StatusCode.NOT_FOUND, error.value
            assert "Prim '/Plain' has no attribute 'physics:velocity'" in str(error.value)
            assert not dict(error.value.details).get("scalar_fallback"), error.value
            boxes = Query().has("size")
            for batch in (
                [(boxes, "lead", np.array([1.0, 2.0])), (boxes, "trail", np.array([1.0, 2.0]))],
                [(boxes, "size", np.array([1.0, 2.0])), (boxes, "trail", np.array([1.0, 2.0]))],
            ):
                with pytest.raises(StatusError) as error:
                    context.write_batch(batch)
                assert dict(error.value.details).get("scalar_fallback"), error.value
            simulation.step(1_000_000)
            for prim in ("/Plain", "/Body", "/Box"):
                with pytest.raises(StatusError):
                    context.read(prim, "lead")
            assert context.read("/Box", "size").numpy().ravel().tolist() == [1.0]
            simulation.stop()
    finally:
        context.close()


def test_a_typed_batch_during_a_run_is_published_where_prims_store_another_type() -> None:
    """Verify a typed batch during a run reaches each prim, one storing another type than declared and one lacking it.

    The run converts the declared type to the stored one here; a refused typed batch, written again as given, is covered
    with a recording run access in the C++ tests.
    """
    from concurrent.futures import ThreadPoolExecutor

    from isaacsim.simulation import (
        RationalRate,
        SimulationState,
        SimulationViewContext,
        make_simulation,
    )

    context = LocalContext()
    # The first light stores the sync mode as a string, which the schema declares as a token; the second lacks it.
    context.create_from_string(
        SIMULATION_STAGE_HEADER + 'def DomeLight "Held"\n{\n    string light:materialSyncMode = "stored"\n}\n'
        'def DomeLight "Lacking"\n{\n}\n'
    )
    context.finalize()
    paths = ["/Held", "/Lacking"]
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("component", position=1)
            view = simulation.bind_view(SimulationViewContext("component", rate=RationalRate(60)))
            with ThreadPoolExecutor(max_workers=1) as workers:

                def run() -> None:
                    while view.step():
                        pass

                pending = workers.submit(run)
                try:
                    simulation.step(1_000_000)
                    simulation.play()
                    assert simulation.state == SimulationState.RUNNING
                    context.write_batch([(paths, "light:materialSyncMode", ["independent", "materialsOnly"])])
                    simulation.pause()
                    simulation.wait_until_paused()
                    simulation.step(1_000_000)
                    assert context.read(paths, "light:materialSyncMode") == ["independent", "materialsOnly"]
                finally:
                    simulation.stop()
                    pending.result(timeout=5)
    finally:
        context.close()


def test_run_command_statistics_count_the_runs_filed_writes_from_zero() -> None:
    """The counters are zeros before the first start, count the writes filed during the run, and are zeros once closed."""
    from isaacsim.physics.manager import make_physics
    from isaacsim.simulation import make_simulation

    context = LocalContext()
    context.create_from_string(
        SIMULATION_STAGE_HEADER + 'def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])\n{\n}\n'
    )
    context.finalize()
    try:
        assert set(run_command_statistics(context.stage_id).values()) == {0}
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step(1_000_000)
            context.write("/Body", "physics:velocity", np.ones((1, 3), np.float32))
            statistics = run_command_statistics(context.stage_id)
            assert (statistics["filed"], statistics["pending"], statistics["applied"]) == (1, 1, 0), statistics
            simulation.step(1_000_000_000 // 60 + 1)
            statistics = run_command_statistics(context.stage_id)
            assert (statistics["pending"], statistics["applied"]) == (0, 1), statistics
            simulation.stop()
        assert set(run_command_statistics(context.stage_id).values()) == {0}
    finally:
        context.close()


def test_writes_inside_an_activation_take_no_time_and_a_world_matrix_is_stored() -> None:
    """Verify a write and a batch at a time from inside an activation are refused, and an untimed world matrix stored."""
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    context = LocalContext()
    world = np.array([[1.0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 4, 5, 6, 1]])
    codes: list[object] = []

    def task(_view: object) -> Iterator[None]:
        # The first activation writes from inside the participant: a context's caller sets no time.
        for call in (
            lambda: context.write("/A", "size", np.array([3.0]), 5_000_000),
            lambda: context.write_batch([(["/B"], "size", np.array([4.0]))], time=5_000_000),
        ):
            try:
                call()
                codes.append("OK")
            except StatusError as error:
                codes.append(error.code)
        context.write("/A", "omni:fabric:worldMatrix", world)
        while True:
            yield

    context.create_from_string(
        SIMULATION_STAGE_HEADER + 'def Cube "A"\n{\n    double size = 1\n}\ndef Cube "B"\n{\n    double size = 2\n}\n'
    )
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("writer", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            local = context.read("/A", "omni:xform").numpy()
            simulation.step_to(6_000_000)
            assert codes == [StatusCode.INVALID_ARGUMENT, StatusCode.INVALID_ARGUMENT]
            assert context.read("/A", "size").numpy().ravel().tolist() == [1.0]
            assert context.read("/B", "size").numpy().ravel().tolist() == [2.0]
            np.testing.assert_allclose(context.read("/A", "omni:fabric:worldMatrix").numpy().ravel(), world.ravel())
            # The world matrix is stored input; the local matrix keeps its value.
            np.testing.assert_allclose(context.read("/A", "omni:xform").numpy(), local)
    finally:
        context.close()


def test_context_calls_synchronize_with_a_simulation_over_the_stage() -> None:
    """Verify a participant's calls and calls while paused reach the stage, and a participant's close() cannot."""
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def Cube "Cube"\n{\n    double size = 1\n}\n')
    context.finalize()
    seen: list[list[float]] = []
    refusals: list[StatusCode] = []

    def task(_view: object) -> Iterator[None]:
        try:
            while True:
                # Inside the participant's activation, the call is counted and served directly.
                seen.append(context.read("/Cube", "size").numpy().ravel().tolist())
                yield
        finally:
            # A participant's close() runs while the simulation closes, which no context call may wait for.
            try:
                context.read("/Cube", "size")
            except StatusError as error:
                refusals.append(error.code)

    try:
        simulation = make_simulation(context.stage_id)
        try:
            simulation.create()
            simulation.attach_participant("reader", PythonParticipant(task, rate=RationalRate(60)), position=1)
            simulation.step(50_000_000)
            # Paused, the call holds off the next start while it reads the stage directly.
            assert context.read("/Cube", "size").numpy().ravel().tolist() == [1.0]
        finally:
            simulation.close()
        assert seen and all(values == [1.0] for values in seen)
        assert refusals == [StatusCode.PRECONDITION_FAILED]
        # Once closed, the simulation released the stage, which the context reads as without it.
        assert context.read("/Cube", "size").numpy().ravel().tolist() == [1.0]
    finally:
        context.close()


def test_tables_of_stage_attributes_are_read_live_with_the_latest_published_time() -> None:
    """Verify a table of stage attributes is read live while nothing runs and in an activation, bounded by its time."""
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    context = LocalContext()
    context.create_from_string(
        SIMULATION_STAGE_HEADER + 'def Cube "A"\n{\n    double size = 1\n}\ndef Cube "B"\n{\n    double size = 2\n}\n'
    )
    context.finalize()
    inside: list[tuple[int, int, list[float]]] = []
    reader: PythonParticipant | None = None

    def sizes(table: object) -> list[float]:
        return [row.numpy().item() for row in table.columns[0].rows]

    def task(_view: object) -> Iterator[None]:
        while True:
            table = context.read_attributes(["/A", "/B"], ["size"])
            inside.append((reader.activation.time, table.time, sizes(table)))
            yield

    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            # Before the first start, nothing is published.
            table = context.read_attributes(["/A", "/B"], ["size"])
            assert table.time == 0
            assert sizes(table) == [1.0, 2.0]
            reader = PythonParticipant(task, rate=RationalRate(1000))
            simulation.attach_participant("reader", reader, position=1)
            simulation.step(3_000_000)
            # Paused, a table equals a read, at the latest completed time; a write is input to the next step.
            context.write("/A", "size", np.array([4.0]))
            table = context.read_attributes(["/A", "/B"], ["size"])
            assert sizes(table) == context.read(["/A", "/B"], "size").numpy().ravel().tolist() == [1.0, 2.0]
            assert table.time == simulation.current_time == 3_000_000
            simulation.step(1_000_000)
            table = context.read_attributes(["/A", "/B"], ["size"])
            assert sizes(table) == context.read(["/A", "/B"], "size").numpy().ravel().tolist() == [4.0, 2.0]
            assert table.time == simulation.current_time == 4_000_000
        # Inside an activation, the activation's time.
        assert len(inside) >= 3
        assert all(table_time == activation_time for activation_time, table_time, _ in inside)
        assert all(values in ([1.0, 2.0], [4.0, 2.0]) for _, _, values in inside)
    finally:
        context.close()


def test_a_table_column_with_a_row_of_a_layout_without_a_type_name_names_no_type() -> None:
    """Verify a column names no type when a prim stores a layout without a USD name, such as a float time code."""
    import ovstage
    from isaacsim.usd.ovstage import borrow_stage

    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def "A"\n{\n}\ndef "B"\n{\n    float x = 2\n}\n')
    context.finalize()
    try:
        # USD has no time code of floats, so it is written natively, and sealed as published state is.
        stage = borrow_stage(context.stage_pointer)
        dictionary = ovstage.PathDictionary(stage)
        listed = dictionary.create_path_list_from_strings(["/A"])
        query = stage.query_from_path_list(listed)
        floor = stage.get_attribute_write_floor()
        ordinal = stage.fetch_ordinal(floor) + 1
        stage.release_ordinal_query(floor).wait()
        stage.write_attribute(
            query,
            "x",
            ordinal,
            np.array([1.5], np.float32),
            is_array=False,
            semantic=int(ovstage.AttributeSemantic.TIME_CODE),
        ).wait()
        stage.advance_write_floor(ordinal).wait()
        stage.release_query(query).wait()
        dictionary.destroy_path_list(listed)
        for paths in (["/A", "/B"], ["/B", "/A"]):
            table = context.read_attributes(paths, ["x"])
            assert table.columns[0].type_name is None
            for path, row in zip(paths, table.columns[0].rows, strict=True):
                alone = context.read([path], "x").numpy()[0]
                assert row.numpy().dtype == alone.dtype
                assert row.numpy().shape == alone.shape
                assert row.numpy().tolist() == alone.tolist()
        # A column of the named layout alone names it.
        assert context.read_attributes(["/B"], ["x"]).columns[0].type_name == "float"
    finally:
        context.close()


# What the simulation itself read (values and publication times, or the refusal's code) at each time, for each
# selection and attribute of test_reads_at_a_time_serve_what_the_simulation_published_then, frozen from its run; the
# run takes the same input at the same times. `usd-path` reads the selection at every time.
_PUBLISHED_THEN: dict[tuple[int, tuple[str, ...], str], tuple[list[float], list[int]] | StatusCode] = {
    (0, ("/A", "/B"), "size"): StatusCode.OUT_OF_RANGE,
    (0, ("/A", "/B"), "radius"): StatusCode.INVALID_ARGUMENT,
    (0, ("/B", "/A", "/B"), "size"): StatusCode.OUT_OF_RANGE,
    (0, ("/B", "/A", "/B"), "radius"): StatusCode.INVALID_ARGUMENT,
    (0, ("/C", "/A"), "size"): StatusCode.OUT_OF_RANGE,
    (0, ("/C", "/A"), "radius"): StatusCode.OUT_OF_RANGE,
    (1000000, ("/A", "/B"), "size"): StatusCode.OUT_OF_RANGE,
    (1000000, ("/A", "/B"), "radius"): StatusCode.INVALID_ARGUMENT,
    (1000000, ("/B", "/A", "/B"), "size"): StatusCode.OUT_OF_RANGE,
    (1000000, ("/B", "/A", "/B"), "radius"): StatusCode.INVALID_ARGUMENT,
    (1000000, ("/C", "/A"), "size"): StatusCode.OUT_OF_RANGE,
    (1000000, ("/C", "/A"), "radius"): StatusCode.OUT_OF_RANGE,
    (1500000, ("/A", "/B"), "size"): ([3.0, 2.0], [1000001, 0]),
    (1500000, ("/A", "/B"), "radius"): StatusCode.INVALID_ARGUMENT,
    (1500000, ("/B", "/A", "/B"), "size"): ([2.0, 3.0, 2.0], [0, 1000001, 0]),
    (1500000, ("/B", "/A", "/B"), "radius"): StatusCode.INVALID_ARGUMENT,
    (1500000, ("/C", "/A"), "size"): StatusCode.INVALID_ARGUMENT,
    (1500000, ("/C", "/A"), "radius"): StatusCode.OUT_OF_RANGE,
    (2000000, ("/A", "/B"), "size"): ([3.0, 2.0], [1000001, 0]),
    (2000000, ("/A", "/B"), "radius"): StatusCode.INVALID_ARGUMENT,
    (2000000, ("/B", "/A", "/B"), "size"): ([2.0, 3.0, 2.0], [0, 1000001, 0]),
    (2000000, ("/B", "/A", "/B"), "radius"): StatusCode.INVALID_ARGUMENT,
    (2000000, ("/C", "/A"), "size"): StatusCode.INVALID_ARGUMENT,
    (2000000, ("/C", "/A"), "radius"): StatusCode.OUT_OF_RANGE,
    (3000000, ("/A", "/B"), "size"): ([3.0, 2.0], [1000001, 0]),
    (3000000, ("/A", "/B"), "radius"): StatusCode.INVALID_ARGUMENT,
    (3000000, ("/B", "/A", "/B"), "size"): ([2.0, 3.0, 2.0], [0, 1000001, 0]),
    (3000000, ("/B", "/A", "/B"), "radius"): StatusCode.INVALID_ARGUMENT,
    (3000000, ("/C", "/A"), "size"): StatusCode.INVALID_ARGUMENT,
    (3000000, ("/C", "/A"), "radius"): StatusCode.INVALID_ARGUMENT,
}


def test_reads_at_a_time_serve_what_the_simulation_published_then() -> None:
    """Verify reads at a time over a simulation's stage serve what it published, in the layout of a read of the stage."""
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view: object) -> Iterator[None]:
        while True:
            yield

    context = LocalContext()
    context.create_from_string(
        SIMULATION_STAGE_HEADER + 'def Cube "A"\n{\n    double size = 1\n}\ndef Cube "B"\n{\n    double size = 2\n}\n'
        'def Sphere "C"\n{\n    double radius = 5\n}\n'
    )
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("stepper", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            # Outside-in input between steps, for the next step: /A's size after the first, /C's radius after the second.
            simulation.step(1_000_000)
            context.write("/A", "size", np.array([3.0]))
            simulation.step(1_000_000)
            context.write("/C", "radius", np.array([7.0]))
            simulation.step(1_000_000)
            # World State keeps only each attribute's latest value, so earlier times may be refused.
            served = 0
            for (time, paths, attribute), expected in _PUBLISHED_THEN.items():
                selection = list(paths)
                assert context.read(selection, "usd-path", time) == selection
                if isinstance(expected, StatusCode):
                    with pytest.raises(StatusError) as refused:
                        context.read(selection, attribute, time)
                    assert refused.value.code == expected, (time, paths, attribute)
                    continue
                values = context.read(selection, attribute, time)
                assert values.numpy().ravel().tolist() == expected[0], (time, paths, attribute)
                # The layout of a read of the stage, whatever the time.
                assert values.shape == context.read(selection, attribute).shape
                stamped, timestamps = context.read_with_timestamps(selection, attribute, time)
                assert (stamped.numpy().ravel().tolist(), list(timestamps)) == expected, (time, paths, attribute)
                served += 1
            assert served
            assert context.read("/A", "size", 3_000_000).numpy().ravel().tolist() == [3.0]
            assert context.read("/C", "radius", 3_000_000).numpy().ravel().tolist() == [7.0]
            # Past what the simulation published, nothing is read yet.
            with pytest.raises(StatusError) as beyond:
                context.read("/A", "size", 4_000_000)
            assert beyond.value.code == StatusCode.OUT_OF_RANGE
            # The run's progression values, which its scheduler fixed at the first start: frozen from its /__sp record.
            assert context.read("/__sp", "__sp:timeZeroOrdinal").numpy().ravel().tolist() == [4]
            assert context.read("/__sp", "__sp:roleCount").numpy().ravel().tolist() == [3]
    finally:
        context.close()


def test_absent_reads_at_a_time_name_the_first_path_without_a_value_and_what_is_missing() -> None:
    """Verify an absent value fails a read at a time as absent, naming the first listed path without it.

    The failure tells whether the prim or only its attribute is missing, with or without timestamps.
    """
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view: object) -> Iterator[None]:
        while True:
            yield

    context = LocalContext()
    context.create_from_string(
        SIMULATION_STAGE_HEADER + 'def Xform "A"\n{\n    float gain = 2\n}\ndef Xform "B"\n{\n}\n'
    )
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("stepper", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            simulation.step(1_000_000)
            time = simulation.current_time
            assert context.read(["/A"], "gain", time).numpy().ravel().tolist() == [2.0]
            cases = [
                (["/A"], "nope", "/A", "attribute"),
                (["/"], "nope", "/", "attribute"),
                (["/Missing"], "nope", "/Missing", "prim"),
                (["/B", "/A"], "gain", "/B", "attribute"),
                (["/A", "/Missing", "/B"], "gain", "/Missing", "prim"),
            ]
            for paths, attribute, first, missing in cases:
                for read in (context.read, context.read_with_timestamps):
                    with pytest.raises(StatusError) as raised:
                        read(paths, attribute, time)
                    assert raised.value.code == StatusCode.INVALID_ARGUMENT
                    assert raised.value.details == {"absent": missing, "attribute": attribute, "path": first}
                    assert f"No value for attribute '{attribute}' at path '{first}'" in str(raised.value)
    finally:
        context.close()


def test_writes_before_the_first_start_take_no_time_and_a_batch_is_input_at_time_zero() -> None:
    """Verify a write and a batch at a time before the first start are refused, and an untimed batch is one input.

    An untimed batch of attributes the prims lack is the run's input at time zero, all of it; one with an attribute a
    prim holds is refused with the scalar-fallback detail, as a single write of it authors the stage at once.
    """
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view: object) -> Iterator[None]:
        while True:
            yield

    context = LocalContext()
    context.create_from_string(
        SIMULATION_STAGE_HEADER + 'def Cube "A"\n{\n    double size = 1\n}\ndef Cube "B"\n{\n    double size = 2\n}\n'
    )
    context.finalize()
    batch = [(["/B"], "depth", np.array([4.0])), (["/A"], "radius", np.array([5.0]))]
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("stepper", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            for call in (
                lambda: context.write("/A", "size", np.array([9.0]), 2_000_000),
                lambda: context.write_batch(batch, time=0),
            ):
                with pytest.raises(StatusError) as refused:
                    call()
                assert refused.value.code == StatusCode.INVALID_ARGUMENT
            with pytest.raises(StatusError) as refused:
                context.write_batch([(["/B"], "size", np.array([4.0])), (["/A"], "radius", np.array([5.0]))])
            assert dict(refused.value.details).get("scalar_fallback"), refused.value
            context.write("/A", "size", np.array([3.0]))
            context.write_batch(batch)
            assert context.read("/A", "size").numpy().ravel().tolist() == [3.0]
            assert context.read("/B", "size").numpy().ravel().tolist() == [2.0]
            simulation.step(1_000_000)
            assert context.read("/B", "depth").numpy().ravel().tolist() == [4.0]
            assert context.read("/A", "radius").numpy().ravel().tolist() == [5.0]
            # The batch landed at time zero, all of it.
            for path, name in (("/B", "depth"), ("/A", "radius")):
                _, timestamps = context.read_with_timestamps([path], name)
                assert timestamps == [0], (path, name)
    finally:
        context.close()


_RUN_ARTICULATIONS = (
    SIMULATION_STAGE_HEADER + """def Xform "Mixed" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def PhysicsRevoluteJoint "Hinge" {}
    def PhysicsPrismaticJoint "Slide" {}
}
def Xform "Legacy" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def PhysicsRevoluteJoint "Hinge" {
        float physxJoint:maxJointVelocity = 50
    }
}
def Xform "Tuned" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def PhysicsRevoluteJoint "Hinge" (prepend apiSchemas = ["PhysxJointAxisAPI:angular"]) {
        float physxJointAxis:angular:armature = 0.9
    }
}
"""
)


def test_articulation_limits_written_during_a_run_take_their_stage_edits_as_one_input() -> None:
    """Accept armature and velocity-limit writes during a run, as one input of every stage attribute they rewrite.

    Newton's joint attribute carries the request for every axis, so mixed joint types and a masked legacy limit take
    one edit; rewriting a per-axis or legacy opinion takes two, which the run takes together.
    """
    from concurrent.futures import ThreadPoolExecutor

    from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation

    context = LocalContext()
    context.create_from_string(_RUN_ARTICULATIONS)
    context.finalize()

    def value(path: str, attribute: str) -> float:
        return float(context.read([path], attribute).numpy().reshape(-1)[0])

    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("component", position=1)
            view = simulation.bind_view(SimulationViewContext("component", rate=RationalRate(60)))
            with ThreadPoolExecutor(max_workers=1) as workers:

                def run() -> None:
                    while view.step():
                        pass

                pending = workers.submit(run)
                try:
                    simulation.step(1_000_000)
                    context.write("/Mixed", "articulation:dof-max-velocities", np.float32(1.0))
                    context.write("/Mixed", "articulation:dof-armatures", np.float32(0.5))
                    context.write("/Legacy", "articulation:dof-max-velocities", np.float32(2.0))
                    simulation.step(1_000_000)
                    np.testing.assert_allclose(
                        context.read("/Mixed", "articulation:dof-max-velocities").numpy(),
                        [[1.0, 1.0]],
                        rtol=1e-5,
                    )
                    np.testing.assert_allclose(
                        context.read("/Mixed", "articulation:dof-armatures").numpy(),
                        [[0.5, 0.5]],
                    )
                    # Newton's limit is in degrees per second for the revolute joint and units per second for the slide.
                    np.testing.assert_allclose(
                        value("/Mixed/Hinge", "newton:velocityLimit"),
                        np.degrees(1.0),
                        rtol=1e-5,
                    )
                    assert value("/Mixed/Slide", "newton:velocityLimit") == 1.0
                    np.testing.assert_allclose(
                        context.read("/Legacy", "articulation:dof-max-velocities").numpy(),
                        [[2.0]],
                        rtol=1e-5,
                    )
                    # The finite Newton limit wins over the legacy one, which keeps its value.
                    assert value("/Legacy/Hinge", "physxJoint:maxJointVelocity") == 50.0
                    # An unlimited request must also rewrite the legacy limit, and a positive per-axis armature must
                    # follow the request: both take a second edit, in the same input.
                    context.write("/Legacy", "articulation:dof-max-velocities", np.float32(np.inf))
                    context.write("/Tuned", "articulation:dof-armatures", np.float32(0.25))
                    simulation.step(1_000_000)
                    assert np.isinf(context.read("/Legacy", "articulation:dof-max-velocities").numpy()).all()
                    assert np.isinf(value("/Legacy/Hinge", "newton:velocityLimit"))
                    assert value("/Legacy/Hinge", "physxJoint:maxJointVelocity") != 50.0
                    np.testing.assert_allclose(
                        context.read("/Tuned", "articulation:dof-armatures").numpy(),
                        [[0.25]],
                        rtol=1e-6,
                    )
                    assert value("/Tuned/Hinge", "physxJointAxis:angular:armature") == pytest.approx(0.25)
                    # A mask that selects no element converts to no edit; edits of one attribute in one input conflict,
                    # and a batch with a column the run refuses takes none of its edits.
                    context.write("/Tuned", "articulation:dof-armatures:masked", np.array([[[0.5, 0.0]]], np.float32))
                    with pytest.raises(StatusError) as repeated:
                        context.write_batch(
                            [
                                ("/Tuned", "articulation:dof-armatures", np.float32(0.4)),
                                ("/Tuned", "articulation:dof-armatures:masked", np.array([[[0.6, 1.0]]], np.float32)),
                            ]
                        )
                    assert repeated.value.code == StatusCode.WRITE_CONFLICT
                    with pytest.raises(StatusError) as sibling:
                        context.write_batch(
                            [
                                ("/Tuned", "articulation:dof-armatures", np.float32(0.4)),
                                ("/Tuned", "usd-kind", ["component"]),
                            ]
                        )
                    assert sibling.value.code == StatusCode.INVALID_ARGUMENT
                    simulation.step(1_000_000)
                    np.testing.assert_allclose(
                        context.read("/Tuned", "articulation:dof-armatures").numpy(),
                        [[0.25]],
                        rtol=1e-6,
                    )
                finally:
                    simulation.stop()
                    pending.result(timeout=5)
    finally:
        context.close()


def _robot_usda(name: str) -> str:
    """An articulation of two links joined by a driven hinge, under the given root."""
    return f"""
def Xform "{name}" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {{
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {{
        float physics:mass = 1
    }}
    def Xform "Arm" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {{
        float physics:mass = 1
    }}
    def PhysicsRevoluteJoint "Hinge" (prepend apiSchemas = ["PhysicsDriveAPI:angular"]) {{
        rel physics:body0 = </{name}/Base>
        rel physics:body1 = </{name}/Arm>
        float physics:lowerLimit = -45
        float physics:upperLimit = 45
    }}
}}
"""


_CONVERTED_PROPERTIES = (
    "dof-limits",
    "dof-friction-properties",
    "dof-drive-model-properties",
    "dof-armatures",
    "drive-types",
    "dof-max-velocities",
    "dof-max-forces",
    "dof-stiffnesses",
    "dof-dampings",
    "dof-position-targets",
    "dof-velocity-targets",
    "masses",
    "disable-gravities",
)


def _new_value(name: str, current: np.ndarray) -> np.ndarray:
    """A value of an articulation property that differs from the authored one, in the field's own dtype."""
    if name == "articulation:drive-types":
        return np.full(current.shape, 2, np.uint8)
    if name == "articulation:disable-gravities":
        return np.ones(current.shape, bool)
    values = np.full(current.shape, 0.75, np.float32)
    if name == "articulation:dof-limits":
        values[..., 0] = -0.25
    return values


@pytest.mark.parametrize("masked", [False, True], ids=["whole", "masked"])
@pytest.mark.parametrize("prop", _CONVERTED_PROPERTIES)
def test_articulation_properties_handed_to_the_run_in_a_batch_are_converted_as_written_alone(
    prop: str, masked: bool
) -> None:
    """Convert an articulation property handed to the run in a batch as its single write converts it.

    Two identical articulations take the same value while the simulation pauses: one alone, which the stage converts
    into the joint and link attributes it changes, and one in a batch with another column, which is the run's input.
    After the next step, the two read alike, and differ from what was authored.

    Args:
        prop: Articulation property.
        masked: Write the property as a masked edit of every element.
    """
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view: object) -> Iterator[None]:
        while True:
            yield

    name = f"articulation:{prop}"
    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + "".join(_robot_usda(root) for root in ("A", "B", "C")))
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("stepper", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            simulation.step(1_000_000)
            authored = context.read(["/A"], name).numpy()
            value = _new_value(name, authored)
            assert not np.array_equal(value.astype(authored.dtype), authored)
            if masked:
                value = np.stack([value.astype(np.float32), np.ones(value.shape, np.float32)], axis=-1)
                written = f"{name}:masked"
            else:
                written = name
            context.write(["/A"], written, value)
            context.write_batch([(["/C"], written, value), (["/C"], "custom:weight", np.array([1.0]))])
            simulation.step(2_000_000)
            expected = context.read(["/A"], name).numpy()
            assert not np.array_equal(expected, authored)
            np.testing.assert_allclose(context.read(["/C"], name).numpy(), expected, rtol=1e-6)
            simulation.stop()
    finally:
        context.close()


def test_articulation_input_lands_on_the_joint_attributes_at_its_time() -> None:
    """Store an articulation property handed to the run as the joint attributes it converts to, at its input time.

    A batch with a field of another articulation's shape, or of a prim that is no articulation, is refused before
    anything is queued.
    """
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view: object) -> Iterator[None]:
        while True:
            yield

    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + _robot_usda("A") + 'def Xform "Plain" {}\n')
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("stepper", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            simulation.step(1_000_000)
            limits = np.array([[[-0.5, 0.25]]], np.float32)
            # In a batch with another column, so the run takes it as input rather than the stage as a single write.
            context.write_batch(
                [(["/A"], "articulation:dof-limits", limits), (["/Plain"], "custom:other", np.array([1.0]))]
            )
            for attribute, values in (
                ("articulation:dof-limits", np.array([[[0.0, 1.0], [0.0, 1.0]]], np.float32)),
                ("articulation:dof-stiffnesses", np.array([[1.0]], np.float32)),
            ):
                path = "/A" if attribute == "articulation:dof-limits" else "/Plain"
                with pytest.raises(StatusError) as batched:
                    context.write_batch(
                        [
                            ([path], attribute, values),
                            (["/A"], "custom:weight", np.array([1.0])),
                        ]
                    )
                assert batched.value.code == StatusCode.INVALID_ARGUMENT
            simulation.step(1_000_000)
            at = simulation.current_time
            context.write_batch(
                [
                    (["/A"], "articulation:masses", np.array([[2.0, 3.0]], np.float64)),
                    (["/Plain"], "custom:other", np.array([2.0])),
                ]
            )
            simulation.step(2_000_000)
            lower, lower_times = context.read_with_timestamps(["/A/Hinge"], "physics:lowerLimit")
            upper, upper_times = context.read_with_timestamps(["/A/Hinge"], "physics:upperLimit")
            np.testing.assert_allclose(lower.numpy().ravel(), [np.degrees(-0.5)], rtol=1e-5)
            np.testing.assert_allclose(upper.numpy().ravel(), [np.degrees(0.25)], rtol=1e-5)
            assert list(lower_times) == list(upper_times)
            assert 1_000_000 < lower_times[0] <= at
            masses, mass_times = context.read_with_timestamps(["/A/Base", "/A/Arm"], "physics:mass")
            assert sorted(masses.numpy().ravel().tolist()) == [2.0, 3.0]
            assert list(mass_times) == [mass_times[0]] * 2 and mass_times[0] > at
            # Nothing of the refused batches was queued.
            with pytest.raises(StatusError):
                context.read(["/A"], "custom:weight")
            # A read at a time of the property is not derived from the joint attributes, and the run stores no column
            # under the property's own name: it fails as engine data where a registered engine's catalog lists the
            # property, and as absent otherwise.
            with pytest.raises(StatusError) as timed:
                context.read(["/A"], "articulation:dof-limits", at)
            details = dict(timed.value.details)
            assert (timed.value.code, bool(details.get("unpublished")), details.get("absent")) in (
                (StatusCode.NOT_SUPPORTED, True, None),
                (StatusCode.INVALID_ARGUMENT, False, "attribute"),
            )
            simulation.stop()
    finally:
        context.close()


def test_a_paused_batch_of_stage_attributes_is_one_input_once_the_run_started() -> None:
    """Take a batch that physics serves no column of as one input while paused, once the run has started.

    Before the first start a batch of attributes the prims lack is one input at time zero, and a batch with an
    articulation property, which the stage converts, is refused as one, so its columns can be written one by one; a batch of ragged
    values is refused in every state; an articulation property in a batch is converted once the run has started.
    """
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view: object) -> Iterator[None]:
        while True:
            yield

    context = LocalContext()
    context.create_from_string(
        SIMULATION_STAGE_HEADER
        + _robot_usda("A")
        + 'def Xform "Plain" {\n    float x = 0\n    float y = 0\n}\ndef DomeLight "Dome" {}\ndef DomeLight "Alone" {}\n'
    )
    context.finalize()
    batch = [(["/Plain"], "x", np.array([1.0], np.float32)), (["/Plain"], "y", np.array([2.0], np.float32))]
    ragged = [
        (["/Plain"], "x", np.array([3.0], np.float32)),
        (["/Plain", "/A"], "samples", (np.array([1.0, 2.0], np.float32), np.array([3.0], np.float32))),
    ]
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("stepper", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            converted = [
                (["/A"], "articulation:dof-stiffnesses", np.array([[5.0]], np.float32)),
                (["/Plain"], "x", np.array([4.0], np.float32)),
            ]
            for refused in (converted, ragged):
                with pytest.raises(StatusError) as before:
                    context.write_batch(refused)
                assert before.value.code == StatusCode.NOT_SUPPORTED
                assert dict(before.value.details).get("scalar_fallback")
            context.write_batch(
                [(["/Plain"], "u", np.array([7.0], np.float32)), (["/Plain"], "v", np.array([8.0], np.float32))]
            )
            simulation.step(1_000_000)
            for name, value in (("u", 7.0), ("v", 8.0)):
                values, times = context.read_with_timestamps(["/Plain"], name)
                assert values.numpy().ravel().tolist() == [value] and list(times) == [0], name
            # Structure and generated transforms are refused as their single writes refuse them, and queue nothing.
            for name, values, code in (
                ("usd-kind", ["component"], StatusCode.INVALID_ARGUMENT),
                ("xform:local:translation", np.array([[1.0, 2.0, 3.0]]), StatusCode.NOT_SUPPORTED),
            ):
                with pytest.raises(StatusError) as single:
                    context.write(["/Plain"], name, values)
                with pytest.raises(StatusError) as batched:
                    context.write_batch([(["/Plain"], "x", np.array([9.0], np.float32)), (["/Plain"], name, values)])
                assert batched.value.code == single.value.code == code
            context.write_batch(batch)
            with pytest.raises(StatusError) as uneven:
                context.write_batch(ragged)
            assert uneven.value.code == StatusCode.NOT_SUPPORTED
            assert dict(uneven.value.details).get("scalar_fallback")
            # The input is taken at the next step, both columns at once.
            assert context.read(["/Plain"], "y").numpy().ravel().tolist() == [0.0]
            simulation.step(1_000_000)
            x, x_times = context.read_with_timestamps(["/Plain"], "x")
            y, y_times = context.read_with_timestamps(["/Plain"], "y")
            assert x.numpy().ravel().tolist() == [1.0] and y.numpy().ravel().tolist() == [2.0]
            assert list(x_times) == list(y_times)
            context.write_batch(converted)
            # An attribute the prim lacks is created with the type its schema declares, as a single write creates it.
            radius = np.array([[2.5]])
            context.write_batch([(["/Dome"], "guideRadius", radius), (["/Plain"], "y", np.array([3.0], np.float32))])
            context.write(["/Alone"], "guideRadius", radius)
            simulation.step(1_000_000)
            batched, alone = (context.read([path], "guideRadius").numpy() for path in ("/Dome", "/Alone"))
            assert batched.dtype == alone.dtype == np.float32
            assert batched.shape == alone.shape
            assert context.read(["/Plain"], "x").numpy().ravel().tolist() == [4.0]
            np.testing.assert_allclose(context.read(["/A"], "articulation:dof-stiffnesses").numpy(), [[5.0]], rtol=1e-6)
            simulation.stop()
    finally:
        context.close()


def _two_dof_robot_usda(name: str) -> str:
    """An articulation of three links joined by two driven slides, under the given root."""
    return f"""
def Xform "{name}" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {{
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {{}}
    def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {{}}
    def Xform "End" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {{}}
    def PhysicsPrismaticJoint "Slide" (prepend apiSchemas = ["PhysicsDriveAPI:linear"]) {{
        rel physics:body0 = </{name}/Base>
        rel physics:body1 = </{name}/Link>
        float drive:linear:physics:stiffness = 10
    }}
    def PhysicsPrismaticJoint "Push" (prepend apiSchemas = ["PhysicsDriveAPI:linear"]) {{
        rel physics:body0 = </{name}/Link>
        rel physics:body1 = </{name}/End>
        float drive:linear:physics:stiffness = 20
    }}
}}
"""


def test_a_partial_mask_of_several_articulations_converts_alike_on_every_route() -> None:
    """Convert a mask that flags one element of each of two articulations, given in reverse order, alike on every route.

    Written alone, which the stage converts, and in a batch, which the run takes as input, the flagged element of each
    articulation takes its value and the other keeps its authored one.
    """
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view: object) -> Iterator[None]:
        while True:
            yield

    name = "articulation:dof-stiffnesses"
    roots = ("A", "B", "E", "F")
    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + "".join(_two_dof_robot_usda(root) for root in roots))
    context.finalize()
    # Rows for the second articulation, then the first: one flags its first element, the other its second.
    mask = np.array([[[5.0, 1.0], [0.0, 0.0]], [[0.0, 0.0], [8.0, 1.0]]], np.float32)
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("stepper", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            simulation.step(1_000_000)
            authored = context.read(["/A", "/B"], name).numpy()
            context.write(["/B", "/A"], f"{name}:masked", mask)
            context.write_batch(
                [
                    (["/F", "/E"], f"{name}:masked", mask),
                    (["/A"], "custom:weight", np.array([1.0])),
                ]
            )
            simulation.step(2_000_000)
            expected = context.read(["/A", "/B"], name).numpy()
            np.testing.assert_allclose(expected[0], [authored[0][0], 8.0], rtol=1e-6)
            np.testing.assert_allclose(expected[1], [5.0, authored[1][1]], rtol=1e-6)
            np.testing.assert_allclose(context.read(["/E", "/F"], name).numpy(), expected, rtol=1e-6)
            simulation.stop()
    finally:
        context.close()


_MOVED_PARENT_USDA = SIMULATION_STAGE_HEADER + """def Xform "Parent" {
    double3 xformOp:translate = (0, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Xform "Child" {
    }
}
def Xform "Other" {}
"""


def _translation(x: float) -> np.ndarray:
    """A local matrix that translates along X."""
    matrix = np.eye(4)
    matrix[3, 0] = x
    return matrix.reshape(1, 16)


@pytest.mark.parametrize(
    ("attribute", "values"),
    [
        ("rigid-body:transforms", np.array([[10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]], np.float32)),
        ("omni:xform", _translation(10.0)),
        ("xformOp:translate", np.array([[10.0, 0.0, 0.0]])),
        ("omni:resetXformStack", np.array([[True]])),
        # The names the stage stores the local matrix and the reset under, and the world matrix, which places the prim.
        ("omni:fabric:localMatrix", _translation(10.0)),
        ("omni:fabric:resetXformStack", np.array([[True]])),
        ("omni:fabric:worldMatrix", _translation(10.0)),
    ],
    ids=["pose", "local-matrix", "translate-op", "reset-stack", "stored-local-matrix", "stored-reset", "world-matrix"],
)
def test_a_batch_refuses_a_pose_of_a_prim_whose_ancestor_another_column_moves(
    attribute: str, values: np.ndarray
) -> None:
    """Refuse a world pose of a prim while another column of the batch changes its parent's transform, in either order.

    Each column is planned over the state before the batch, so the child would be placed under its parent's old
    transform. Poses of unrelated prims in different columns, and of related prims in one column, are taken.

    Args:
        attribute: The column that moves the parent.
        values: Its values.
    """
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view: object) -> Iterator[None]:
        while True:
            yield

    context = LocalContext()
    context.create_from_string(_MOVED_PARENT_USDA)
    context.finalize()
    parent = np.array([[10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]], np.float32)
    child = np.array([[20.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]], np.float32)
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("stepper", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            simulation.step(1_000_000)
            moving = (["/Parent"], attribute, values)
            posing = (["/Parent/Child"], "rigid-body:transforms", child)
            for columns in ([moving, posing], [posing, moving]):
                with pytest.raises(StatusError) as related:
                    context.write_batch(columns)
                assert related.value.code == StatusCode.INVALID_ARGUMENT
            context.write_batch([(["/Other"], "rigid-body:transforms", parent), posing])
            simulation.step(1_000_000)
            context.write_batch(
                [(["/Parent", "/Parent/Child"], "rigid-body:transforms", np.concatenate([parent, child]))]
            )
            simulation.step(1_000_000)
            poses = context.read(["/Parent", "/Parent/Child", "/Other"], "rigid-body:transforms").numpy()
            np.testing.assert_allclose(poses[:, 0], [10.0, 20.0, 10.0], atol=1e-5)
            simulation.stop()
    finally:
        context.close()


_VARIANT_USDA = simulation_stage_header(defaultPrim="Robot") + """
def Xform "Robot" (
    variants = {
        string Physics = "none"
    }
    prepend variantSets = "Physics"
)
{
    variantSet "Physics" = {
        "none" {
        }
        "physx" {
            def Xform "Body"
            {
            }
        }
    }
}
"""


def test_inherited_references_variants_schemas_and_connections(tmp_path: Path) -> None:
    """Verify the inherited reference, variant, schema and connection operations author the stage.

    Args:
        tmp_path: Temporary directory for the referenced USD file.
    """
    robot = tmp_path / "robot.usda"
    robot.write_text(_VARIANT_USDA)

    context = LocalContext()
    with pytest.raises(StatusError) as error:
        context.create_from_string(_USDA, asset_base_uri=str(tmp_path / "scene.usda"))
    assert error.value.code == StatusCode.NOT_SUPPORTED
    context.create_from_string(_USDA)
    try:
        context.add_reference_to_stage(str(robot), "/World/Robot", "Xform")
        assert context.get_variant_sets("/World/Robot") == [{"Physics": ["none", "physx"]}]
        context.set_variant_selection("/World/Robot", {"Physics": "physx"})
        assert context.get_variant_selection("/World/Robot") == [{"Physics": "physx"}]
        assert context.read("/World/Robot/Body", "usd-prim-type") == ["Xform"]

        assert context.apply_api("/World/Cube", "PhysicsRigidBodyAPI") == [True]
        assert context.remove_api("/World/Cube", "PhysicsRigidBodyAPI") == [True]
        assert context.has_api("/World/Cube", "PhysicsRigidBodyAPI") == [False]

        context.define_prim("/World/Material/Shader", "Shader")
        context.create_prim_attribute("/World/Material/Shader", "outputs:surface", "token")
        context.create_prim_attribute("/World/Material", "outputs:surface", "token")
        source = "/World/Material/Shader.outputs:surface"
        context.set_prim_attribute_connections("/World/Material", "outputs:surface", [[source]])
        assert context.get_prim_attribute_connections("/World/Material", "outputs:surface") == [[source]]
    finally:
        context.close()


def test_finalize_keeps_references_for_ovstage(tmp_path: Path) -> None:
    """Verify finalize keeps references as arcs that OVStage resolves, anchoring relative asset paths.

    Args:
        tmp_path: Temporary directory for the scene and the asset it references.
    """
    (tmp_path / "asset.usda").write_text(_VARIANT_USDA)
    scene = tmp_path / "scene.usda"
    scene.write_text(
        SIMULATION_STAGE_HEADER
        + 'def Xform "World"\n{\n    def Xform "Robot" (prepend references = @./asset.usda@)\n    {\n    }\n}\n'
    )

    context = LocalContext()
    context.create(str(scene))
    try:
        context.set_variant_selection("/World/Robot", {"Physics": "physx"})
        context.finalize()
        assert context.read(["/World/Robot", "/World/Robot/Body"], "usd-prim-type") == ["Xform", "Xform"]
    finally:
        context.close()


def test_unopenable_url_is_referenced_unresolved() -> None:
    """Verify a URL that OpenUSD cannot open is still referenced, for OVStage to resolve after finalize."""
    url = "https://example.invalid/robot.usda"
    context = LocalContext()
    context.create()
    try:
        context.add_reference_to_stage(url, "/World/Remote", "Xform")
        assert context.read("/World/Remote", "usd-prim-type") == ["Xform"]
        with pytest.raises(StatusError):
            context.add_reference_to_stage(str(Path("/unknown/robot.usda")), "/World/Local", "Xform")
    finally:
        context.close()


def test_relationship_targets_survive_finalize() -> None:
    """Read, replace and clear relationship targets through both context phases."""
    context = LocalContext()
    context.create()
    try:
        context.define_prim(["/Product", "/Other"], "RenderProduct")
        context.set_prim_relationship_targets(["/Product", "/Other"], "orderedVars", [["/Color", "/Depth"], []])
        assert context.get_prim_relationship_targets(["/Product", "/Other"], "orderedVars") == [
            ["/Color", "/Depth"],
            [],
        ]
        context.finalize()
        assert context.get_prim_relationship_targets(["/Product", "/Other"], "orderedVars") == [
            ["/Color", "/Depth"],
            [],
        ]
        context.set_prim_relationship_targets(["/Product"], "orderedVars", [["/Depth"]])
        assert context.get_prim_relationship_targets(["/Product"], "orderedVars") == [["/Depth"]]
        context.set_prim_relationship_targets(["/Product"], "orderedVars", [[]])
        assert context.get_prim_relationship_targets(["/Product"], "orderedVars") == [[]]
    finally:
        context.close()


def test_interpolation_metadata_survives_finalize() -> None:
    """Author primvar interpolation before finalize, then read and replace it on the simulation stage."""
    context = LocalContext()
    context.create()
    try:
        context.define_prim(["/Mesh"], "Mesh")
        context.create_prim_attribute(["/Mesh"], "primvars:displayColor", "color3f[]")
        context.write(["/Mesh"], "primvars:displayColor", np.ones((1, 1, 3), dtype=np.float32))
        context.set_prim_property_metadata(["/Mesh"], "primvars:displayColor", "interpolation", "vertex")
        assert context.get_prim_property_metadata(["/Mesh"], "primvars:displayColor", "interpolation") == ["vertex"]
        context.finalize()
        assert context.get_prim_property_metadata(["/Mesh"], "primvars:displayColor", "interpolation") == ["vertex"]
        context.set_prim_property_metadata(["/Mesh"], "primvars:displayColor", "interpolation", "constant")
        assert context.get_prim_property_metadata(["/Mesh"], "primvars:displayColor", "interpolation") == ["constant"]
    finally:
        context.close()


@pytest.mark.parametrize("finalized", [False, True])
def test_clone_prim_reports_backend_capability(finalized: bool) -> None:
    """Forward clone requests to the selected stage and preserve its unsupported result.

    Args:
        finalized: Select the authoring or finalized simulation backend.
    """
    context = make_local_context()
    try:
        context.create_from_string(_USDA)
        if finalized:
            context.finalize()
        with pytest.raises(StatusError) as error:
            context.clone_prim("/World/Cube", ["/World/Copy"])
        assert error.value.code == StatusCode.NOT_SUPPORTED
        assert context.read("/World/Cube", "usd-prim-type") == ["Cube"]
    finally:
        context.close()


_LIGHTS_USDA = SIMULATION_STAGE_HEADER + """def Xform "World"
{
    def DomeLight "Unauthored"
    {
    }

    def DomeLight "Authored"
    {
        float guideRadius = 3
        token light:materialSyncMode = "independent"
    }

    def Xform "Custom"
    {
        custom float guideRadius = 4
    }

    def Cube "Cube"
    {
    }
}
"""


def test_simulating_reads_of_unauthored_attributes_return_their_schema_fallback() -> None:
    """Verify a simulating read returns the schema fallback of each prim that lacks a value, and the authored values."""
    context = make_local_context()
    context.create_from_string(_LIGHTS_USDA)
    try:
        context.finalize()
        # OVStage stores neither attribute of the unauthored dome light, where OpenUSD reads their fallbacks.
        paths = ["/World/Unauthored", "/World/Authored", "/World/Custom", "/World/Unauthored"]
        radii = context.read(paths, "guideRadius")
        assert radii.numpy().dtype == np.float32
        assert radii.numpy().tolist() == [[100000.0], [3.0], [4.0], [100000.0]]
        modes = context.read(["/World/Unauthored", "/World/Authored"], "light:materialSyncMode")
        assert modes == ["noMaterialResponse", "independent"]
    finally:
        context.close()


def _distinct_value(default: object, seed: int) -> object:
    """Make a value of a USD value type whose components differ from each other and from other seeds' values.

    Args:
        default: Default value of the type, which gives its kind.
        seed: First component; each next component is one more. A bool alternates between seeds 16 apart.

    Returns:
        The value.
    """
    from pxr import Sdf

    if isinstance(default, bool):
        return seed // 16 % 2 == 0
    if isinstance(default, (int, float)):
        return type(default)(seed)
    if isinstance(default, Sdf.TimeCode):
        return Sdf.TimeCode(seed)
    if hasattr(default, "GetImaginary"):
        # A quaternion takes its real part first.
        return type(default)(seed + 3, seed, seed + 1, seed + 2)
    dimension = type(default).dimension
    count = dimension[0] * dimension[1] if isinstance(dimension, tuple) else dimension
    return type(default)(*range(seed, seed + count))


def _register_every_numeric_type(plugin: Path) -> tuple[str, list[str]]:
    """Register an API schema that declares a distinct fallback of every numeric USD value type, alone and in arrays.

    Args:
        plugin: Empty directory for the schema plugin.

    Returns:
        A stage whose prim ``/F`` applies the schema without values, whose prim ``/S`` stores the fallbacks, and whose
        prim ``/R`` stores arrays one element longer, and whose prim ``/M`` stores ``float_2`` as doubles, and the names
        of the attributes.
    """
    from pxr import Plug, Sdf

    text = {"opaque", "group", "pathExpression", "dictionary", "string", "token", "asset"}
    types = sorted(
        {
            str(name)
            for name in (getattr(Sdf.ValueTypeNames, attribute) for attribute in dir(Sdf.ValueTypeNames))
            if isinstance(name, Sdf.ValueTypeName) and not name.isArray and str(name) not in text
        }
    )
    layer = Sdf.Layer.CreateAnonymous()
    schema = Sdf.PrimSpec(layer, "IsaacsimTestFallbackLayoutAPI", Sdf.SpecifierClass)
    stored = Sdf.PrimSpec(layer, "S", Sdf.SpecifierDef, "Xform")
    longer = Sdf.PrimSpec(layer, "R", Sdf.SpecifierDef, "Xform")
    doubles = Sdf.AttributeSpec(
        Sdf.PrimSpec(layer, "M", Sdf.SpecifierDef, "Xform"),
        "float_2",
        Sdf.ValueTypeNames.DoubleArray,
    )
    doubles.default = Sdf.ValueTypeNames.DoubleArray.type.pythonClass([1.0, 17.0])
    attributes = []
    for type_name in types:
        value_type = Sdf.ValueTypeNames.Find(type_name)
        array_type = Sdf.ValueTypeNames.Find(type_name + "[]")
        for count in (None, 0, 1, 2, 4):
            name = f"{type_name}_{'value' if count is None else count}"
            value = _distinct_value(value_type.defaultValue, 1)
            if count is not None:
                elements = [_distinct_value(value_type.defaultValue, 1 + 16 * index) for index in range(count)]
                value = array_type.type.pythonClass(elements)
            for prim in (schema, stored):
                Sdf.AttributeSpec(prim, name, value_type if count is None else array_type).default = value
            if count is not None:
                elements = [_distinct_value(value_type.defaultValue, 1 + 16 * index) for index in range(count + 1)]
                Sdf.AttributeSpec(longer, name, array_type).default = array_type.type.pythonClass(elements)
            attributes.append(name)
    exported = layer.ExportToString()
    definition = exported[exported.index('class "IsaacsimTestFallbackLayoutAPI"') : exported.index('def Xform "S"')]
    (plugin / "generatedSchema.usda").write_text("#usda 1.0\n" + definition)
    schema_type = {"alias": {"UsdSchemaBase": "IsaacsimTestFallbackLayoutAPI"}, "bases": ["UsdAPISchemaBase"]}
    schema_type.update(autoGenerated=True, schemaKind="singleApplyAPI")
    manifest = {
        "Plugins": [
            {
                "Info": {"Types": {"IsaacsimTestSchemaFallbackLayoutAPI": schema_type}},
                "LibraryPath": "",
                "Name": "isaacsimTestFallbackLayout",
                "ResourcePath": ".",
                "Root": ".",
                "Type": "resource",
            }
        ]
    }
    (plugin / "plugInfo.json").write_text(json.dumps(manifest))
    Plug.Registry().RegisterPlugins(str(plugin))
    usda = (
        SIMULATION_STAGE_HEADER
        + 'def Xform "F" (\n    prepend apiSchemas = ["IsaacsimTestFallbackLayoutAPI"]\n)\n{\n}\n'
    )
    return usda + exported[exported.index('def Xform "S"') :], attributes


def _read_fallbacks_and_stored_values_of_every_numeric_type() -> None:
    """Compare the schema fallbacks of every numeric type with stored values, in every read of a simulation's stage."""
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view: object) -> Iterator[None]:
        while True:
            yield

    def rows(paths: list[str], name: str, *time: int) -> list[np.ndarray]:
        return [row.numpy() for row in context.read_attributes(paths, [name], *time).columns[0].rows]

    # The registry reads the schema's definition when a schema is first looked up.
    with tempfile.TemporaryDirectory() as plugin:
        usda, attributes = _register_every_numeric_type(Path(plugin))
        assert {"float_1", "half_value", "matrix4d_0", "quatf_0", "uint64_value", "uint64_2"} <= set(attributes)
        context = make_local_context()
        context.create_from_string(usda)
        context.finalize()
        try:
            with make_simulation(context.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("stepper", PythonParticipant(task, rate=RationalRate(1000)), position=1)
                simulation.step(1_000_000)
                published = simulation.current_time
                reads = {
                    "read": lambda paths, name: context.read(paths, name).numpy(),
                    "read at a time": lambda paths, name: context.read(paths, name, published).numpy(),
                    "read with timestamps": lambda paths, name: context.read_with_timestamps(paths, name, published)[
                        0
                    ].numpy(),
                    "table": lambda paths, name: np.stack(rows(paths, name)),
                    "table at a time": lambda paths, name: np.stack(rows(paths, name, published)),
                }
                mismatches = []
                for name in attributes:
                    for read, values_of in reads.items():
                        fallback, stored = (
                            values_of(["/F"], name),
                            values_of(["/S"], name),
                        )
                        if (fallback.shape, fallback.dtype) != (
                            stored.shape,
                            stored.dtype,
                        ):
                            mismatches.append(
                                f"{name} {read}: {fallback.shape} {fallback.dtype}, stored {stored.shape} {stored.dtype}"
                            )
                            continue
                        np.testing.assert_array_equal(fallback, stored)
                        # The fallback and the stored value stack into one read of both prims.
                        both = values_of(["/F", "/S"], name)
                        np.testing.assert_array_equal(both, np.concatenate([fallback, stored]))
                    if name.endswith("_value"):
                        continue
                    # Beside an array of another length, which a table row holds alone, the fallback fills its row.
                    for time in ((), (published,)):
                        beside, alone = (
                            rows(["/F", "/R"], name, *time)[0],
                            rows(["/F"], name, *time)[0],
                        )
                        if (beside.shape, beside.dtype) != (alone.shape, alone.dtype):
                            mismatches.append(f"{name} table {time} beside /R: {beside.shape} {beside.dtype}")
                            continue
                        np.testing.assert_array_equal(beside, alone)
                assert not mismatches, "\n".join(mismatches)
                # Beside prims that store another type, a table column has no type name: the stage lays out each row
                # by its own type, and the published state's rows keep World State's layout, as the fallback does.
                mixed = ["/F", "/S", "/M"]
                assert [row.shape for row in rows(mixed, "float_2")] == [(2, 1)] * 3
                assert [row.shape for row in rows(mixed, "float_2", published)] == [(2,)] * 3
        finally:
            context.close()


def test_schema_fallbacks_have_the_layout_of_stored_values() -> None:
    """Verify a schema fallback of every numeric type reads with the shape and dtype of a stored value, in every read.

    A schema without code is registered only before the process first looks up a schema, so this runs in a fresh one.
    """
    isaacsim_test.run_in_subprocess(__file__, "_read_fallbacks_and_stored_values_of_every_numeric_type", timeout=120)


def test_scalar_velocity_reads_resolve_schema_defaults_after_finalize() -> None:
    """Read authored and unauthored velocities through scalar routing when physics is unavailable."""
    context = make_local_context()
    context.create()
    paths = ["/A", "/B"]
    linear, angular = "physics:velocity", "physics:angularVelocity"
    try:
        for path in paths:
            context.define_prim(path, "Cube")
            context.apply_api(path, "PhysicsRigidBodyAPI")
        context.write("/B", angular, np.array([[0, 0, 180]], dtype=np.float32))
        context.finalize()
        defined = context.read(paths, linear)
        spinning = context.read(paths, angular)
        np.testing.assert_array_equal(defined.numpy(), np.zeros((2, 3)))
        np.testing.assert_allclose(spinning.numpy(), [[0, 0, 0], [0, 0, 180]], rtol=1e-6)
        with pytest.raises(StatusError):
            context.read_batch(paths, [linear, angular])
    finally:
        context.close()


def test_writes_during_a_run_create_unauthored_attributes_with_their_schema_type() -> None:
    """Verify a write during a run of an attribute the stage lacks creates it with the type its schema declares."""
    from concurrent.futures import ThreadPoolExecutor

    from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation

    context = make_local_context()
    context.create_from_string(_LIGHTS_USDA)
    try:
        context.finalize()
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("component", position=1)
            view = simulation.bind_view(SimulationViewContext("component", rate=RationalRate(60)))
            with ThreadPoolExecutor(max_workers=1) as workers:

                def run() -> None:
                    while view.step():
                        pass

                pending = workers.submit(run)
                try:
                    simulation.step(1_000_000)
                    # One row per prim, as the prim classes write a scalar, in float64: the run creates a float,
                    # not an array of one double, and keeps the authored radius a float.
                    paths = ["/World/Unauthored", "/World/Authored"]
                    context.write(paths, "guideRadius", np.array([[5.0], [6.0]]))
                    simulation.step(1_000_000)
                    radii = context.read(paths, "guideRadius").numpy()
                    assert radii.dtype == np.float32
                    assert radii.tolist() == [[5.0], [6.0]]
                    # The extent, which OVStage stores as six doubles, reads as the two float points USD declares, and
                    # is written back as it reads, or as double points.
                    extent = context.read(["/World/Cube"], "extent").numpy()
                    assert (extent.dtype, extent.shape) == (np.float32, (1, 2, 3))
                    assert extent.tolist() == [[[-1, -1, -1], [1, 1, 1]]]
                    context.write(["/World/Cube"], "extent", extent * 2.0)
                    simulation.step(1_000_000)
                    assert context.read(["/World/Cube"], "extent").numpy().tolist() == (extent * 2.0).tolist()
                    context.write(["/World/Cube"], "extent", (extent * 3.0).astype(np.float64))
                    simulation.step(1_000_000)
                    assert context.read(["/World/Cube"], "extent").numpy().tolist() == (extent * 3.0).tolist()
                finally:
                    simulation.stop()
                    pending.result(timeout=5)
    finally:
        context.close()


@pytest.fixture
def engine() -> Iterator[None]:
    """Register a mock engine that resolves no entity type as the active engine, for the duration of a test.

    Physics then serves no attribute, so reads fall back to the OVStage stage as they do over a running engine. Without
    an active engine, such a read stays absent, with physics' PRECONDITION_FAILED message appended.

    Yields:
        Control while the mock engine is registered.

    """
    name = "simulation-context-python-test"
    simulation_id = registration.register_simulation(registration.SimulationBackend(), name)
    assert PhysicsManager.get_instance().switch_physics_engine(name)
    registry = registration.get_registry()
    registry.register_entity_type_resolver(name, lambda paths: [])
    yield
    registry.unregister_entity_type_resolver(name)
    registration.unregister_simulation(simulation_id)


def test_stage_access_during_physics_callback(engine: None) -> None:
    """Access a stage-only attribute while a tensor read owns the engine.

    Args:
        engine: Active mock simulation.
    """
    context = make_local_context()
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def Cube "Cube" {\n double size = 2\n}\n')
    context.finalize()
    name = "simulation-context-python-test"
    paths = ["/Cube"]
    registry = registration.get_registry()

    class View(EntityView):
        def __init__(self, selection: list[str]) -> None:
            super().__init__(selection)
            self.count = len(selection)
            spec = registration.TensorSpecification(shape_hint=[self.count, 1])
            self._register_implementation("masses", registration.ImplementationKind.Get, self._read, spec)

        def _read(self, indices: object, out: object) -> np.ndarray:
            assert context.read(paths, "size").numpy().item() == 2.0
            context.write(paths, "size", np.array([3.0]))
            assert context.read(paths, "size").numpy().item() == 3.0
            # Only physics takes batches, and physics does not serve a stage attribute.
            with pytest.raises(StatusError) as error:
                context.read_batch(paths, ["size"])
            assert error.value.code == StatusCode.NOT_SUPPORTED
            return np.ones((1, 1), dtype=np.float32)

    registry.register_entity(name, "rigid-body", lambda selection, options: View(selection), attributes={"masses"})
    registry.register_entity_type_resolver(name, lambda selection: ["rigid-body"])
    try:
        assert context.read_batch(paths, ["masses"])[0].numpy().item() == 1.0
    finally:
        registry.unregister_entity(name, "rigid-body")
        context.close()


def test_batches_go_to_physics_only(engine: None) -> None:
    """Read and write physics attributes of several prims in batches; batches of stage attributes are refused.

    Args:
        engine: Active mock simulation.
    """
    context = make_local_context()
    context.create_from_string(
        SIMULATION_STAGE_HEADER + 'def Cube "A" {\n double size = 2\n}\ndef Cube "B" {\n double size = 2\n}\n'
    )
    context.finalize()
    name = "simulation-context-python-test"
    registry = registration.get_registry()
    masses = {"/A": 1.0, "/B": 2.0}

    class View(EntityView):
        def __init__(self, selection: list[str]) -> None:
            # The engine lists its rows in path order, whatever order the caller selects them in.
            self.order = sorted(selection)
            super().__init__(self.order, resolved_prim_paths=self.order)
            self.count = len(self.order)
            spec = registration.TensorSpecification(shape_hint=[len(selection), 1])
            self._register_implementation("masses", registration.ImplementationKind.Get, self._get, spec)
            self._register_implementation("masses", registration.ImplementationKind.Set, self._set, spec)

        def _get(self, indices: object, out: object) -> np.ndarray:
            return np.array([[masses[path]] for path in self.order], dtype=np.float32)

        def _set(self, data: object, indices: object) -> None:
            for path, (value,) in zip(self.order, np.from_dlpack(data).tolist(), strict=True):
                masses[path] = value

    registry.register_entity(name, "rigid-body", lambda selection, options: View(selection), attributes={"masses"})
    registry.register_entity_type_resolver(name, lambda selection: ["rigid-body"] * len(selection))
    try:
        (column,) = context.read_batch(["/B", "/A"], ["masses"])
        assert column.numpy().ravel().tolist() == [2.0, 1.0]
        table = context.read_attributes(["/B", "/A"], ["masses"])
        assert table.paths == ["/B", "/A"]
        assert [row.numpy().item() for row in table.columns[0].rows] == [2.0, 1.0]
        context.write_batch([(["/B", "/A"], "masses", np.array([[4.0], [3.0]], dtype=np.float32))])
        assert masses == {"/A": 3.0, "/B": 4.0}

        for call in (
            lambda: context.read_batch(["/A"], ["size"]),
            lambda: context.read_attributes(["/A"], ["masses", "size"]),
            lambda: context.write_batch([(["/A"], "size", np.array([5.0])), (["/B"], "size", np.array([5.0]))]),
            lambda: context.read_batch(["/A"], ["masses"], 0),
        ):
            with pytest.raises(StatusError) as error:
                call()
            assert error.value.code == StatusCode.NOT_SUPPORTED
        assert context.read(["/A", "/B"], "size").numpy().ravel().tolist() == [2.0, 2.0]
        # A batch of one write is that write, which the stage takes.
        context.write_batch([(["/A"], "size", np.array([5.0]))])
        assert context.read("/A", "size").numpy().item() == 5.0
    finally:
        registry.unregister_entity(name, "rigid-body")
        context.close()


def test_a_batch_physics_takes_before_the_first_start_holds_the_values_given_before_the_call_waits(
    engine: None,
) -> None:
    """Hand physics the batch's values as they were when the call began, before the first start of a simulation.

    The batch copies its values before the route and the check of physics can wait; the engine's view is made during
    that check, and here it changes the caller's array, as another thread could while the call waits.

    Args:
        engine: Active mock simulation.
    """
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

    def task(_view) -> Iterator[None]:
        while True:
            yield

    name = "simulation-context-python-test"
    registry = registration.get_registry()
    given = np.array([[4.0], [3.0]], dtype=np.float32)
    taken: list[list[float]] = []

    class View(EntityView):
        def __init__(self, selection: list[str]) -> None:
            self.order = sorted(selection)
            super().__init__(self.order, resolved_prim_paths=self.order)
            self.count = len(self.order)
            spec = registration.TensorSpecification(shape_hint=[len(selection), 1])
            self._register_implementation("masses", registration.ImplementationKind.Get, self._get, spec)
            self._register_implementation("masses", registration.ImplementationKind.Set, self._set, spec)
            given[:] = 99.0

        def _get(self, indices: object, out: object) -> np.ndarray:
            return np.zeros((self.count, 1), dtype=np.float32)

        def _set(self, data: object, indices: object) -> None:
            taken.append(np.from_dlpack(data).ravel().tolist())

    context = make_local_context()
    context.create_from_string(
        SIMULATION_STAGE_HEADER + 'def Cube "A" {\n double size = 2\n}\ndef Cube "B" {\n double size = 2\n}\n'
    )
    context.finalize()
    registry.register_entity(name, "rigid-body", lambda selection, options: View(selection), attributes={"masses"})
    registry.register_entity_type_resolver(name, lambda selection: ["rigid-body"] * len(selection))
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("p", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            context.write_batch([(["/B"], "masses", given[:1]), (["/A"], "masses", given[1:])])
            assert taken == [[3.0, 4.0]]
            # Paused after a step, physics files the batch, which it applies before its next step.
            simulation.step(1_000_000)
            given[:] = [[6.0], [5.0]]
            context.write_batch([(["/B"], "masses", given[:1]), (["/A"], "masses", given[1:])])
            simulation.step(1_000_000)
            simulation.stop()
        assert taken[1:] == [[5.0, 6.0]]
    finally:
        registry.unregister_entity(name, "rigid-body")
        context.close()


def test_schema_rules_make_an_unscoped_catalog_name_engine_data_during_a_run(engine: None) -> None:
    """Refuse during a run an unscoped name that the engine's catalog lists, on a prim its schema rules make an entity.

    Both prims hold the attribute, so without the rules it is their stage attribute; with them, only the prim without
    the schema keeps it.

    Args:
        engine: Active mock simulation.
    """
    from concurrent.futures import ThreadPoolExecutor

    from isaacsim.simulation import (
        RationalRate,
        SimulationState,
        SimulationViewContext,
        make_simulation,
    )

    context = make_local_context()
    context.create_from_string(
        SIMULATION_STAGE_HEADER
        + 'def Cube "Body" (\n    prepend apiSchemas = ["PhysicsRigidBodyAPI"]\n)\n{\n    double velocities = 2\n}\n'
        'def Cube "Plain"\n{\n    double velocities = 3\n}\n'
    )
    context.finalize()
    name = "simulation-context-python-test"
    registry = registration.get_registry()
    registry.register_entity(name, "rigid-body", lambda selection, options: None, attributes={"velocities"})

    def velocities(path: str) -> list[float]:
        return context.read(path, "velocities").numpy().ravel().tolist()

    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("component", position=1)
            view = simulation.bind_view(SimulationViewContext("component", rate=RationalRate(60)))
            with ThreadPoolExecutor(max_workers=1) as workers:

                def run() -> None:
                    while view.step():
                        pass

                pending = workers.submit(run)
                try:
                    simulation.play()
                    assert simulation.state == SimulationState.RUNNING
                    assert velocities("/Body") == [2.0]
                    registry.register_entity_type_resolver(
                        name,
                        lambda paths: [],
                        schema_rules=[("rigid-body", ["PhysicsRigidBodyAPI"])],
                    )
                    with pytest.raises(StatusError) as refused:
                        velocities("/Body")
                    assert refused.value.code == StatusCode.PRECONDITION_FAILED
                    assert dict(refused.value.details).get("simulation_running")
                    assert velocities("/Plain") == [3.0]
                finally:
                    simulation.stop()
                    pending.result(timeout=5)
    finally:
        registry.unregister_entity(name, "rigid-body")
        context.close()


def test_schema_fields_of_unsupported_engine_operations_use_the_stage(
    engine: None,
) -> None:
    """Read and write a rigid-body schema field on the stage when the engine registers its operation as unsupported.

    Args:
        engine: Active mock simulation.
    """
    context = make_local_context()
    context.create_from_string(
        SIMULATION_STAGE_HEADER
        + 'def Cube "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {\n bool physics:rigidBodyEnabled = 0\n}\n'
    )
    context.finalize()
    name = "simulation-context-python-test"
    registry = registration.get_registry()
    unsupported = registration.TensorSpecification(shape_hint=[], supports=False)

    class View(EntityView):
        def __init__(self, selection: list[str]) -> None:
            super().__init__(selection)
            self.count = len(selection)
            self._register_implementation(
                "disable-simulations",
                registration.ImplementationKind.Get,
                lambda indices, out: out,
                unsupported,
            )
            self._register_implementation(
                "disable-simulations",
                registration.ImplementationKind.Set,
                lambda data, indices: None,
                unsupported,
            )

    registry.register_entity(
        name,
        "rigid-body",
        lambda selection, options: View(selection),
        attributes={"disable-simulations"},
    )
    registry.register_entity_type_resolver(name, lambda selection: ["rigid-body"])
    try:
        assert context.read("/A", "physics:rigidBodyEnabled").numpy().ravel().tolist() == [False]
        context.write("/A", "physics:rigidBodyEnabled", True)
        assert context.read("/A", "physics:rigidBodyEnabled").numpy().ravel().tolist() == [True]
    finally:
        registry.unregister_entity(name, "rigid-body")
        context.close()


@pytest.mark.parametrize(
    ("paths", "attribute"),
    [
        pytest.param(["/World/Missing"], "guideRadius", id="missing prim"),
        pytest.param(["/World/Cube"], "missing", id="missing attribute"),
        pytest.param(["/World/Unauthored", "/World/Cube"], "guideRadius", id="prim without the fallback"),
    ],
)
def test_simulating_reads_without_a_value_or_fallback_are_absent(
    engine: None, paths: list[str], attribute: str
) -> None:
    """Verify a simulating read still fails as absent when a prim is missing or has no value nor fallback.

    Args:
        engine: Mock engine supplied by the test fixture.
        paths: Prims to read.
        attribute: Attribute to read.
    """
    context = make_local_context()
    context.create_from_string(_LIGHTS_USDA)
    try:
        context.finalize()
        with pytest.raises(StatusError) as error:
            context.read(paths, attribute)
        assert error.value.code == StatusCode.INVALID_ARGUMENT and "absent" in error.value.details
    finally:
        context.close()


# The joint listed first in USD namespace order, A_Slide, comes second in the engine's tree order.
_TWO_JOINT_ROBOT = (
    SIMULATION_STAGE_HEADER + """def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def PhysicsFixedJoint "RootJoint" {
        rel physics:body1 = </Robot/Base>
    }
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Tip" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsPrismaticJoint "A_Slide" {
        rel physics:body0 = </Robot/Link>
        rel physics:body1 = </Robot/Tip>
        float physics:lowerLimit = -1
        float physics:upperLimit = 1
    }
    def PhysicsRevoluteJoint "Z_Hinge" {
        rel physics:body0 = </Robot/Base>
        rel physics:body1 = </Robot/Link>
        float physics:lowerLimit = -90
        float physics:upperLimit = 90
    }
}
def Xform "Disabled" (prepend apiSchemas = ["PhysicsArticulationRootAPI", "PhysxArticulationAPI"]) {
    bool physxArticulation:articulationEnabled = false
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Arm" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsRevoluteJoint "Hinge" {
        rel physics:body0 = </Disabled/Base>
        rel physics:body1 = </Disabled/Arm>
    }
}
def PhysicsScene "Physics" (prepend apiSchemas = ["PhysxSceneAPI"]) {
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
"""
)

_UNPUBLISHED_TOPOLOGY = (
    "articulation:dof-paths",
    "articulation:dof-types",
    "articulation:joint-paths",
    "articulation:joint-types",
    "articulation:link-paths",
)


def test_articulation_topology_follows_its_provider() -> None:
    """Serve articulation topology from the stage before finalize and refuse unpublished topology once PhysX runs."""
    assert physx.activate()
    with ExitStack() as cleanup:
        context = make_local_context()
        cleanup.callback(context.close)
        context.create_from_string(_TWO_JOINT_ROBOT)
        robot = ["/Robot"]
        assert context.read(robot, "articulation:dof-names") == [["A_Slide", "Z_Hinge"]]
        assert context.read(robot, "articulation:dof-paths") == [["/Robot/A_Slide", "/Robot/Z_Hinge"]]
        assert context.read(robot, "articulation:dof-types") == [["translation", "rotation"]]
        assert context.read(robot, "articulation:joint-types") == [["fixed", "prismatic", "revolute"]]
        for attribute in _UNPUBLISHED_TOPOLOGY:
            context.read(robot, attribute)

        context.finalize()
        physx.set_suppress_readback(False)
        cleanup.callback(physx.set_tensor_device_ordinal, physx.get_tensor_device_ordinal())
        physx.set_tensor_device_ordinal(-1)
        manager = PhysicsManager.get_instance()
        assert manager.switch_physics_engine("physx")
        manager.setup(delta_time=1 / 60)
        cleanup.callback(manager.invalidate)
        assert manager.initialize(context.stage_pointer, context.stage_id)
        manager.step(steps=1)

        names = context.read(robot, "articulation:dof-names")[0]
        assert names == ["Z_Hinge", "A_Slide"]
        assert context.read(robot, "articulation:joint-names") == [["Z_Hinge", "A_Slide"]]
        assert context.read(robot, "articulation:num-dofs").numpy().reshape(-1).tolist() == [2]
        limits = context.read(robot, "articulation:dof-limits").numpy()[0]
        expected = {"Z_Hinge": [-np.pi / 2, np.pi / 2], "A_Slide": [-1.0, 1.0]}
        np.testing.assert_allclose(limits, [expected[name] for name in names], rtol=1e-6)
        for attribute in _UNPUBLISHED_TOPOLOGY:
            # A selection that includes a simulated articulation is refused as a whole.
            for paths in (robot, ["/Disabled", "/Robot"]):
                with pytest.raises(StatusError) as refused:
                    context.read(paths, attribute)
                assert refused.value.code == StatusCode.NOT_SUPPORTED
                assert dict(refused.value.details).get("physics_owned")
            # A batch through the local context goes to physics alone, which refuses it.
            with pytest.raises(StatusError) as batched:
                context.read_batch(robot, [attribute, "articulation:dof-names"])
            assert batched.value.code == StatusCode.NOT_SUPPORTED
        # An articulation that physics does not simulate keeps its stage topology.
        assert context.read(["/Disabled"], "articulation:dof-paths") == [["/Disabled/Hinge"]]
        assert context.read(["/Disabled"], "articulation:dof-types") == [["rotation"]]


_PRIM_OPERATIONS_DURING_MULTI_ARRAY_WRITES = """
import threading
import numpy as np
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend
from isaacsim_test import SIMULATION_STAGE_HEADER

context = LocalContext()
context.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "B"\\n{\\n}\\n')
context.finalize()
other = make_local_context(context.stage_id, Backend.OVSTAGE)
# Enough writes that the stage drops earlier arrays while it is authored.
ROUNDS = 2000


def write_multi_arrays():
    for value in range(ROUNDS):
        other.write("/B", "multi", (np.full((1, 3), value, np.float32), np.full((1, 2), value, np.float32)))


def define_prims():
    for index in range(ROUNDS):
        context.define_prim([f"/N{index}"], "Xform")


threads = [threading.Thread(target=write_multi_arrays), threading.Thread(target=define_prims)]
for thread in threads:
    thread.start()
for thread in threads:
    thread.join()
print("completed")
"""


def test_prim_operations_do_not_deadlock_with_multi_array_writes() -> None:
    """Verify a prim operation and multi-array writes from Python on one stage both finish.

    A write drops earlier Python-owned arrays, whose release needs the interpreter lock, while it authors the stage;
    a prim operation waits for that authoring. A deadlock would hold the lock, so the threads run in a child
    interpreter that the test times out.
    """
    try:
        result = subprocess.run(
            [sys.executable, "-c", _PRIM_OPERATIONS_DURING_MULTI_ARRAY_WRITES],
            capture_output=True,
            text=True,
            timeout=30,
            check=False,
        )
    except subprocess.TimeoutExpired:
        pytest.fail("a prim operation and multi-array writes on one stage deadlocked")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "completed" in result.stdout


_PRIM_EDITS_DURING_RETIRING_WRITES = """
import threading
import numpy as np
from isaacsim.common.exceptions import StatusError
from isaacsim.context.local import LocalContext
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim_test import SIMULATION_STAGE_HEADER

if KIND == "local":
    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Prim"\\n{\\n}\\n')
    context.finalize()
else:
    context = make_usd_context(Backend.OVSTAGE)
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Prim"\\n{\\n}\\n')
stop = threading.Event()


def edit_prims():
    while not stop.is_set():
        try:
            if OPERATION == "remove_prim":
                context.define_prim("/T", "Xform")
                context.remove_prim("/T")
            else:
                context.create_prim_attribute(["/Prim"], "extra", "float")
                context.remove_prim_attribute(["/Prim"], "extra")
        except StatusError:
            pass


editor = threading.Thread(target=edit_prims)
editor.start()
# Each write leaves the stage the only owner of its array; past the retained samples, a write drops the oldest.
for value in range(4000):
    context.write("/Prim", "multi", (np.full((1, 64), value, np.float32),))
stop.set()
editor.join()
context.close()
print("completed")
"""


@pytest.mark.parametrize("operation", ["remove_prim", "remove_prim_attribute"])
@pytest.mark.parametrize("kind", ["local", "usd"])
def test_prim_edits_do_not_deadlock_with_writes_that_drop_python_arrays(kind: str, operation: str) -> None:
    """Verify a removal of a prim or an attribute and multi-array writes from Python on one stage both finish.

    A write drops an earlier Python-owned array, whose release needs the interpreter lock, while it holds the stage's
    write lock, which a removal waits for. A deadlock would hold the interpreter lock, so the threads run in
    a child interpreter that the test times out.

    Args:
        kind: The context that writes and edits: a local context after finalize, or a USD context.
        operation: The removal that races the writes.
    """
    script = f"KIND = {kind!r}\nOPERATION = {operation!r}\n" + _PRIM_EDITS_DURING_RETIRING_WRITES
    try:
        result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=30, check=False)
    except subprocess.TimeoutExpired:
        pytest.fail(f"{operation} and multi-array writes on one stage deadlocked")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "completed" in result.stdout
