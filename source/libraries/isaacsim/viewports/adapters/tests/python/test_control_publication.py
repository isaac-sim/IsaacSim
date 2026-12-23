# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Read publication identities at ordered control activations without a renderer."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import closing
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import numpy as np
import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.frames import frame_metadata_attribute
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.simulation import PythonParticipant, make_simulation
from isaacsim.viewports.adapters import RenderProductSource, Viewport
from isaacsim.viewports.adapters.bindings._bindings import read_publication
from isaacsim_test import SIMULATION_STAGE_HEADER

_OUTPUT_USDA = (
    SIMULATION_STAGE_HEADER + 'def RenderVar "Color" {\n string sourceName = "LdrColor"\n}\n'
    'def RenderProduct "Product" {\n rel orderedVars = [</Color>]\n int2 resolution = (4, 3)\n}\n'
)


@pytest.fixture
def publication_stage() -> Iterator[UsdContext]:
    """Create render output prims for publication metadata tests.

    Yields:
        Created stage with one render variable and product.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_OUTPUT_USDA)
    try:
        yield stage
    finally:
        stage.close()


def test_publication_read_requires_native_reader(publication_stage: UsdContext) -> None:
    """Read identities only through native simulation readers, never by calling a Python reader.

    Args:
        publication_stage: Stage containing the render output prims.
    """
    metadata = np.asarray([[7, 0, 23, 0]], dtype=np.uint64)
    publication_stage.write("/Color", frame_metadata_attribute("/Product"), (metadata,))
    with Viewport(RenderProductSource(publication_stage, "/Product", render_var="/Color")) as viewport:
        assert viewport.read_publication() == (7, 23)
        assert viewport.read_capture_id() == 23
        python_read = Mock(side_effect=AssertionError("Publication reads must not call Python readers"))
        with pytest.raises(TypeError):
            viewport.read_publication(context=SimpleNamespace(read=python_read))
        python_read.assert_not_called()


@pytest.mark.parametrize("malformation", ["shape", "dtype", "extra_array", "scalar"])
def test_publication_read_rejects_malformed_metadata(publication_stage: UsdContext, malformation: str) -> None:
    """Reject invalid metadata shape, element type and container contents.

    Args:
        publication_stage: Stage containing the render output prims.
        malformation: Invalid metadata representation to publish.
    """
    attribute = frame_metadata_attribute("/Product")
    if malformation == "scalar":
        publication_stage.create_prim_attribute("/Color", attribute, "double")
        publication_stage.write("/Color", attribute, 1.0)
    else:
        shape = (1, 3) if malformation == "shape" else (1, 4)
        dtype = np.float64 if malformation == "dtype" else np.uint64
        metadata = np.zeros(shape, dtype=dtype)
        arrays = (metadata, metadata) if malformation == "extra_array" else (metadata,)
        publication_stage.write("/Color", attribute, arrays)
    with Viewport(RenderProductSource(publication_stage, "/Product", render_var="/Color")) as viewport:
        with pytest.raises(ValueError, match="metadata"):
            viewport.read_publication()


def test_publication_read_preserves_nonmissing_errors(publication_stage: UsdContext) -> None:
    """Distinguish an uncreated stage from absent publication data.

    Args:
        publication_stage: Stage containing the render output prims.
    """
    assert read_publication(publication_stage, "/Missing", frame_metadata_attribute("/Product")) == (0, 0)
    uncreated = make_usd_context(Backend.OVSTAGE)
    with pytest.raises(StatusError) as failure:
        read_publication(uncreated, "/Color", frame_metadata_attribute("/Product"))
    assert failure.value.code == StatusCode.PRECONDITION_FAILED


@pytest.mark.parametrize("replace_generation", [False, True])
def test_control_reads_previous_publication_through_active_view(replace_generation: bool) -> None:
    """Observe completed metadata, including reused capture ordinals after producer replacement.

    Args:
        replace_generation: Whether the producer changes generation while reusing its capture ordinal.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_OUTPUT_USDA)
    seen = []
    publications = []
    try:
        with (
            make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            with Viewport(RenderProductSource(context, "/Product", render_var="/Color")) as viewport:
                # Before the first publication, the source reports two zeros.
                assert viewport.read_publication() == (0, 0)

                def control(view: Any) -> Iterator[None]:
                    while True:
                        seen.append(viewport.read_capture_id(context=view))
                        publications.append(viewport.read_publication(context=view))
                        yield

                def publish(view: Any) -> Iterator[None]:
                    capture = 0
                    while True:
                        capture += 1
                        generation = stage.stage_id + capture - 1 if replace_generation else stage.stage_id
                        ordinal = 1 if replace_generation else capture
                        metadata = np.asarray([[generation, 0, ordinal, view.current_time]], dtype=np.uint64)
                        view.write("/Color", frame_metadata_attribute("/Product"), (metadata,))
                        yield

                simulation.attach_participant("control", PythonParticipant(control), position=1)
                simulation.attach_participant("producer", PythonParticipant(publish), position=2)
                simulation.step(1)
                assert seen == [0]
                assert publications == [(0, 0)]
                assert viewport.read_capture_id() == 1
                assert viewport.read_publication() == (stage.stage_id, 1)
                simulation.step(16_666_667)
                assert seen == [0, 1]
                assert publications == [(0, 0), (stage.stage_id, 1)]
                expected = (stage.stage_id + 1, 1) if replace_generation else (stage.stage_id, 2)
                assert viewport.read_capture_id() == expected[1]
                assert viewport.read_publication() == expected
                simulation.step(16_666_667)
                assert publications[-1] == expected
    finally:
        stage.close()
