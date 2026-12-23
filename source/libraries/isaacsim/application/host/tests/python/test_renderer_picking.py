# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Renderer picking queues requests for the renderer participant and reads its answers."""

import sys
from concurrent.futures import Future
from contextlib import contextmanager
from types import ModuleType, SimpleNamespace
from typing import Any

import pytest
from isaacsim.application.host.impl.picking import PickSupersededError
from isaacsim.application.host.impl.renderer_picking import RendererPicker, maximum_hits


@pytest.mark.parametrize("value", [0, 4097, True, 1.5, "8", None])
def test_maximum_hits_rejects_values_outside_the_supported_range(value: Any) -> None:
    """Hit limits must be integers between 1 and 4096."""
    with pytest.raises(ValueError, match="maximum_hits"):
        maximum_hits({"maximum_hits": value})


@pytest.mark.parametrize(("body", "expected"), [({}, 32), ({"maximum_hits": 1}, 1), ({"maximum_hits": 4096}, 4096)])
def test_maximum_hits_accepts_the_supported_range(body: dict, expected: int) -> None:
    """The default limit is 32 and both range bounds are accepted."""
    assert maximum_hits(body) == expected


class _World:
    """Record pick commands and complete each at owner time 42."""

    def __init__(self) -> None:
        self.local_context = "local_context"
        self.submitted: list[tuple[str, str, Any]] = []
        self.commands = SimpleNamespace(submit=self._submit)

    def _submit(self, product: str, attribute: str, apply: Any) -> Future:
        self.submitted.append((product, attribute, apply))
        future: Future = Future()
        future.set_result(42)
        return future


@pytest.fixture
def manager(monkeypatch: pytest.MonkeyPatch) -> SimpleNamespace:
    """Install a fake renderer participant binding that answers the id of the last request.

    Args:
        monkeypatch: Scoped module replacement.

    Returns:
        Submitted requests and the answer callback the fake binding reads.
    """
    state = SimpleNamespace(requests=[], answer=None)
    module = ModuleType("isaacsim.rendering.manager")
    module.PICK_REQUEST_ATTRIBUTE = "pick:request"
    module.PickRequest = lambda *args: args
    module.request_pick = lambda view_data, product, request: state.requests.append((view_data, product, request))
    module.read_pick = lambda data, product: state.answer(data, product)
    monkeypatch.setitem(sys.modules, "isaacsim.rendering.manager", module)
    return state


def _host(world: _World, *, generation_after: int = 3) -> SimpleNamespace:
    """Build a host whose generation changes to ``generation_after`` once the pick time is awaited."""

    @contextmanager
    def reading():
        yield world

    progress = SimpleNamespace(generation=3, sim_time_ns=900)

    def wait_for_time(time_ns: int, generation: int, timeout: float) -> SimpleNamespace:
        wait_for_time.calls.append((time_ns, generation, timeout))
        progress.generation = generation_after
        return progress

    wait_for_time.calls = []
    return SimpleNamespace(reading=reading, progress=progress, wait_for_time=wait_for_time)


def test_pick_submits_a_region_request_and_returns_the_answer(manager: SimpleNamespace) -> None:
    """A region pick is queued on the product, awaited, and answered with truncated shared hit records."""
    world = _World()
    # The pick is read from the world's context over the runtime stage.
    hits = ["/A", "/B", "/C"]
    manager.answer = lambda data, product: SimpleNamespace(id=1, paths=hits if data == "local_context" else [])
    host = _host(world)
    picker = RendererPicker()
    body = {"left": 0.1, "top": 0.2, "right": 0.3, "bottom": 0.4, "maximum_hits": 2, "generation": 3}
    result = picker.pick(host, "/Product", body)
    assert result["hits"] == [{"object_id": "/A", "prim_path": "/A"}, {"object_id": "/B", "prim_path": "/B"}]
    assert (result["total_hit_count"], result["truncated"], result["pick_id"], result["sim_time_ns"]) == (
        3,
        True,
        1,
        900,
    )
    assert host.wait_for_time.calls == [(42, 3, 5.0)]
    product, attribute, apply = world.submitted[0]
    assert (product, attribute) == ("/Product", "pick:request")
    apply("view-data")
    assert manager.requests == [("view-data", "/Product", (1, 0.1, 0.2, 0.3, 0.4))]


@pytest.mark.parametrize(
    ("body", "product", "error", "message"),
    [
        ({"x": 0.5, "y": 0.5, "capture": {"capture_id": 1}}, "/Product", NotImplementedError, "historical captures"),
        ({"x": 0.5, "y": 0.5}, None, ValueError, "no supported render output"),
        ({"x": 0.5, "y": 0.5, "maximum_hits": 0}, "/Product", ValueError, "maximum_hits"),
        ({"left": 0.5, "top": 0.5, "right": 0.1, "bottom": 0.9}, "/Product", ValueError, "nonempty"),
        ({"x": 0.5, "y": 0.5, "generation": 1}, "/Product", PickSupersededError, "Scene changed since"),
    ],
    ids=["capture", "no-product", "bad-maximum", "empty-region", "stale-generation"],
)
def test_pick_rejects_requests_before_submitting(
    manager: SimpleNamespace, body: dict, product: str | None, error: type[Exception], message: str
) -> None:
    """Unsupported, malformed and stale requests never reach the renderer's command queue."""
    world = _World()
    with pytest.raises(error, match=message):
        RendererPicker().pick(_host(world), product, body)
    assert world.submitted == []


def test_pick_reports_a_scene_replaced_while_waiting(manager: SimpleNamespace) -> None:
    """A world rebuilt between submitting and reading the pick is reported as superseded."""
    world = _World()
    manager.answer = lambda data, product: pytest.fail("The replaced world must not be read")
    with pytest.raises(PickSupersededError, match="while picking"):
        RendererPicker().pick(_host(world, generation_after=4), "/Product", {"x": 0.5, "y": 0.5})


def test_pick_reports_a_request_answered_by_a_newer_pick(manager: SimpleNamespace) -> None:
    """An answer carrying another request's id means this request was superseded."""
    world = _World()
    manager.answer = lambda data, product: SimpleNamespace(id=2, paths=["/A"])
    with pytest.raises(PickSupersededError, match="pick 1 was superseded by pick 2"):
        RendererPicker().pick(_host(world), "/Product", {"x": 0.5, "y": 0.5})


@pytest.mark.parametrize("edge", ["left", "top", "right", "bottom"])
def test_a_point_picker_rejects_regions_before_submitting(manager: SimpleNamespace, edge: str) -> None:
    """A picker for a library that answers points only reports so and rejects every region request."""
    world = _World()
    picker = RendererPicker(regions=False)
    assert (picker.capabilities["region"], picker.capabilities["multiple_hits"]) == (False, False)
    body = {"x": 0.5, "y": 0.5, edge: 0.1}
    with pytest.raises(NotImplementedError, match="point picking"):
        picker.pick(_host(world), "/Product", body)
    assert world.submitted == []


def test_a_point_picker_submits_a_point_as_a_small_region(manager: SimpleNamespace) -> None:
    """A point pick of a point-only library is queued around the point and answered like any other."""
    world = _World()
    manager.answer = lambda data, product: SimpleNamespace(id=1, paths=["/Cube"])
    result = RendererPicker(regions=False).pick(_host(world), "/Product", {"x": 0.5, "y": 0.5})
    assert [hit["prim_path"] for hit in result["hits"]] == ["/Cube"]
    world.submitted[0][2]("view-data")
    left, top, right, bottom = manager.requests[0][2][1:]
    assert left < 0.5 < right and top < 0.5 < bottom


@pytest.mark.parametrize(
    ("x", "y"),
    [(0.5, 0.5), (0.001, 0.5), (0.0, 1.0), (0.999, 0.002), (1.0, 0.0)],
    ids=["center", "near-left", "bottom-left-corner", "near-top-right", "top-right-corner"],
)
def test_a_point_picker_centers_its_region_on_the_click(manager: SimpleNamespace, x: float, y: float) -> None:
    """A point-only library picks at the region's center, so the region stays centered on the click at the edges."""
    world = _World()
    manager.answer = lambda data, product: SimpleNamespace(id=1, paths=[])
    RendererPicker(regions=False).pick(_host(world), "/Product", {"x": x, "y": y})
    world.submitted[0][2]("view-data")
    left, top, right, bottom = manager.requests[0][2][1:]
    assert 0.0 <= left < right <= 1.0 and 0.0 <= top < bottom <= 1.0
    assert (left + right) / 2 == pytest.approx(x, abs=1e-6)
    assert (top + bottom) / 2 == pytest.approx(y, abs=1e-6)


def test_a_region_picker_slides_its_region_at_the_edges(manager: SimpleNamespace) -> None:
    """A library that answers every prim in a region keeps the full-size region at the edge."""
    world = _World()
    manager.answer = lambda data, product: SimpleNamespace(id=1, paths=[])
    RendererPicker().pick(_host(world), "/Product", {"x": 0.0, "y": 0.5, "tolerance": 0.01})
    world.submitted[0][2]("view-data")
    left, _, right, _ = manager.requests[0][2][1:]
    assert (left, right) == pytest.approx((0.0, 0.02))
