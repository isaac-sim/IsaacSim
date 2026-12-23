# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Editing routes: selection inspection, gesture validation, authored and live commands, exports, and receipts."""

from __future__ import annotations

from collections.abc import Iterator
from concurrent.futures import Future
from contextlib import contextmanager, nullcontext
from http import HTTPStatus
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from fakes import world_double
from isaacsim.application.host.impl.editing_routes import EditingRoutes
from isaacsim.application.host.impl.transport import ServiceError


class InlineWorker:
    """Run each submitted command immediately against a fake view, like one scene activation."""

    def __init__(self) -> None:
        from isaacsim.viewports.visualizers import CommandLedger

        self.ledger = CommandLedger()
        self.submissions: list[tuple[str, tuple[str, ...]]] = []

    def submit_command(
        self,
        command_id: str,
        signature: str,
        columns: tuple[str, ...],
        apply: Any,
        *,
        fail_closed: bool = True,
        validate: Any = None,
        capture_result: bool = False,
    ) -> Future:
        """Validate and apply the command, resolving the retained receipt.

        Args:
            command_id: Stable command identifier.
            signature: Canonical command payload.
            columns: Attribute columns reserved by the command.
            apply: Callback executed with the view.
            fail_closed: Unused by the fake.
            validate: Optional precondition callback.
            capture_result: Whether the receipt carries the callback result.

        Returns:
            The retained receipt future.
        """
        self.submissions.append((command_id, columns))
        future, first = self.ledger.reserve(command_id, signature)
        if not first:
            return future
        view = SimpleNamespace(current_time=42)
        try:
            if validate is not None:
                validate(view)
            result = apply(view)
        except Exception as error:  # noqa: BLE001 - mirror the worker: failures resolve the receipt
            future.set_exception(error)
        else:
            future.set_result(result if capture_result else 42)
        return future


def make_host(run_state: str = "playing", *, stage_writes: bool = True, generation: int = 7) -> SimpleNamespace:
    """Build a host whose world is supplied per test.

    Args:
        run_state: Simulation run state value.
        stage_writes: Whether the host allows stage writes.
        generation: Current scene generation.

    Returns:
        Host namespace; assign ``host.world`` to choose the world.
    """
    host = SimpleNamespace(_stage_writes=stage_writes, world=world_double())
    host.simulation = SimpleNamespace(
        reading=lambda **kwargs: nullcontext(host.world),
        progress=SimpleNamespace(generation=generation),
        run_state=SimpleNamespace(value=run_state),
    )
    return host


def make_request(body: dict[str, Any] | None = None, **params: Any) -> SimpleNamespace:
    """Build a request with a JSON body and query parameters.

    Args:
        body: JSON body returned by ``request.json()``.
        **params: Query parameter values returned by ``request.param``.

    Returns:
        Request namespace owned by session ``owner``.
    """
    return SimpleNamespace(
        json=lambda: body,
        param=lambda name, default=None: params.get(name, default),
        session=SimpleNamespace(session_id="owner"),
    )


def live_body(**overrides: Any) -> dict[str, Any]:
    """Build a valid live gesture body.

    Args:
        **overrides: Fields replacing or extending the defaults.

    Returns:
        Gesture body.
    """
    body = {
        "action": "begin",
        "command_id": "command",
        "gesture": "drag",
        "paths": ["/Cube"],
        "generation": 7,
        "sequence": 0,
        "at_ns": None,
    }
    body.update(overrides)
    return body


def rejected(host: Any, body: dict[str, Any]) -> ServiceError:
    """Submit a gesture expected to be rejected.

    Args:
        host: Host serving the route.
        body: Gesture body.

    Returns:
        The raised service error.
    """
    with pytest.raises(ServiceError) as caught:
        EditingRoutes(host).submit(make_request(body))
    return caught.value


@pytest.mark.parametrize("selected", [[], ["/A"], ["/A", "/B"]])
def test_selection_capabilities_have_one_complete_shape(selected: list[str]) -> None:
    """Empty, single and multiple selections report explicit fields without scalar fallbacks."""
    frame = {"paths": selected, "roots": selected, "pivot_key": "pivot"}
    world = world_double(authoring=SimpleNamespace(selection_frame=lambda paths: frame))
    host = SimpleNamespace(
        _stage_writes=True,
        simulation=SimpleNamespace(
            reading=lambda **kwargs: nullcontext(world),
            progress=SimpleNamespace(generation=7),
            run_state=SimpleNamespace(value="stopped"),
        ),
    )
    result = EditingRoutes(host).inspect(SimpleNamespace(params=lambda name: selected))
    assert result["paths"] == result["roots"] == selected
    assert result["pivot_key"] == ("pivot" if selected else None)
    assert result["world_matrix"] is None
    assert result["transform"] is bool(selected)
    assert result["live"] is False


@pytest.mark.parametrize("run_state", ["stopped", "playing", "paused"])
@pytest.mark.parametrize("allowed", [False, True])
@pytest.mark.parametrize(
    ("authoring_state", "selection_reason"),
    [
        ("ready", ""),
        ("missing", "Selection transforms require a scene authoring session"),
        ("invalid", "Selected prim no longer exists"),
    ],
)
def test_read_only_restriction_precedes_selection_reasons(
    run_state: str, allowed: bool, authoring_state: str, selection_reason: str
) -> None:
    """Keep host restrictions authoritative while writable hosts explain selection failures."""
    selected = ["/A", "/B"]

    def selection_frame(paths: list[str]) -> dict[str, Any]:
        """Describe a valid selection or report its failure."""
        if authoring_state == "invalid":
            raise ValueError(selection_reason)
        return {"paths": paths, "roots": paths, "pivot_key": "pivot"}

    world = world_double(
        authoring=None if authoring_state == "missing" else SimpleNamespace(selection_frame=selection_frame)
    )
    host = SimpleNamespace(
        _stage_writes=allowed,
        simulation=SimpleNamespace(
            reading=lambda **kwargs: nullcontext(world),
            progress=SimpleNamespace(generation=7),
            run_state=SimpleNamespace(value=run_state),
        ),
    )
    result = EditingRoutes(host).inspect(SimpleNamespace(params=lambda name: selected))
    if not allowed:
        expected = "This host serves the stage read-only"
    elif selection_reason:
        expected = selection_reason
    elif run_state == "stopped":
        expected = "Drag a handle to author the starting pose; Escape cancels"
    else:
        expected = "Every effective selection member must be an independent dynamic body"
    assert result["reason"] == expected
    assert result["transform"] is (allowed and run_state == "stopped" and authoring_state == "ready")
    assert result["live"] is False
    assert result["roots"] == (selected if authoring_state == "ready" else [])
    if not allowed:
        assert result["authoring"] is False


def test_world_matrix_is_reported_for_a_live_selected_body() -> None:
    """A live selected body includes its stage matrix flattened row-major for inspection."""
    matrix = np.arange(16, dtype=float).reshape(4, 4)
    frame = {"paths": ["/Cube"], "roots": ["/Cube"], "pivot_key": "pivot"}
    host = make_host("playing")
    host.stage = SimpleNamespace(world_matrix=lambda world, path: matrix)
    host.world = world_double(
        manipulation=SimpleNamespace(backend=SimpleNamespace(paths=("/Cube",))),
        authoring=SimpleNamespace(selection_frame=lambda paths: frame),
    )
    result = EditingRoutes(host).inspect(SimpleNamespace(params=lambda name: ["/Cube"]))
    assert result["live"] is True
    assert result["world_matrix"] == matrix.reshape(-1).tolist()


@pytest.mark.parametrize(
    ("body", "message"),
    [
        ({"action": "move"}, "Expected begin, update"),
        ({"command_id": ""}, "command_id must be a nonempty identifier"),
        ({"gesture": "g" * 65}, "gesture must be a nonempty identifier"),
        ({"paths": "/A"}, "Group paths must be a list"),
        ({"paths": [3]}, "Group paths must be a list"),
        ({"paths": []}, "between 1 and 128 prim paths"),
        ({"paths": ["/A"], "space": "Screen"}, "space must be Local or World"),
        ({"paths": ["Cube"]}, "absolute prim paths"),
        ({"generation": True}, "Integer generation and nonnegative sequence"),
        ({"sequence": -1}, "Integer generation and nonnegative sequence"),
        ({"at_ns": 5}, "at_ns: null"),
        ({"action": "update", "scale": [1, 1, 1]}, "Live scaling is unsupported"),
        (
            {"action": "update", "scale": [0, 1, 1], "authoring": True},
            "three finite factors",
        ),
        ({"generation": 6}, "The scene generation changed"),
        ({"authoring": "yes"}, "authoring must be a boolean"),
        ({"authoring": True}, "requires a stopped simulation"),
    ],
)
def test_malformed_gestures_are_rejected_before_any_command_is_queued(body: dict[str, Any], message: str) -> None:
    """Every malformed gesture field yields a 409 manipulation_rejected naming the field."""
    host = make_host("playing")
    host.world = world_double(manipulation=object(), manipulation_worker=InlineWorker())
    error = rejected(host, live_body(**body))
    assert error.status == HTTPStatus.CONFLICT
    assert error.code == "manipulation_rejected"
    assert message in error.message
    assert host.world.manipulation_worker.submissions == []


def test_gesture_without_paths_is_rejected() -> None:
    """A gesture names the prims it transforms as a list, also for one prim."""
    host = make_host("playing")
    body = live_body(path="/Cube")
    del body["paths"]
    assert "paths is required" in rejected(host, body).message


def test_gesture_without_at_ns_is_rejected() -> None:
    """A gesture must state the earliest-activation time explicitly rather than omit it."""
    host = make_host("playing")
    body = live_body()
    del body["at_ns"]
    assert "at_ns: null" in rejected(host, body).message


def test_gestures_are_rejected_on_a_read_only_host() -> None:
    """A read-only host refuses every gesture before looking at the body."""
    error = rejected(make_host(stage_writes=False), live_body(action="bogus"))
    assert error.message == "This host serves the stage read-only"


@pytest.mark.parametrize(
    ("run_state", "world", "authoring", "message"),
    [
        (
            "stopped",
            world_double(manipulation=object()),
            False,
            "stopped edits are authored separately",
        ),
        (
            "stopped",
            world_double(authoring=object()),
            True,
            "no authoring transform capability",
        ),
        ("playing", world_double(), False, "no live manipulation capability"),
    ],
)
def test_missing_world_capabilities_reject_the_gesture(
    run_state: str, world: SimpleNamespace, authoring: bool, message: str
) -> None:
    """A world lacking the requested editing capability refuses with an explanatory conflict."""
    host = make_host(run_state)
    host.world = world
    assert message in rejected(host, live_body(authoring=authoring)).message


def test_update_with_an_invalid_pose_is_rejected() -> None:
    """An update carrying a malformed position is refused before any command is queued."""
    host = make_host("playing")
    host.world = world_double(manipulation=object(), manipulation_worker=InlineWorker())
    error = rejected(
        host,
        live_body(action="update", position=[1.0, 2.0], orientation=[0.0, 0.0, 0.0, 1.0]),
    )
    assert error.code == "manipulation_rejected"
    assert host.world.manipulation_worker.submissions == []


@pytest.mark.parametrize("completion", ["applied", "failed", "pending"])
def test_inline_gesture_receipt_releases_world_gate(completion: Any) -> None:
    """Verify inline gesture receipt releases world gate.

    Args:
        completion: Test fixture or input value.
    """
    held = False

    class Receipt(Future):
        """Provide Receipt for the test."""

        def result(self, timeout: float | None = None) -> Any:
            """Provide result for the test.

            Args:
                timeout: Test fixture or input value.

            Returns:
                Value supplied by the test helper.
            """
            assert not held
            assert timeout == 0.05
            return super().result(timeout=timeout)

    future = Receipt()
    if completion == "applied":
        future.set_result({"position": [1, 2, 3], "activation_time_ns": "42"})
    elif completion == "failed":
        future.set_exception(ValueError("Scene changed"))
    submissions = []

    def submit(*args: Any, **kwargs: Any) -> Any:
        """Provide submit for the test.

        Args:
            *args: Positional test inputs.
            **kwargs: Keyword test inputs.

        Returns:
            Value supplied by the test helper.
        """
        submissions.append(args)
        return future

    world = world_double(
        manipulation=object(),
        manipulation_worker=SimpleNamespace(submit_command=submit),
    )

    @contextmanager
    def reading(*, wait: bool) -> Iterator[Any]:
        """Provide reading for the test.

        Args:
            wait: Test fixture or input value.

        Yields:
            The initialized test fixture.
        """
        nonlocal held
        assert wait is False
        held = True
        try:
            yield world
        finally:
            held = False

    simulation = SimpleNamespace(
        reading=reading,
        progress=SimpleNamespace(generation=7),
        run_state=SimpleNamespace(value="playing"),
    )
    host = SimpleNamespace(_stage_writes=True, simulation=simulation)
    body = {
        "action": "begin",
        "command_id": "command",
        "gesture": "drag",
        "paths": ["/Cube"],
        "generation": 7,
        "sequence": 0,
        "at_ns": None,
    }
    request = SimpleNamespace(json=lambda: body, session=SimpleNamespace(session_id="owner"))
    result, status = EditingRoutes(host).submit(request)
    assert len(submissions) == 1
    if completion == "pending":
        assert status == HTTPStatus.ACCEPTED
        assert result["command_id"] == "command"
        assert not future.cancelled()
    else:
        assert status == HTTPStatus.OK
        assert result["state"] == completion
        if completion == "applied":
            assert result["position"] == [1, 2, 3]
        else:
            assert result["error"] == "Scene changed"


def test_authored_transform_publishes_through_the_stopped_command_queue() -> None:
    """A stopped authored gesture publishes its pose and applies with the activation receipt."""
    published: list[tuple[Any, str, Any]] = []
    transforms: list[tuple[str, dict[str, Any]]] = []

    def transform(owner: str, body: dict[str, Any], *, apply: Any) -> dict[str, Any]:
        """Record the gesture and publish a local pose."""
        transforms.append((owner, body))
        apply(body["path"], [1.0, 2.0, 3.0])
        return {"position": [1.0, 2.0, 3.0]}

    worker = InlineWorker()
    host = make_host("stopped")
    host.world = world_double(
        authoring=SimpleNamespace(transform=transform),
        authoring_sync=SimpleNamespace(
            publish_transform=lambda view, path, local: published.append((view, path, local))
        ),
        commands=worker,
        sim_time_ns=9,
    )
    body = live_body(authoring=True)
    result, status = EditingRoutes(host).submit(make_request(body))
    assert status == HTTPStatus.OK
    assert result["state"] == "applied"
    assert result["position"] == [1.0, 2.0, 3.0]
    assert result["activation_time_ns"] == "42" and result["sim_time_ns"] == "9"
    assert transforms == [("owner", body)]
    assert [(path, local) for _, path, local in published] == [("/Cube", [1.0, 2.0, 3.0])]
    assert worker.submissions[0][1] == (
        "omni:xform",
        "omni:resetXformStack",
        "xformOpOrder",
        "xformOp:transform",
    )


def test_failed_transform_publication_fails_the_simulation_and_reports_the_receipt() -> None:
    """A partial runtime write fails the simulation and the failure is the command receipt."""
    failures: list[str] = []

    def publish(view: Any, path: str, local: Any) -> None:
        """Refuse the publication."""
        raise RuntimeError("fabric refused")

    def transform(owner: str, body: dict[str, Any], *, apply: Any) -> dict[str, Any]:
        """Publish a pose through the callback."""
        apply(body["path"], None)
        return {}

    host = make_host("stopped")
    host.world = world_double(
        authoring=SimpleNamespace(transform=transform),
        authoring_sync=SimpleNamespace(publish_transform=publish),
        commands=InlineWorker(),
        simulation=SimpleNamespace(fail=failures.append),
        sim_time_ns=0,
    )
    result, status = EditingRoutes(host).submit(make_request(live_body(authoring=True)))
    assert status == HTTPStatus.OK
    assert result == {"state": "failed", "error": "fabric refused"}
    assert failures == ["Transform publication failed; reset required: fabric refused"]


def test_state_change_before_activation_rejects_the_queued_gesture() -> None:
    """Play pressed between validation and activation turns the queued edit into a failed receipt."""
    host = make_host("stopped")

    class Racing(InlineWorker):
        """Flip the run state just before the activation applies."""

        def submit_command(self, *args: Any, **kwargs: Any) -> Future:
            """Start playing, then run the command.

            Args:
                *args: Positional command arguments.
                **kwargs: Keyword command arguments.

            Returns:
                The retained receipt future.
            """
            host.simulation.run_state.value = "playing"
            return super().submit_command(*args, **kwargs)

    host.world = world_double(
        authoring=SimpleNamespace(transform=lambda *args, **kwargs: {}),
        authoring_sync=object(),
        commands=Racing(),
        sim_time_ns=0,
    )
    result, status = EditingRoutes(host).submit(make_request(live_body(authoring=True)))
    assert status == HTTPStatus.OK
    assert result == {
        "state": "failed",
        "error": "Simulation state changed before the transform applied",
    }


def test_live_gesture_applies_through_the_manipulation_worker() -> None:
    """A live gesture applies its pose with the owner and reports activation and simulation times."""
    applied: list[tuple[str, dict[str, Any]]] = []

    def apply(owner: str, body: dict[str, Any], view: Any) -> dict[str, Any]:
        """Record the live pose."""
        applied.append((owner, body))
        return {"position": [0.0, 0.0, 1.0]}

    worker = InlineWorker()
    host = make_host("playing")
    host.world = world_double(
        manipulation=SimpleNamespace(apply=apply),
        manipulation_worker=worker,
        sim_time_ns=5,
    )
    result, status = EditingRoutes(host).submit(make_request(live_body(paths=["/A", "/B"], space="World")))
    assert status == HTTPStatus.OK
    assert result["state"] == "applied" and result["position"] == [0.0, 0.0, 1.0]
    assert result["activation_time_ns"] == "42" and result["sim_time_ns"] == "5"
    assert applied[0][0] == "owner"
    assert applied[0][1]["paths"] == ["/A", "/B"] and applied[0][1]["path"] == "/B"
    assert worker.submissions[0][1] == ("live-pose",)


@pytest.mark.parametrize(("running", "scheduled"), [(True, "next_step"), (False, "on_resume")])
def test_live_receipts_say_when_physics_applies_the_pose(running: bool, scheduled: str) -> None:
    """The inline and the polled receipt of a live gesture both say when physics applies its pose."""
    worker = InlineWorker()
    host = make_host("playing" if running else "paused")
    host.world = world_double(
        manipulation=SimpleNamespace(apply=lambda owner, body, view: {"position": [1, 2, 3]}),
        manipulation_worker=worker,
        running=running,
        sim_time_ns=0,
    )
    routes = EditingRoutes(host)
    inline, _ = routes.submit(make_request(live_body()))
    polled = routes.receipt(make_request(generation="7", id="command"))
    assert inline["scheduled"] == polled["scheduled"] == scheduled


def test_receipt_reports_unknown_for_another_generation_or_missing_worker() -> None:
    """A receipt from a stale generation or a world without a manipulation worker is unknown."""
    host = make_host(generation=7)
    host.world = world_double(commands=InlineWorker())
    routes = EditingRoutes(host)
    assert routes.receipt(make_request(generation="6", id="c")) == {"state": "unknown"}
    assert routes.receipt(make_request(generation="7", id="c")) == {"state": "unknown"}
    assert routes.receipt(make_request(generation="7", id="c", authoring="true")) == {"state": "unknown"}


def test_receipt_flattens_the_result_and_is_scoped_to_the_owner() -> None:
    """An applied receipt merges its result fields and is invisible to other owners."""
    worker = InlineWorker()
    host = make_host("playing")
    host.world = world_double(
        manipulation=SimpleNamespace(apply=lambda owner, body, view: {"position": [1, 2, 3]}),
        manipulation_worker=worker,
        sim_time_ns=0,
    )
    routes = EditingRoutes(host)
    routes.submit(make_request(live_body()))
    receipt = routes.receipt(make_request(generation="7", id="command"))
    assert receipt["state"] == "applied" and receipt["position"] == [1, 2, 3]
    assert "result" not in receipt
    other = make_request(generation="7", id="command")
    other.session = SimpleNamespace(session_id="intruder")
    assert routes.receipt(other) == {"state": "unknown"}


def export_host(
    run_state: str = "stopped", *, require_idle: Any = None
) -> tuple[SimpleNamespace, list[str], InlineWorker]:
    """Build a host whose world can export an authored layer.

    Args:
        run_state: Simulation run state value.
        require_idle: Optional callable replacing the idle check.

    Returns:
        Host, the list of exported paths, and the command worker.
    """
    exported: list[str] = []
    worker = InlineWorker()
    host = make_host(run_state)
    host.world = world_double(
        authoring=SimpleNamespace(require_idle=require_idle or (lambda: None), export=exported.append),
        commands=worker,
    )
    return host, exported, worker


def save_body(**overrides: Any) -> dict[str, Any]:
    """Build a valid export request body.

    Args:
        **overrides: Fields replacing or extending the defaults.

    Returns:
        Export body.
    """
    body = {
        "command_id": "save-1",
        "action": "save",
        "generation": 7,
        "at_ns": None,
        "path": "/tmp/out.usd",
    }
    body.update(overrides)
    return body


@pytest.mark.parametrize(
    ("overrides", "code"),
    [
        ({"command_id": ""}, "bad_command"),
        ({"command_id": 5}, "bad_command"),
        ({"at_ns": 1}, "bad_time"),
        ({"action": "load"}, "bad_action"),
        ({"generation": "7"}, "bad_generation"),
    ],
)
def test_malformed_export_requests_return_bad_request(overrides: dict[str, Any], code: str) -> None:
    """Each malformed export field maps to its own 400 error code."""
    host, exported, _ = export_host()
    with pytest.raises(ServiceError) as caught:
        EditingRoutes(host).author(make_request(save_body(**overrides)))
    assert caught.value.status == HTTPStatus.BAD_REQUEST and caught.value.code == code
    assert exported == []


def test_export_without_at_ns_is_rejected() -> None:
    """An export must state at_ns: null explicitly."""
    host, _, _ = export_host()
    body = save_body()
    del body["at_ns"]
    with pytest.raises(ServiceError) as caught:
        EditingRoutes(host).author(make_request(body))
    assert caught.value.code == "bad_time"


def test_export_runs_when_stopped_and_receipt_survives() -> None:
    """A stopped export writes the layer and its owner-scoped receipt reports success."""
    host, exported, worker = export_host()
    routes = EditingRoutes(host)
    body, status = routes.author(make_request(save_body()))
    assert status == HTTPStatus.ACCEPTED
    assert body == {"accepted": True, "command_id": "save-1", "at_ns": None}
    assert exported == ["/tmp/out.usd"]
    assert worker.submissions == [("owner:save-1", ("authoring-export",))]
    receipt = routes.author_receipt(make_request(id="save-1"))
    assert receipt["state"] == "applied"
    other = make_request(id="save-1")
    other.session = SimpleNamespace(session_id="intruder")
    assert routes.author_receipt(other)["state"] == "unknown"


def test_duplicate_export_is_not_exported_twice() -> None:
    """Retrying the same export command returns acceptance without writing again."""
    host, exported, worker = export_host()
    routes = EditingRoutes(host)
    routes.author(make_request(save_body()))
    _, status = routes.author(make_request(save_body()))
    assert status == HTTPStatus.ACCEPTED
    assert exported == ["/tmp/out.usd"] and len(worker.submissions) == 1


def test_reusing_an_export_identifier_with_different_content_conflicts() -> None:
    """The same command id with another payload is a command_conflict."""
    host, _, _ = export_host()
    routes = EditingRoutes(host)
    routes.author(make_request(save_body()))
    with pytest.raises(ServiceError) as caught:
        routes.author(make_request(save_body(path="/tmp/other.usd")))
    assert caught.value.status == HTTPStatus.CONFLICT and caught.value.code == "command_conflict"


@pytest.mark.parametrize(
    ("setup", "message"),
    [
        ("read_only", "Durable authoring is unavailable"),
        ("no_authoring", "Durable authoring is unavailable"),
        ("stale_generation", "The scene changed"),
        ("playing", "Stop the simulation before authoring"),
        ("busy", "gesture in flight"),
    ],
)
def test_refused_exports_fail_their_receipt(setup: str, message: str) -> None:
    """An export refused at submission or activation is accepted, then reported failed with the reason."""

    def busy() -> None:
        """Report an authoring gesture in flight."""
        raise ValueError("gesture in flight")

    host, exported, _ = export_host("playing" if setup == "playing" else "stopped", require_idle=busy)
    body = save_body()
    if setup == "read_only":
        host._stage_writes = False
    elif setup == "no_authoring":
        host.world = world_double()
    elif setup == "stale_generation":
        body["generation"] = 6
    routes = EditingRoutes(host)
    _, status = routes.author(make_request(body))
    assert status == HTTPStatus.ACCEPTED
    receipt = routes.author_receipt(make_request(id="save-1"))
    assert receipt["state"] == "failed"
    assert message in receipt["error"]
    assert exported == []


def test_register_adds_each_editing_route_with_its_access_level() -> None:
    """Inspection is public while manipulation and authoring routes need author access."""
    from isaacsim.application.host.impl.transport import Access

    added: list[tuple[str, str, Any, Access | None]] = []
    host = SimpleNamespace(
        router=SimpleNamespace(
            add=lambda method, path, handler, access=Access.PUBLIC: added.append(
                (method, path, handler.__name__, access)
            )
        )
    )
    EditingRoutes(host).register()
    assert added == [
        ("GET", "/editing", "inspect", Access.PUBLIC),
        ("POST", "/manipulation", "submit", Access.AUTHOR),
        ("GET", "/manipulation/command", "receipt", Access.AUTHOR),
        ("POST", "/authoring", "author", Access.AUTHOR),
        ("GET", "/authoring/command", "author_receipt", Access.AUTHOR),
    ]
