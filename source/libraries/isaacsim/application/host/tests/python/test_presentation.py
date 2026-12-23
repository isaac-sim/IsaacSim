# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Session ownership and shutdown of optional video presentation."""

from collections.abc import Iterator
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import pytest
from fakes import route_request
from isaacsim.application.host.impl.presentation import WebRtcPresenter
from isaacsim.application.host.impl.transport import Access


def test_presentation_ownership_and_shutdown() -> None:
    """Reject another owner's access and close each session once before loop shutdown."""
    pytest.importorskip("isaacsim.viewports.video")
    presenter = WebRtcPresenter(lambda view: None)
    closed = []

    class Session:
        """Provide Session for the test."""

        def close(self) -> None:
            """Provide close for the test."""
            closed.append(True)

    try:
        presenter._sessions["one"] = ("owner", Session(), float("inf"))  # noqa: SLF001
        with pytest.raises(ValueError, match="another session"):
            presenter._release("one", "other")  # noqa: SLF001
        with pytest.raises(ValueError, match="No presentation"):
            presenter._statistics("one", "other")  # noqa: SLF001
    finally:
        presenter.stop()
        presenter.stop()
    assert closed == [True]
    assert not presenter._thread.is_alive()  # noqa: SLF001


@pytest.mark.parametrize("codec", ["h264", "vp8"])
def test_offer_reports_negotiated_codec(codec: str) -> None:
    """Expose the actual video codec selected before the SDP answer is sent."""
    pytest.importorskip("isaacsim.viewports.video")
    presenter = WebRtcPresenter(lambda view: None)
    session = Mock()
    session.answer.return_value = "answer"
    session.statistics.return_value = {"state": "connected", "codec": codec}
    presenter._session_type = Mock(return_value=session)  # noqa: SLF001
    request = Mock()
    request.json.return_value = {"sdp": "offer", "encoder": "auto"}
    request.view.return_value = 0
    request.session.session_id = "owner"
    try:
        answer = presenter._offer(request)  # noqa: SLF001
        assert answer["codec"] == codec
        assert answer["sdp"] == "answer"
        session.answer.assert_called_once_with("offer")
    finally:
        presenter.stop()
    session.close.assert_called_once_with()


@pytest.fixture
def presenter() -> Iterator[WebRtcPresenter]:
    """Provide a presenter whose WebRTC sessions are mocks, stopped after the test."""
    pytest.importorskip("isaacsim.viewports.video")
    instance = WebRtcPresenter(lambda view: None)
    instance._session_type = Mock(side_effect=lambda *args, **kwargs: _session())  # noqa: SLF001
    yield instance
    instance.stop()


def _session(state: str = "connected") -> Mock:
    """Build a mock peer reporting ``state``."""
    session = Mock()
    session.answer.return_value = "answer"
    session.statistics.return_value = {"state": state, "codec": "vp8"}
    return session


def test_routes_require_a_session() -> None:
    """Offer, close and statistics routes are registered with session access."""
    pytest.importorskip("isaacsim.viewports.video")
    presenter = WebRtcPresenter(lambda view: None)
    router = Mock()
    try:
        presenter.register_routes(router)
    finally:
        presenter.stop()
    registered = {(call.args[0], call.args[1]): call.kwargs for call in router.add.call_args_list}
    assert registered.keys() == {
        ("GET", "/presentation/stats"),
        ("POST", "/presentation/offer"),
        ("POST", "/presentation/close"),
    }
    assert all(kwargs["access"] is Access.SESSION for kwargs in registered.values())


@pytest.mark.parametrize(
    ("body", "message"),
    [
        ({}, "SDP offer"),
        ({"sdp": 5}, "SDP offer"),
        ({"sdp": ""}, "SDP offer"),
        ({"sdp": "x" * 65537}, "SDP offer"),
        ({"sdp": "offer", "encoder": "gpu"}, "encoder"),
    ],
    ids=["missing", "not-text", "empty", "too-long", "unknown-encoder"],
)
def test_offer_rejects_malformed_bodies(presenter: WebRtcPresenter, body: dict, message: str) -> None:
    """Invalid offers fail before any peer resources are created."""
    with pytest.raises(ValueError, match=message):
        presenter._offer(route_request("owner", body))  # noqa: SLF001
    presenter._session_type.assert_not_called()  # noqa: SLF001


def test_offer_requires_an_active_output() -> None:
    """An offer for a viewport that cannot be read is rejected before creating a peer."""
    pytest.importorskip("isaacsim.viewports.video")

    def read(view: int) -> None:
        raise KeyError(view)

    presenter = WebRtcPresenter(read)
    presenter._session_type = Mock()  # noqa: SLF001
    try:
        with pytest.raises(KeyError):
            presenter._offer(route_request("owner", {"sdp": "offer"}, view=3))  # noqa: SLF001
        presenter._session_type.assert_not_called()  # noqa: SLF001
    finally:
        presenter.stop()


def test_offer_uses_the_per_session_reader_and_encoder() -> None:
    """The reader factory supplies each peer's frame source for its viewport."""
    pytest.importorskip("isaacsim.viewports.video")
    readers = []

    def factory(view: int) -> Any:
        readers.append(view)
        return lambda: f"frame-{view}"

    presenter = WebRtcPresenter(lambda view: None, reader_factory=factory)
    presenter._session_type = Mock(side_effect=lambda *args, **kwargs: _session())  # noqa: SLF001
    try:
        answer = presenter._offer(route_request("owner", {"sdp": "offer", "encoder": "cpu"}, view=2))  # noqa: SLF001
        reader = presenter._session_type.call_args.args[0]  # noqa: SLF001
        assert reader() == "frame-2"
        assert presenter._session_type.call_args.kwargs == {"encoder": "cpu"}  # noqa: SLF001
        assert readers == [2]
        assert answer["encoder"] == "cpu" and presenter._session_views[answer["id"]] == 2  # noqa: SLF001
    finally:
        presenter.stop()


def test_offer_reads_the_default_reader_for_its_view() -> None:
    """Without a reader factory a peer reads the newest retained frame of its viewport."""
    pytest.importorskip("isaacsim.viewports.video")
    presenter = WebRtcPresenter(lambda view: f"latest-{view}")
    presenter._session_type = Mock(side_effect=lambda *args, **kwargs: _session())  # noqa: SLF001
    try:
        presenter._offer(route_request("owner", {"sdp": "offer"}, view=4))  # noqa: SLF001
        assert presenter._session_type.call_args.args[0]() == "latest-4"  # noqa: SLF001
    finally:
        presenter.stop()


def test_offer_is_refused_at_capacity_and_after_stop(presenter: WebRtcPresenter) -> None:
    """At most sixteen peers exist, and no peers are created once stopping began."""
    for _ in range(16):
        presenter._offer(route_request("owner", {"sdp": "offer"}))  # noqa: SLF001
    with pytest.raises(ValueError, match="at capacity"):
        presenter._offer(route_request("owner", {"sdp": "offer"}))  # noqa: SLF001
    assert len(presenter._sessions) == 16  # noqa: SLF001
    presenter.stop()
    with pytest.raises(ValueError, match="unavailable"):
        presenter._offer(route_request("owner", {"sdp": "offer"}))  # noqa: SLF001


def test_offer_releases_the_peer_when_negotiation_fails(presenter: WebRtcPresenter) -> None:
    """A failed answer closes the new peer, forgets it and propagates the failure."""
    session = _session()
    session.answer.side_effect = RuntimeError("negotiation failed")
    presenter._session_type = Mock(return_value=session)  # noqa: SLF001
    with pytest.raises(RuntimeError, match="negotiation failed"):
        presenter._offer(route_request("owner", {"sdp": "offer"}))  # noqa: SLF001
    session.close.assert_called_once_with()
    assert not presenter._sessions and not presenter._session_views  # noqa: SLF001


def test_stats_and_close_are_scoped_to_the_owner(presenter: WebRtcPresenter) -> None:
    """Statistics and closing work for the owning session only and closing is idempotent."""
    identifier = presenter._offer(route_request("owner", {"sdp": "offer"}))["id"]  # noqa: SLF001
    session = presenter._sessions[identifier][1]  # noqa: SLF001
    assert presenter._stats(route_request("owner", params={"id": identifier})) == {
        "state": "connected",
        "codec": "vp8",
    }
    with pytest.raises(ValueError, match="No presentation"):
        presenter._stats(route_request("other", params={"id": identifier}))  # noqa: SLF001
    with pytest.raises(ValueError, match="No presentation"):
        presenter._stats(route_request("owner", params={"id": "missing"}))  # noqa: SLF001
    for body in ({}, {"id": 5}):
        with pytest.raises(ValueError, match="presentation id"):
            presenter._close(route_request("owner", body))  # noqa: SLF001
    with pytest.raises(ValueError, match="another session"):
        presenter._close(route_request("other", {"id": identifier}))  # noqa: SLF001
    session.close.assert_not_called()
    assert presenter._close(route_request("owner", {"id": identifier})) == {"closed": True}  # noqa: SLF001
    assert presenter._close(route_request("owner", {"id": identifier})) == {"closed": True}  # noqa: SLF001
    session.close.assert_called_once_with()
    assert not presenter._session_views  # noqa: SLF001


def test_closing_an_owner_or_view_releases_only_matching_peers(presenter: WebRtcPresenter) -> None:
    """Disconnecting a client or closing a viewport closes just the peers tied to it."""
    ids = {
        name: presenter._offer(route_request(owner, {"sdp": "offer"}, view=view))["id"]  # noqa: SLF001
        for name, owner, view in (("a0", "a", 0), ("a1", "a", 1), ("b1", "b", 1))
    }
    sessions = {name: presenter._sessions[key][1] for name, key in ids.items()}  # noqa: SLF001
    presenter.close_view(1)
    assert set(presenter._sessions) == {ids["a0"]}  # noqa: SLF001
    sessions["a1"].close.assert_called_once_with()
    sessions["b1"].close.assert_called_once_with()
    sessions["a0"].close.assert_not_called()
    presenter.close_owner("a")
    assert not presenter._sessions  # noqa: SLF001
    sessions["a0"].close.assert_called_once_with()
    presenter.close_owner("a")


@pytest.mark.parametrize(
    ("state", "elapsed", "released"),
    [
        ("connected", True, False),
        ("connecting", False, False),
        ("connecting", True, True),
        ("failed", False, True),
        ("closed", False, True),
        ("disconnected", False, True),
    ],
)
def test_reaper_releases_failed_or_unconnected_peers(
    presenter: WebRtcPresenter, monkeypatch: pytest.MonkeyPatch, state: str, elapsed: bool, released: bool
) -> None:
    """Peers that failed, disconnected or never connected before their deadline are closed."""
    presenter._session_type = Mock(return_value=_session(state))  # noqa: SLF001
    identifier = presenter._offer(route_request("owner", {"sdp": "offer"}))["id"]  # noqa: SLF001
    owner, session, _ = presenter._sessions[identifier]  # noqa: SLF001
    presenter.stop()
    presenter._sessions[identifier] = (owner, session, 0.0 if elapsed else float("inf"))  # noqa: SLF001
    session.close.reset_mock()
    waits = iter([False, True])
    monkeypatch.setattr(presenter, "_stopping", SimpleNamespace(wait=lambda timeout: next(waits)))
    presenter._reap()  # noqa: SLF001
    assert (identifier not in presenter._sessions) is released  # noqa: SLF001
    assert session.close.call_count == int(released)
