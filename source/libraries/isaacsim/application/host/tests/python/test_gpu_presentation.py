# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Verify GPU sessions cannot release another consumer's texture leases."""

import sys
from collections.abc import Iterator
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from fakes import route_request
from isaacsim.application.host.impl.gpu_presentation import GpuPresenter

pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="Linux native texture broker")


@pytest.fixture(autouse=True)
def texture_runtime_directory(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    """Give each broker a private, short socket path independent of runner HOME permissions.

    Args:
        monkeypatch: Fixture restoring the inherited runtime directory after each test.

    Yields:
        A test environment with an owned runtime directory.
    """
    with TemporaryDirectory(prefix="isaac-gpu-") as runtime:
        monkeypatch.setenv("XDG_RUNTIME_DIR", runtime)
        yield


class Views:
    """Supply published frames without controlling the renderer."""

    def read_frame(self, view: int) -> None:
        """Model a view whose first frame is pending.

        Args:
            view: Viewport index.
        """


def test_gpu_sessions_preserve_other_consumers_and_stop_releases_leases() -> None:
    """Keep other authorized consumers alive until their own leases end."""
    views = Views()
    presenter = GpuPresenter(views)
    try:
        first = presenter._open(route_request("first", {"id": ""}))
        second = presenter._open(route_request("second", {"id": ""}))
        with pytest.raises(ValueError, match="another session"):
            presenter._close(route_request("second", {"id": first["id"]}))
        presenter._close(route_request("first", {"id": first["id"]}))
        assert presenter.has_view(0)
        assert presenter._read({"id": second["id"]}) == ({"pending": True}, [], None)
        with pytest.raises(ValueError, match="Unknown GPU"):
            presenter._read({"id": first["id"]})
    finally:
        presenter.stop()
    assert not presenter.has_view(0)


def test_unknown_gpu_token_cannot_read_frames() -> None:
    """Reject a token that was never issued by this presenter."""
    presenter = GpuPresenter(Views())
    try:
        with pytest.raises(ValueError, match="Unknown GPU"):
            presenter._read({"id": "unknown"})
    finally:
        presenter.stop()


def test_native_demand_lasts_until_the_last_consumer_closes() -> None:
    """Independent leases share native export demand, including owner cleanup."""
    views = Views()
    updates = []
    views.set_gpu_demand = lambda view, enabled: updates.append((view, enabled))
    presenter = GpuPresenter(views)
    try:
        first = presenter._open(route_request("first", {"id": ""}))["id"]
        presenter._open(route_request("second", {"id": ""}))
        assert updates[-1] == (0, True)
        presenter._close(route_request("first", {"id": first}))
        assert updates[-1] == (0, True)
        presenter.close_owner("second")
        assert updates[-1] == (0, False)
        presenter._open(route_request("third", {"id": ""}))
    finally:
        presenter.stop()
    assert updates[-1] == (0, False)


def test_established_stream_falls_back_when_native_export_stays_unavailable(monkeypatch: pytest.MonkeyPatch) -> None:
    """A permanent export failure must not leave an established pane pending forever.

    Args:
        monkeypatch: Fixture restoring the broker clock.
    """
    import numpy as np
    from isaacsim.viewports.manager import ViewportFrame

    now = [0.0]
    monkeypatch.setattr("isaacsim.application.host.impl.gpu_presentation.time.monotonic", lambda: now[0])
    views = Views()
    views.read_frame = lambda view: ViewportFrame(np.zeros((2, 2, 4), dtype=np.uint8), 2, source="camera")
    presenter = GpuPresenter(views)
    try:
        token = presenter._open(route_request("viewer", {"id": ""}))["id"]
        packet = {"id": token, "after": '["camera","0","1"]'}
        assert presenter._read(packet) == ({"pending": True}, [], None)
        now[0] = 4.1
        with pytest.raises(ValueError, match="export remained unavailable"):
            presenter._read(packet)
    finally:
        presenter.stop()


def test_native_demand_allows_a_frame_to_be_rendered_after_opening() -> None:
    """The previous image-only publication is pending while a newly enabled copy starts."""
    import numpy as np
    from isaacsim.viewports.manager import ViewportFrame

    views = Views()
    updates = []
    views.set_gpu_demand = lambda view, enabled: updates.append((view, enabled)) or True
    views.read_frame = lambda view: ViewportFrame(np.zeros((2, 2, 4), dtype=np.uint8), 1, source="camera")
    presenter = GpuPresenter(views)
    try:
        token = presenter._open(route_request("viewer", {"id": ""}))["id"]
        assert presenter._read({"id": token, "probe": True}) == ({"pending": True}, [], None)
        assert updates[-1] == (0, True)
    finally:
        presenter.stop()


def test_native_demand_retries_only_until_applied_and_after_invalidation() -> None:
    """Steady frame polling must not reacquire the world gate to apply unchanged demand."""
    views = Views()
    views.set_gpu_demand = Mock(side_effect=[None, True, True, True, True])
    presenter = GpuPresenter(views)
    try:
        token = presenter._open(route_request("viewer", {"id": ""}))["id"]
        assert views.set_gpu_demand.call_count == 1
        for _ in range(5):
            assert presenter._read({"id": token}) == ({"pending": True}, [], None)
        assert views.set_gpu_demand.call_count == 2
        presenter.invalidate_demand(0)
        presenter._read({"id": token})
        assert views.set_gpu_demand.call_count == 3
        presenter.invalidate_demand()
        presenter._read({"id": token})
        presenter._read({"id": token})
        assert views.set_gpu_demand.call_count == 4
    finally:
        presenter.stop()


@pytest.mark.parametrize("after", [None, '["camera","0","1"]'])
def test_permanent_demand_failure_falls_back_without_waiting_for_a_frame(after: str | None) -> None:
    """Unsupported storage and output selections cannot leave a native stream pending."""
    views = Views()
    views.set_gpu_demand = Mock(
        side_effect=ValueError(
            "Native texture export requires CUDA frame storage, gpuPresentation, or a renderer library that exports "
            "DMA-BUF images"
        )
    )
    presenter = GpuPresenter(views)
    try:
        token = presenter._open(route_request("viewer", {"id": ""}))["id"]
        for _ in range(2):
            with pytest.raises(ValueError, match="exports DMA-BUF images; use image presentation"):
                presenter._read({"id": token, "after": after})
        assert views.set_gpu_demand.call_count == 1
    finally:
        presenter.stop()


def test_unexpected_demand_failure_falls_back_until_invalidated(monkeypatch: pytest.MonkeyPatch) -> None:
    """A renderer failure ends the probe without repeated polling or escaping into broker cleanup."""
    logger = Mock()
    monkeypatch.setattr("isaacsim.application.host.impl.gpu_presentation._LOGGER", logger)
    views = Views()
    views.set_gpu_demand = Mock(side_effect=RuntimeError("Renderer closed"))
    presenter = GpuPresenter(views)
    try:
        token = presenter._open(route_request("viewer", {"id": ""}))["id"]
        for _ in range(2):
            with pytest.raises(ValueError, match="Renderer closed; use image presentation"):
                presenter._read({"id": token})
        assert views.set_gpu_demand.call_count == 1
        logger.warning.assert_called_once()
        views.set_gpu_demand.side_effect = None
        views.set_gpu_demand.return_value = True
        presenter.invalidate_demand()
        assert presenter._read({"id": token}) == ({"pending": True}, [], None)
        assert views.set_gpu_demand.call_count == 2
    finally:
        presenter.stop()


def test_reaper_keeps_expiring_leases_after_renderer_demand_failure(monkeypatch: pytest.MonkeyPatch) -> None:
    """An unexpected disable failure cannot terminate later reaper iterations."""
    logger = Mock()
    monkeypatch.setattr("isaacsim.application.host.impl.gpu_presentation._LOGGER", logger)
    monkeypatch.setattr("isaacsim.application.host.impl.gpu_presentation.time.monotonic", lambda: 10.0)
    views = Views()
    presenter = GpuPresenter(views)
    retired = []
    updates = []

    def update(view: int, enabled: bool) -> bool:
        updates.append((view, enabled))
        if view == 0:
            presenter._sessions["next"] = ("viewer", 1, 0.0)
            presenter._frames["next"] = {"texture": SimpleNamespace(retire_texture=lambda: retired.append(1))}
            raise RuntimeError("Renderer closed")
        return True

    presenter._update_demand = update
    presenter._sessions["first"] = ("viewer", 0, 0.0)
    presenter._frames["first"] = {"texture": SimpleNamespace(retire_texture=lambda: retired.append(0))}
    monkeypatch.setattr(presenter._stopping, "wait", Mock(side_effect=[False, False, True]))
    try:
        presenter._reap()
        assert updates == [(0, False), (1, False)]
        assert retired == [0, 1]
        assert not presenter._sessions and not presenter._frames
        logger.warning.assert_called_once()
    finally:
        presenter.stop()


def test_stop_releases_all_leases_when_demand_updates_raise(monkeypatch: pytest.MonkeyPatch) -> None:
    """Shutdown finishes local retirement even if every renderer demand update fails."""
    logger = Mock()
    monkeypatch.setattr("isaacsim.application.host.impl.gpu_presentation._LOGGER", logger)
    views = Views()
    views.set_gpu_demand = Mock(side_effect=RuntimeError("Renderer closed"))
    presenter = GpuPresenter(views)
    presenter._server = Mock()
    owners = [Mock(), Mock()]
    for view, owner in enumerate(owners):
        presenter._sessions[str(view)] = ("viewer", view, 0.0)
        presenter._frames[str(view)] = {"texture": owner}
    presenter.stop()
    presenter._server.close.assert_called_once()
    for owner in owners:
        owner.retire_texture.assert_called_once()
    assert not presenter._sessions and not presenter._frames
    assert views.set_gpu_demand.call_count == 2
    assert logger.warning.call_count == 2


@pytest.mark.parametrize("shape,dtype", [((2, 2), "float32"), ((2, 2, 4), "float32"), ((2, 2, 3), "uint8")])
def test_non_rgba8_frame_falls_back_immediately(shape: tuple[int, ...], dtype: str) -> None:
    """Published pixel metadata rejects unsupported outputs without waiting for export timeout or reading pixels."""
    import numpy as np
    from isaacsim.viewports.manager import ViewportFrame

    views = Views()
    views.set_gpu_demand = Mock(return_value=True)
    pixels = SimpleNamespace(shape=shape, dtype=np.dtype(dtype))
    views.read_frame = lambda view: ViewportFrame(pixels, 1, source="camera")
    presenter = GpuPresenter(views)
    try:
        token = presenter._open(route_request("viewer", {"id": ""}))["id"]
        with pytest.raises(ValueError, match="requires RGBA8 color output"):
            presenter._read({"id": token})
        assert not presenter._missing_since
    finally:
        presenter.stop()


@pytest.mark.parametrize("representation", ["string", "dtype", "scalar"])
def test_rgba8_dtype_representations_allow_pending_export(representation: str) -> None:
    """Equivalent byte dtype metadata must not cause premature image fallback."""
    import numpy as np
    from isaacsim.viewports.manager import ViewportFrame

    dtype = {"string": "uint8", "dtype": np.dtype("uint8"), "scalar": np.uint8}[representation]
    views = Views()
    views.set_gpu_demand = Mock(return_value=True)
    pixels = SimpleNamespace(shape=(2, 2, 4), dtype=dtype)
    views.read_frame = lambda view: ViewportFrame(pixels, 1, source="camera")
    presenter = GpuPresenter(views)
    try:
        token = presenter._open(route_request("viewer", {"id": ""}))["id"]
        assert presenter._read({"id": token}) == ({"pending": True}, [], None)
    finally:
        presenter.stop()


def test_renderer_without_demand_hook_can_publish_native_frames() -> None:
    """OpenGL publishes textures automatically, without OVRTX's per-product demand hook."""
    from isaacsim.viewports.manager import ViewportFrame

    views = Views()
    views.set_gpu_demand = Mock(return_value=False)
    presenter = GpuPresenter(views)
    try:
        token = presenter._open(route_request("viewer", {"id": ""}))["id"]
        assert presenter._read({"id": token}) == ({"pending": True}, [], None)
        native = SimpleNamespace(
            texture_info={"handle": {"nativePixmap": {"planes": [{"fd": 7}]}}}, retire_texture=lambda: None
        )
        views.read_frame = lambda view: ViewportFrame(None, 1, source="camera", owner=native)
        frame, descriptors, owner = presenter._read({"id": token})
        assert frame["sequence"] == "1" and descriptors == [7] and owner is native
        assert views.set_gpu_demand.call_count == 1
    finally:
        presenter.stop()


def test_gpu_allocation_requires_release_and_is_retired_on_disconnect() -> None:
    """Keep remote allocations alive until acknowledged; never reuse abandoned storage."""
    views = Views()
    retired = []
    native = SimpleNamespace(
        retire_texture=lambda: retired.append(True),
    )
    presenter = GpuPresenter(views)
    try:
        first = presenter._open(route_request("first", {"id": ""}))["id"]
        second = presenter._open(route_request("second", {"id": ""}))["id"]
        presenter._frames[first]["retained"] = native
        # A second authorized lease cannot release the first lease's allocations.
        presenter._read({"id": second, "release": "retained"})
        assert presenter._frames[first]["retained"] is native
        presenter._read({"id": first, "release": "retained"})
        assert not presenter._frames[first] and not retired
        presenter._frames[first]["abandoned"] = native
        presenter._close(route_request("first", {"id": first}))
        assert retired == [True]
        assert presenter.has_view(0)
    finally:
        presenter.stop()


def test_gpu_duplicate_skips_export_and_releases_only_its_own_allocations() -> None:
    """A duplicate requires no new lease, and batched releases remain session scoped."""
    from isaacsim.viewports.manager import ViewportFrame

    views = Views()
    views.read_frame = lambda view: ViewportFrame(None, 7, source="camera", generation=2)
    presenter = GpuPresenter(views)
    try:
        first = presenter._open(route_request("first", {"id": ""}))["id"]
        second = presenter._open(route_request("second", {"id": ""}))["id"]
        native = SimpleNamespace(retire_texture=lambda: None)
        presenter._frames[first]["retained"] = native
        packet = {"id": second, "after": '["camera","2","7"]', "releases": ["retained"]}
        assert presenter._read(packet) == ({"unchanged": True}, [], None)
        assert presenter._frames[first]["retained"] is native
        packet["id"] = first
        assert presenter._read(packet) == ({"unchanged": True}, [], None)
        assert not presenter._frames[first]
        with pytest.raises(ValueError, match="Invalid texture releases"):
            presenter._read({"id": first, "releases": ["x"] * 4})
    finally:
        presenter.stop()


@pytest.mark.parametrize("has_demand_hook", [False, True])
@pytest.mark.parametrize("shape,dtype", [((2, 2, 4), "uint8"), ((2, 2, 3), "float32")])
def test_cpu_publication_ends_native_probe_without_waiting_for_timeout(
    has_demand_hook: bool, shape: tuple[int, ...], dtype: str
) -> None:
    """A first CPU-only frame requests immediate fallback; no-frame startup still waits."""
    import numpy as np
    from isaacsim.viewports.manager import ViewportFrame

    views = Views()
    if has_demand_hook:
        views.set_gpu_demand = lambda view, enabled: False
    presenter = GpuPresenter(views)
    try:
        token = presenter._open(route_request("viewer", {"id": ""}))["id"]
        assert presenter._read({"id": token}) == ({"pending": True}, [], None)
        views.read_frame = lambda view: ViewportFrame(np.zeros(shape, dtype=dtype), 1, source="camera")
        assert presenter._read({"id": token}) == (
            {"imageFallback": "This renderer published pixels without a native texture"},
            [],
            None,
        )
        assert not presenter._frames[token]
        presenter._close(route_request("viewer", {"id": token}))
        assert not presenter.has_view(0)
    finally:
        presenter.stop()


def test_native_stream_recovers_after_temporary_cpu_publication() -> None:
    """A displayed native frame keeps the retry path open while export allocations are held."""
    import numpy as np
    from isaacsim.viewports.manager import ViewportFrame

    pixels = np.zeros((2, 2, 4), dtype=np.uint8)

    def native_frame(sequence: int) -> ViewportFrame:
        owner = SimpleNamespace(
            texture_info={"handle": {"nativePixmap": {"planes": [{"fd": 7}]}}},
            retire_texture=lambda: None,
        )
        return ViewportFrame(pixels, sequence, source="camera", owner=owner)

    views = Views()
    frames = iter([native_frame(1), ViewportFrame(pixels, 2, source="camera"), native_frame(3)])
    views.read_frame = lambda view: next(frames)
    presenter = GpuPresenter(views)
    try:
        token = presenter._open(route_request("viewer", {"id": ""}))["id"]
        first, _, _ = presenter._read({"id": token})
        packet = {"id": token, "after": '["camera","0","1"]', "releases": [first["allocation"]]}
        assert presenter._read(packet) == ({"pending": True}, [], None)
        recovered, _, _ = presenter._read({"id": token, "after": packet["after"]})
        assert recovered["sequence"] == "3"
        assert presenter.has_view(0)
    finally:
        presenter.stop()
