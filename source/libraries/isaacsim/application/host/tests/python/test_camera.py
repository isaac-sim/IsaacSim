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

"""Camera bindings, data-pose publication, and restoration."""

from __future__ import annotations

import threading
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import numpy as np
import pytest
from fakes import FakeHost, FakeStage
from isaacsim.application.host.impl.camera import CameraRig
from isaacsim.application.host.impl.scene_commands import CommandRejectedError
from isaacsim.application.host.impl.stage_access import LOCAL_MATRIX_ATTRIBUTE
from isaacsim.application.host.impl.transport import ReloadingError

PRODUCT, FREE, SCENE = "/Render/Viewport_0", "/ViewerCameras/Camera_0", "/World/Rig/Camera"


@pytest.fixture
def rig() -> tuple[CameraRig, FakeHost, FakeStage]:
    """Provide rig behavior for the test.

    Returns:
        Value supplied by the test fixture.
    """
    host, stage = FakeHost(), FakeStage()
    return CameraRig(host, stage, product=PRODUCT, free_camera=FREE), host, stage


def written_matrix(host: FakeHost, path: str) -> np.ndarray:
    """Provide written matrix behavior for the test.

    Args:
        host: Test input for host.
        path: Absolute prim or resource path.

    Returns:
        Value supplied by the test fixture.
    """
    paths, _, values = [
        write
        for write in host.world.external_client.writes
        if write[1] == LOCAL_MATRIX_ATTRIBUTE and write[0] == [path]
    ][-1]
    return np.asarray(values).reshape(4, 4)


def test_binding_a_scene_camera_allows_navigation(rig: tuple) -> None:
    """Verify binding a scene camera selects the shared pose.

    Args:
        rig: Test input for rig.
    """
    camera, host, stage = rig
    # Straight down: the orbit model has no basis at the pole and must stay usable.
    top_down = np.eye(4)
    top_down[3, :3] = (0.0, 0.0, 10.0)
    stage.matrices[SCENE] = top_down
    stage.matrices["/World/Rig"] = np.diag([1.0, 1.0, 1.0, 1.0])
    stage.matrices["/World/Rig"][3, :3] = (0.0, 0.0, 1.0)
    camera.apply({"bind": SCENE})
    assert camera.bound_camera == SCENE
    assert "locked" not in camera.cameras() and "lockable" not in camera.cameras()
    assert host.world.commands.last("camera") == ([PRODUCT], "camera", [[SCENE]])
    camera.require_scene_navigation(SCENE)


def test_unbinding_restores_the_free_pose(rig: tuple) -> None:
    """Verify unbinding restores the free pose.

    Args:
        rig: Test input for rig.
    """
    camera, host, _ = rig
    camera.restore(host.world)
    before = written_matrix(host, FREE).copy()
    camera.apply({"bind": SCENE})
    camera.apply({"bind": None})
    assert camera.bound_camera == ""
    assert written_matrix(host, FREE) == pytest.approx(before)
    assert host.world.commands.last("camera") == ([PRODUCT], "camera", [[FREE]])


@pytest.mark.parametrize(
    "operations",
    [{"warp": 1}, {"lock": "/World/Rig/Camera"}, {"orbit": [1]}, {"set": {}}, {"bind": "/World/NotACamera"}],
)
def test_malformed_operations_are_refused(rig: tuple, operations: dict) -> None:
    """Verify malformed operations are refused.

    Args:
        rig: Test input for rig.
        operations: Test input for operations.
    """
    camera, _, _ = rig
    with pytest.raises(ValueError):
        camera.apply(operations)


def test_restore_unbinds_a_camera_the_new_world_lacks(rig: tuple) -> None:
    """Verify restore unbinds a camera the new world lacks.

    Args:
        rig: Test input for rig.
    """
    camera, host, stage = rig
    camera.apply({"bind": SCENE})
    stage.cameras = []
    camera.restore(host.world)
    assert camera.bound_camera == "" and host.world.commands.last("camera") == ([PRODUCT], "camera", [[FREE]])


def test_restoring_several_rigs_publishes_them_together(rig: tuple) -> None:
    """Restore every viewport's pose in one write and its binding in one command, so they publish together.

    Args:
        rig: Test input for rig.
    """
    first, host, stage = rig
    second = CameraRig(host, stage, product="/Render/Second", free_camera="/World/Viewer/Second")
    second.apply({"bind": SCENE})
    host.world.external_client.writes.clear()
    host.world.commands.writes.clear()
    CameraRig.restore_all(host.world, [first, second])
    matrices = [write for write in host.world.external_client.writes if write[1] == LOCAL_MATRIX_ATTRIBUTE]
    assert [paths for paths, _, _ in matrices] == [[FREE, "/World/Viewer/Second"]]
    assert host.world.commands.writes == [([PRODUCT], "camera", [[FREE]]), (["/Render/Second"], "camera", [[SCENE]])]
    assert list(host.world.commands.commands.values()) == [{"fail_closed": False}]
    # One rig still binds with a coalescing write rather than a command.
    CameraRig.restore_all(host.world, [first])
    assert host.world.commands.last("camera") == ([PRODUCT], "camera", [[FREE]])
    assert len(host.world.commands.commands) == 1
    CameraRig.restore_all(host.world, [])
    assert len(host.world.commands.writes) == 3


def test_restoring_skips_cameras_and_products_the_new_world_lacks(rig: tuple, monkeypatch: pytest.MonkeyPatch) -> None:
    """Restore the other viewports when one viewport's free camera or RenderProduct is missing from the new world.

    Args:
        rig: Test input for rig.
        monkeypatch: Replaces the camera module's logger.
    """
    first, host, stage = rig
    warnings = Mock()
    monkeypatch.setattr("isaacsim.application.host.impl.camera._LOGGER", SimpleNamespace(warning=warnings))
    second = CameraRig(host, stage, product="/Render/Second", free_camera="/World/Viewer/Second")
    host.world.external_client.missing.add(FREE)
    host.world.commands.missing.add("/Render/Second")
    CameraRig.restore_all(host.world, [first, second])
    matrices = [write for write in host.world.external_client.writes if write[1] == LOCAL_MATRIX_ATTRIBUTE]
    assert [paths for paths, _, _ in matrices] == [["/World/Viewer/Second"]]
    assert host.world.commands.writes == [([PRODUCT], "camera", [[FREE]])]
    logged = [call.args[0] for call in warnings.call_args_list]
    assert len(logged) == 2 and FREE in logged[0] and "/Render/Second" in logged[1]


def test_restoring_writes_each_kept_rig_its_own_pose(rig: tuple) -> None:
    """Pair each restored free camera with its own rig's pose after skipping a missing one before it.

    Args:
        rig: Test input for rig.
    """
    first, host, stage = rig
    near = CameraRig(host, stage, product="/Render/Near", free_camera="/World/Viewer/Near", distance=5.0)
    far = CameraRig(
        host, stage, product="/Render/Far", free_camera="/World/Viewer/Far", distance=40.0, standard_view="top"
    )
    client = host.world.external_client
    expected = {}
    for single in (near, far):
        single.restore(host.world)
        path = single.free_camera
        expected[path] = (client.values[(path, LOCAL_MATRIX_ATTRIBUTE)], client.values[(path, "focusDistance")])
    assert not np.array_equal(expected[near.free_camera][0], expected[far.free_camera][0])
    client.values.clear()
    client.missing.add(FREE)
    CameraRig.restore_all(host.world, [first, near, far])
    for path, (matrix, distance) in expected.items():
        np.testing.assert_array_equal(client.values[(path, LOCAL_MATRIX_ATTRIBUTE)], matrix)
        assert client.values[(path, "focusDistance")] == distance


def test_restoring_rigs_that_share_a_camera_or_product_is_refused(rig: tuple) -> None:
    """Refuse a restore that would write one free camera or product twice in a batch, before writing anything.

    Args:
        rig: Test input for rig.
    """
    first, host, stage = rig
    host.world.external_client.writes.clear()
    host.world.commands.writes.clear()
    for twin, shared in (
        (CameraRig(host, stage, product="/Render/Second", free_camera=FREE), f"shared free camera: {FREE}"),
        (CameraRig(host, stage, product=PRODUCT, free_camera="/World/Viewer/Second"), f"shared product: {PRODUCT}"),
    ):
        with pytest.raises(ValueError, match=shared):
            CameraRig.restore_all(host.world, [first, twin])
    assert host.world.external_client.writes == [] and host.world.commands.writes == []


def test_restoring_skips_a_free_camera_that_cannot_take_the_pose(rig: tuple, monkeypatch: pytest.MonkeyPatch) -> None:
    """Skip a free camera whose pose attribute has an incompatible shape, and restore the others.

    Args:
        rig: Test input for rig.
        monkeypatch: Replaces the camera module's logger.
    """
    first, host, stage = rig
    warnings = Mock()
    monkeypatch.setattr("isaacsim.application.host.impl.camera._LOGGER", SimpleNamespace(warning=warnings))
    second = CameraRig(host, stage, product="/Render/Second", free_camera="/World/Viewer/Second")
    client = host.world.external_client
    client.values[(FREE, "focusDistance")] = np.zeros(2, dtype=np.float32)
    client.writes.clear()
    CameraRig.restore_all(host.world, [first, second])
    matrices = [write for write in client.writes if write[1] == LOCAL_MATRIX_ATTRIBUTE]
    assert [paths for paths, _, _ in matrices] == [["/World/Viewer/Second"]]
    (message,) = [call.args[0] for call in warnings.call_args_list]
    assert FREE in message and "/World/Viewer/Second" not in message
    distances = [write for write in client.writes if write[1] == "focusDistance"]
    assert [paths for paths, _, _ in distances] == [["/World/Viewer/Second"]]
    np.testing.assert_array_equal(client.values[(FREE, "focusDistance")], np.zeros(2, dtype=np.float32))


def test_a_pose_batch_that_fails_while_publishing_is_logged(rig: tuple, monkeypatch: pytest.MonkeyPatch) -> None:
    """Log a pose batch whose publication fails, since the restore does not wait on its future.

    Args:
        rig: Test input for rig.
        monkeypatch: Replaces the camera module's logger and the fake client's publication.
    """
    first, host, stage = rig
    warnings = Mock()
    monkeypatch.setattr("isaacsim.application.host.impl.camera._LOGGER", SimpleNamespace(warning=warnings))
    second = CameraRig(host, stage, product="/Render/Second", free_camera="/World/Viewer/Second")
    monkeypatch.setattr(host.world.external_client, "_publish", Mock(side_effect=RuntimeError("rejected")))
    CameraRig.restore_all(host.world, [first, second])
    assert [call.args[0] for call in warnings.call_args_list] == ["Could not restore free camera poses: rejected"]


def test_restoring_waits_for_a_concurrent_camera_change(rig: tuple) -> None:
    """Serialize a restore with a concurrent bind of a rig other than its first, so the bind is never lost under it.

    Args:
        rig: Test input for rig.
    """
    first, host, stage = rig
    second = CameraRig(host, stage, product="/Render/Second", free_camera="/World/Viewer/Second")
    second.apply({"bind": SCENE})
    entered, release = threading.Event(), threading.Event()
    lookup = stage.scene_cameras

    def blocking_lookup(world: Any, **options: Any) -> list[str]:
        entered.set()
        assert release.wait(5)
        return lookup(world, **options)

    stage.scene_cameras = blocking_lookup
    host.world.commands.writes.clear()
    restoring = threading.Thread(target=CameraRig.restore_all, args=(host.world, [first, second]))
    restoring.start()
    assert entered.wait(5)
    stage.scene_cameras = lookup
    binding = threading.Thread(target=second.apply, args=({"bind": None},))
    binding.start()
    binding.join(0.2)
    assert binding.is_alive(), "the bind ran while the restore held the rig"
    release.set()
    restoring.join(5)
    binding.join(5)
    assert not restoring.is_alive() and not binding.is_alive()
    assert host.world.commands.writes[-1] == (["/Render/Second"], "camera", [["/World/Viewer/Second"]])
    assert (["/Render/Second"], "camera", [[SCENE]]) in host.world.commands.writes[:-1]


def test_restoring_rigs_whose_cameras_are_all_missing_writes_nothing(rig: tuple) -> None:
    """Skip every pose and binding, without failing, when the new world has none of the viewports' prims.

    Args:
        rig: Test input for rig.
    """
    first, host, stage = rig
    second = CameraRig(host, stage, product="/Render/Second", free_camera="/World/Viewer/Second")
    host.world.external_client.missing.update({FREE, "/World/Viewer/Second"})
    host.world.commands.missing.update({PRODUCT, "/Render/Second"})
    host.world.external_client.writes.clear()
    host.world.commands.writes.clear()
    CameraRig.restore_all(host.world, [first, second])
    assert host.world.external_client.writes == [] and host.world.commands.writes == []


def test_restoring_several_rigs_unbinds_only_cameras_the_new_world_lacks(rig: tuple) -> None:
    """Rebind a rig whose scene camera the new world keeps, and unbind one whose camera it lacks.

    Args:
        rig: Test input for rig.
    """
    first, host, stage = rig
    second = CameraRig(host, stage, product="/Render/Second", free_camera="/World/Viewer/Second")
    stage.cameras = [SCENE, "/World/Gone"]
    first.apply({"bind": SCENE})
    second.apply({"bind": "/World/Gone"})
    stage.cameras = [SCENE]
    host.world.commands.writes.clear()
    CameraRig.restore_all(host.world, [first, second])
    assert first.bound_camera == SCENE and second.bound_camera == ""
    assert host.world.commands.writes == [
        ([PRODUCT], "camera", [[SCENE]]),
        (["/Render/Second"], "camera", [["/World/Viewer/Second"]]),
    ]


def test_restoring_unbound_rigs_skips_the_scene_camera_lookup(rig: tuple) -> None:
    """Restore rigs that bind no scene camera without walking the new world's stage for its cameras.

    Args:
        rig: Test input for rig.
    """
    first, host, stage = rig
    second = CameraRig(host, stage, product="/Render/Second", free_camera="/World/Viewer/Second")
    CameraRig.restore_all(host.world, [first, second])
    assert stage.scene_camera_lookups == 0
    first.apply({"bind": SCENE})
    lookups = stage.scene_camera_lookups
    CameraRig.restore_all(host.world, [first, second])
    assert stage.scene_camera_lookups == lookups + 1


def test_failed_camera_writes_are_logged_unless_the_world_is_reloading(
    rig: tuple, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Log a camera write that fails, which no caller waits on, but not one a closing queue abandons.

    Args:
        rig: Test input for rig.
        monkeypatch: Replaces the camera module's logger.
    """
    first, host, stage = rig
    warnings = Mock()
    monkeypatch.setattr("isaacsim.application.host.impl.camera._LOGGER", SimpleNamespace(warning=warnings))
    second = CameraRig(host, stage, product="/Render/Second", free_camera="/World/Viewer/Second")
    host.world.commands.failure = host.world.external_client.failure = ReloadingError("stopped")
    CameraRig.restore_all(host.world, [first, second])
    first.restore(host.world)
    warnings.assert_not_called()
    host.world.commands.failure = host.world.external_client.failure = RuntimeError("broken")
    CameraRig.restore_all(host.world, [first, second])
    first.restore(host.world)
    logged = [call.args[0] for call in warnings.call_args_list]
    assert logged == [
        "Could not restore free camera poses: broken",
        "Could not restore camera bindings: broken",
        "Could not restore free camera poses: broken",
        "Could not bind the viewport camera: broken",
    ]


def test_scene_camera_can_share_the_free_camera_top_level_root() -> None:
    """Custom applications can keep both private and authored cameras under /World."""
    camera = CameraRig(FakeHost(), FakeStage(), product=PRODUCT, free_camera="/World/Viewer/Camera")
    camera.apply({"bind": SCENE})
    assert camera.bound_camera == SCENE


def test_binding_rejects_explicitly_owned_cameras() -> None:
    """Camera ownership is independent of the application's path layout."""
    camera = CameraRig(
        FakeHost(), FakeStage(), product=PRODUCT, free_camera=FREE, is_private_camera=lambda path: path == SCENE
    )
    with pytest.raises(ValueError, match="Another viewport owns"):
        camera.apply({"bind": SCENE})


def test_data_pose_is_restored_with_its_focus_distance(rig: tuple) -> None:
    from isaacsim.application.host.impl.external_client import ExternalWrite
    from isaacsim.viewports.authoring import OrbitCamera

    camera, host, stage = rig
    stage.matrices["/ViewerCameras"] = np.eye(4)
    stage.matrices["/ViewerCameras"][3, :3] = [10, 20, 30]
    pose = OrbitCamera((2, 3, 4), 7, 25, 35)
    batch = (
        ExternalWrite((FREE,), LOCAL_MATRIX_ATTRIBUTE, np.asarray(pose.matrix()).reshape(1, 16), "matrix4d"),
        ExternalWrite((FREE,), "focusDistance", np.asarray([7], dtype=np.float32), "float"),
        ExternalWrite((FREE,), "omni:resetXformStack", np.asarray([True]), "bool"),
    )
    publish = camera.prepare_data_pose(batch)
    camera.restore(host.world)
    assert host.world.external_client.last("focusDistance")[2] != pytest.approx([7])
    publish()
    camera.restore(host.world)
    assert written_matrix(host, FREE).reshape(-1) == pytest.approx(pose.matrix())
    assert host.world.external_client.last("focusDistance")[2] == pytest.approx([7])
    assert host.world.external_client.last("omni:resetXformStack")[2].tolist() == [True]


def test_scene_pose_rechecks_binding_at_publication(rig: tuple) -> None:
    from types import SimpleNamespace
    from unittest.mock import Mock

    from isaacsim.application.host.impl.external_client import ExternalWrite
    from isaacsim.viewports.authoring import OrbitCamera

    camera, host, _ = rig
    camera.apply({"bind": SCENE})
    pose = OrbitCamera((0, 0, 0), 8, 20, 30)
    write = ExternalWrite((SCENE,), LOCAL_MATRIX_ATTRIBUTE, np.asarray(pose.matrix()).reshape(1, 16), "matrix4d")
    view = SimpleNamespace(read=lambda *args: np.asarray([False]), write=Mock())
    publish = camera.prepare_scene_pose(view, write)
    camera.apply({"bind": None})
    with pytest.raises(CommandRejectedError) as rejected:
        publish()
    assert isinstance(rejected.value.error, ValueError)
    view.write.assert_not_called()


def test_scene_pose_does_not_classify_write_failures_as_rejections(rig: tuple) -> None:
    """Only a pre-write binding refusal can bypass fail-closed publication."""
    from types import SimpleNamespace
    from unittest.mock import Mock

    from isaacsim.application.host.impl.external_client import ExternalWrite
    from isaacsim.viewports.authoring import OrbitCamera

    camera, _, _ = rig
    camera.apply({"bind": SCENE})
    pose = OrbitCamera((0, 0, 0), 8, 20, 30)
    write = ExternalWrite((SCENE,), LOCAL_MATRIX_ATTRIBUTE, np.asarray(pose.matrix()).reshape(1, 16), "matrix4d")
    failure = ValueError("Publication failed")
    view = SimpleNamespace(write=Mock(side_effect=failure))
    publish = camera.prepare_scene_pose(view, write)
    with pytest.raises(ValueError) as raised:
        publish()
    assert raised.value is failure
    view.write.assert_called_once()
