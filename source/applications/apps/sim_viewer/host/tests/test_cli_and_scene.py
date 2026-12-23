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

"""Command line and scene setup of the viewer host."""

from __future__ import annotations

from pathlib import Path

import pytest
from isaacsim.application.client import renderer_directory
from isaacsim.application.host import RendererMode
from isaacsim.simulation import RationalRate
from sim_viewer.cli import (
    APP_CLIENT_ROOT,
    DEFAULT_SCENE,
    client_roots_for_backend,
    content_writes_enabled,
    parse_arguments,
    parse_resolution,
)
from sim_viewer.scene import (
    SceneMetadata,
    dynamic_viewport_spec,
    read_scene_metadata,
    root_layer,
)

TRACED = RendererMode("full.rtx", "RealTimePathTracing")
GL = RendererMode("lite.gl", "OpenGL")
#: Bundled scene with time-sampled animation; the default scene has none.
ANIMATED_SCENE = DEFAULT_SCENE.parent / "pyramid.usda"


def authoring_session(key: str) -> object:
    """Stand in for the viewer's authoring session, without edits, over the scene's composed stage.

    Args:
        key: Scene path.

    Returns:
        An object with the session's ``compose`` and ``stage``.
    """
    from types import SimpleNamespace

    from pxr import Usd

    return SimpleNamespace(compose=lambda text: text, stage=Usd.Stage.Open(key))


def test_defaults() -> None:
    """Verify defaults."""
    arguments = parse_arguments(["--serve"])
    assert arguments.scene == str(DEFAULT_SCENE) and Path(arguments.scene).is_file()
    assert (arguments.port, arguments.ui_backend) == (8214, "native")
    assert parse_arguments(["--host", "localhost"]).host == "localhost"
    assert arguments.view_resolution == (1280, 720) and arguments.viewport_rate == RationalRate(60)


@pytest.mark.parametrize(
    "argv",
    [
        ["--viewport-hz", "0"],
        ["--viewport-hz", "nan"],
        ["--view-resolution", "wide"],
        ["--host", "0.0.0.0"],
        ["--host", "::1"],
        ["--read-only-content", "--content-writes"],
        ["--renderer", "metal"],
        ["--visualizer", "debug"],
        ["--visualizer", "=http://127.0.0.1:8000"],
        ["--visualizer", "debug=https://example.com"],
        ["--visualizer", "log=http://127.0.0.1:8000", "--visualizer", "log=http://127.0.0.1:8001"],
    ],
)
def test_invalid_arguments_exit(argv: list[str]) -> None:
    """Verify invalid arguments exit.

    Args:
        argv: Test input for argv.
    """
    with pytest.raises(SystemExit):
        parse_arguments(argv)


def test_visualizer_arguments() -> None:
    """Keep unique visualizers and preserve query strings."""
    first = "http://127.0.0.1:8000/?view=1"
    second = "http://127.0.0.1:8001"
    arguments = parse_arguments(["--visualizer", f"a={first}", "--visualizer", f"b={second}"])
    assert arguments.visualizer == {"a": first, "b": second}


def test_preloaded_renderers_default_to_none_and_accept_only_known_renderers() -> None:
    """Open no extra renderer by default, accept several, and reject unknown ones."""
    assert parse_arguments([]).preload_renderers == []
    assert parse_arguments(["--preload-renderers", "lite.gl", "full.rtx"]).preload_renderers == ["lite.gl", "full.rtx"]
    with pytest.raises(SystemExit):
        parse_arguments(["--preload-renderers", "metal"])


def test_resolutions() -> None:
    """Verify resolutions."""
    assert parse_resolution("640X480") == (640, 480)
    for text in ("640", "0x480", "ax480", ""):
        with pytest.raises(ValueError):
            parse_resolution(text)


def test_only_the_web_backend_serves_the_client() -> None:
    """Verify only the web backend serves the client."""
    assert client_roots_for_backend("native") == []
    roots = dict(client_roots_for_backend("web"))
    assert roots == {"/app/": APP_CLIENT_ROOT, "/": renderer_directory()}
    assert (roots["/"] / "index.html").is_file() and (roots["/app/"] / "index.js").is_file()


def test_scene_metadata(tmp_path: Path) -> None:
    """Verify scene metadata.

    Args:
        tmp_path: Temporary directory for this test.
    """
    assert read_scene_metadata(DEFAULT_SCENE) == SceneMetadata("Z", 1.0)
    centimeters = tmp_path / "cm.usda"
    centimeters.write_text('#usda 1.0\n(\n    metersPerUnit = 0.01\n    upAxis = "Y"\n)\n')
    metadata = read_scene_metadata(centimeters)
    assert metadata == SceneMetadata("Y", 0.01) and metadata.up_vector == (0.0, 1.0, 0.0)
    binary = tmp_path / "scene.usdc"
    binary.write_bytes(b"PXR-USDC")
    assert read_scene_metadata(binary) == SceneMetadata()
    assert read_scene_metadata(tmp_path / "missing.usda") == SceneMetadata()


@pytest.mark.parametrize("extension", ["usda", "usdc"])
@pytest.mark.parametrize(
    "text,expected",
    [
        (
            '#usda 1.0\n# upAxis = "Y" metersPerUnit = 0.01\n( upAxis = "Z"\n metersPerUnit = 1 )\n',
            SceneMetadata("Z", 1.0),
        ),
        (
            "#usda 1.0\n#" + "x" * 17000 + '\n( upAxis = "Y"\n metersPerUnit = 0.01 )\n',
            SceneMetadata("Y", 0.01),
        ),
        (
            '#usda 1.0\ndef Xform "World" {\n custom string upAxis = "Y"\n' " custom double metersPerUnit = 0.01\n}\n",
            SceneMetadata(),
        ),
    ],
    ids=["comment", "long-header", "prim-attributes"],
)
def test_scene_metadata_reads_only_root_fields(
    tmp_path: Path, extension: str, text: str, expected: SceneMetadata
) -> None:
    """Text and binary scenes use root metadata, independent of comments and prim attributes."""
    from pxr import Sdf

    source = tmp_path / "source.usda"
    source.write_text(text)
    path = source
    if extension == "usdc":
        path = tmp_path / "source.usdc"
        assert Sdf.Layer.FindOrOpen(str(source)).Export(str(path))
    original = path.read_bytes()
    metadata = read_scene_metadata(path)
    assert metadata == expected
    wrapper = Sdf.Layer.CreateAnonymous()
    assert wrapper.ImportFromString(root_layer(path, [], metadata))
    assert wrapper.pseudoRoot.GetInfo("upAxis") == expected.up_axis
    assert wrapper.pseudoRoot.GetInfo("metersPerUnit") == expected.meters_per_unit
    assert path.read_bytes() == original


@pytest.mark.parametrize("units", [0.0, -1.0, float("inf"), float("nan")])
@pytest.mark.parametrize("extension", ["usda", "usdc"])
def test_scene_metadata_keeps_safe_unit_fallback(tmp_path: Path, extension: str, units: float) -> None:
    """Invalid unit scales retain the viewer's existing one-meter fallback."""
    from pxr import Sdf

    path = tmp_path / f"invalid-units.{extension}"
    layer = Sdf.Layer.CreateNew(str(path))
    layer.pseudoRoot.SetInfo("metersPerUnit", units)
    layer.Save()
    assert read_scene_metadata(path) == SceneMetadata()


@pytest.mark.parametrize("flag", ["--views", "--max-clients"])
def test_fixed_allocation_flags_are_no_longer_accepted(flag: str) -> None:
    """A valid old bank size must not configure the on-demand viewer.

    Args:
        flag: Removed fixed-allocation option.
    """
    with pytest.raises(SystemExit):
        parse_arguments([flag, "8"])


def test_each_viewport_spec_owns_a_perspective_camera() -> None:
    """Any newly allocated identity gets its own Perspective camera and product."""
    first = dynamic_viewport_spec(0, (320, 240))
    later = dynamic_viewport_spec(21, (800, 600))
    assert first.standard_view == later.standard_view == "perspective"
    assert first.camera != later.camera and first.product != later.product
    assert later.camera == "/ViewerCameras/Viewport_21/Camera"
    assert later.product == "/ViewerCameras/Viewport_21/Product"
    assert later.resolution == (800, 600) and later.distance == pytest.approx(15.0)


def test_empty_root_layer_authors_only_the_clone_template(tmp_path: Path) -> None:
    """Startup has a hidden template but no allocated pane cameras or products.

    Args:
        tmp_path: Temporary directory for this test.
    """
    text = root_layer(DEFAULT_SCENE, [], SceneMetadata())
    assert f"subLayers = [@{DEFAULT_SCENE.resolve().as_posix()}@]" in text
    assert 'def Scope "Template"' in text and "Viewport_" not in text
    assert text.count("def Camera") == text.count("def RenderProduct") == text.count("def RenderVar") == 1
    with pytest.raises(ValueError):
        root_layer(tmp_path / "a@b.usda", [], SceneMetadata())


def test_reset_wrapper_restores_only_current_allocations() -> None:
    """Sparse open pane identities survive a reset without recreating closed panes."""
    specs = [dynamic_viewport_spec(i, (320, 240)) for i in (1, 7)]
    text = root_layer(DEFAULT_SCENE, specs, SceneMetadata("Y", 0.01))
    assert 'upAxis = "Y"' in text and "metersPerUnit = 0.01" in text
    assert 'def Scope "Viewport_0"' not in text
    for spec in specs:
        assert f"rel camera = <{spec.camera}>" in text
        assert f"rel orderedVars = [<{spec.product}/LdrColor>]" in text
    assert text.count("def RenderProduct") == 3  # The template and the two existing panes.
    assert text.count("def RenderVar") == 3, "viewer products must not acquire scene-camera AOVs"
    assert "uniform int2 resolution = (320, 240)" in text
    assert "float2 clippingRange = (1.0, 10000000.0)" in text


def test_the_dynamic_root_layer_composes_on_ovstage() -> None:
    """The same wrapper used at runtime resolves scene and per-pane relationships."""
    usd_context = pytest.importorskip("isaacsim.context.usd")
    pytest.importorskip("isaacsim.rendering.full.rtx")
    stage = usd_context.make_usd_context(usd_context.Backend.OVSTAGE)
    spec = dynamic_viewport_spec(7, (320, 240))
    stage.create_from_string(root_layer(DEFAULT_SCENE, [spec], read_scene_metadata(DEFAULT_SCENE)))
    try:
        assert stage.read(["/World/Cube", spec.camera, spec.product], "usd-prim-type") == [
            "Cube",
            "Camera",
            "RenderProduct",
        ]
        from isaacsim.simulation import make_simulation

        with make_simulation(stage.stage_id) as simulation:
            simulation.create()
            assert stage.read([spec.product], "camera") == [[spec.camera]]
            assert stage.read([spec.product], "orderedVars") == [[f"{spec.product}/LdrColor"]]
    finally:
        stage.close()


def test_content_writes_default_on_only_with_the_electron_window() -> None:
    """Verify content writes default on only with the electron window."""
    assert content_writes_enabled(parse_arguments(["--ui-backend", "native"]))
    assert not content_writes_enabled(parse_arguments(["--ui-backend", "web"]))
    assert content_writes_enabled(parse_arguments(["--ui-backend", "web", "--content-writes"]))
    assert not content_writes_enabled(parse_arguments(["--ui-backend", "native", "--read-only-content"]))


def test_a_busy_port_reports_an_error_before_opening_the_scene(capsys: pytest.CaptureFixture[str]) -> None:
    """A second host on a busy port exits with a hint instead of loading the scene.

    Args:
        capsys: Captured process output.
    """
    import socket

    from sim_viewer import app

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as busy:
        busy.bind(("127.0.0.1", 0))
        busy.listen()
        port = busy.getsockname()[1]
        arguments = parse_arguments(["--serve", "--ui-backend", "web", "--port", str(port)])
        assert app.serve(arguments) == 2
    output = capsys.readouterr().out
    assert f"Port {port} on 127.0.0.1 is already in use" in output and "try --port 0" in output
    assert "SERVICE_READY" not in output


def test_serve_reports_the_host_status_and_time_limit(monkeypatch: pytest.MonkeyPatch) -> None:
    """The viewer serves through the framework host and returns its exit status.

    Args:
        monkeypatch: Replaces the host with a recorder.
    """
    from unittest.mock import Mock

    from sim_viewer import app

    host = Mock()
    host.serve.return_value = 143
    monkeypatch.setattr(app, "build_host", lambda arguments: host)
    assert app.serve(parse_arguments(["--serve", "--ui-backend", "web", "--seconds", "2"])) == 143
    host.serve.assert_called_once()
    assert host.serve.call_args.kwargs["seconds"] == 2.0


def test_binary_scene_preserves_authored_axis_and_units(tmp_path: Path) -> None:
    """Keep binary USD camera and motion conventions consistent with text scenes.

    Args:
        tmp_path: Isolated temporary directory.
    """
    from pxr import Sdf
    from sim_viewer.scene import read_scene_metadata

    scene = tmp_path / "scene.usdc"
    layer = Sdf.Layer.CreateNew(str(scene))
    layer.pseudoRoot.SetInfo("upAxis", "Y")
    layer.pseudoRoot.SetInfo("metersPerUnit", 0.01)
    layer.Save()
    metadata = read_scene_metadata(scene)
    assert metadata.up_axis == "Y"
    assert metadata.meters_per_unit == 0.01


@pytest.mark.parametrize("hz", ["0.3333333", "59.9400599", "1000000001", "inf", "nan", "0", "-1"])
def test_invalid_viewport_rates_report_cli_errors(hz: str, capsys: pytest.CaptureFixture[str]) -> None:
    """Unsupported frequencies fail during parsing with a usage error instead of a traceback.

    Args:
        hz: Invalid frequency argument.
        capsys: Captured command-line output.
    """
    with pytest.raises(SystemExit) as error:
        parse_arguments(["--viewport-hz", hz])
    assert error.value.code == 2
    stderr = capsys.readouterr().err
    assert "--viewport-hz:" in stderr
    assert "Traceback" not in stderr


def test_viewport_rate_conversion_happens_in_parser() -> None:
    """The host receives a validated exact frequency, including fractional decimal rates."""
    assert parse_arguments(["--viewport-hz", "29.97"]).viewport_rate == RationalRate(2997, 100)
    assert parse_arguments(["--viewport-hz", "0.5"]).viewport_rate == RationalRate(1, 2)


@pytest.mark.parametrize(
    ("presentation", "platform", "codec", "device_frames"),
    [
        ("gpu", "linux", "auto", True),
        ("gpu", "linux", "jpeg", True),
        ("gpu", "linux", "png", False),
        ("gpu", "win32", "auto", False),
        ("gpu", "darwin", "auto", False),
        ("gpu", "win32", "png", False),
        ("gpu", "darwin", "png", False),
        ("auto", "linux", "auto", True),
        ("auto", "linux", "png", False),
        ("auto", "win32", "auto", True),
        ("auto", "darwin", "auto", True),
        ("webrtc", "linux", "png", True),
        ("webrtc", "win32", "png", True),
        ("webrtc", "darwin", "auto", True),
        ("http", "linux", "auto", False),
    ],
)
def test_presentation_policy_selects_device_frame_storage(
    monkeypatch: pytest.MonkeyPatch, presentation: str, platform: str, codec: str, device_frames: bool
) -> None:
    """Keep GPU-policy fallbacks on CPU while preserving auto, HTTP, and WebRTC storage."""
    from types import SimpleNamespace
    from unittest.mock import Mock

    from sim_viewer import app

    arguments = parse_arguments(["--presentation", presentation, "--image-codec", codec])
    opener = Mock()
    monkeypatch.setattr(app.sys, "platform", platform)
    monkeypatch.setattr(app, "make_world_opener", opener)
    monkeypatch.setattr(app, "AppHost", lambda **kwargs: SimpleNamespace(**kwargs))
    app.build_host(arguments)
    assert opener.call_args.kwargs["device_frames"] is device_frames


@pytest.mark.parametrize("device_frames", [False, True])
def test_device_frame_selection_reaches_the_renderer_factory(
    monkeypatch: pytest.MonkeyPatch, device_frames: bool
) -> None:
    """Inspect the real world opener's renderer configuration without creating a renderer or GPU context."""
    import sys
    from collections.abc import Callable
    from types import ModuleType, SimpleNamespace

    import isaacsim.rendering.full.rtx as rtx
    import isaacsim.rendering.manager as backend
    import isaacsim.viewports.authoring as authoring
    from isaacsim.application.host import RendererPlan
    from sim_viewer import scene

    class ConfigurationCaptured(Exception):
        """Stop world construction at the renderer factory."""

    captured = []

    def make_renderer(config: SimpleNamespace) -> None:
        captured.append(config)
        raise ConfigurationCaptured

    def open_world(text: str, *, participants: Callable[[], object], **options: object) -> None:
        participants()

    # This configuration-only test must not register physics schemas after other tests have built USD definitions.
    monkeypatch.setitem(sys.modules, "isaacsim.physics_engines.physx", ModuleType("isaacsim.physics_engines.physx"))
    monkeypatch.setattr(backend, "RendererConfig", lambda: SimpleNamespace(device=backend.FrameDevice.CPU))
    monkeypatch.setattr(rtx, "RtxConfig", lambda: "rtx")
    monkeypatch.setattr(backend, "make_renderer", make_renderer)
    monkeypatch.setattr(authoring, "AuthoringSession", authoring_session)
    monkeypatch.setattr(scene.World, "open", staticmethod(open_world))
    opener = scene.make_world_opener([], RationalRate(60), device_frames=device_frames)
    with pytest.raises(ConfigurationCaptured):
        opener(str(DEFAULT_SCENE), lambda: None, renderer_plan=RendererPlan((TRACED,)))
    assert len(captured) == 1
    expected = backend.FrameDevice.CUDA if device_frames else backend.FrameDevice.CPU
    assert captured[0].device == expected
    assert captured[0].provider_config == "rtx"


def test_a_renderer_plan_creates_one_renderer_per_mode_with_its_products(monkeypatch: pytest.MonkeyPatch) -> None:
    """Give each planned mode its own renderer, the products assigned to it, and its own pipeline position."""
    import sys
    from collections.abc import Callable
    from types import ModuleType, SimpleNamespace

    import isaacsim.physics.manager as physics_manager
    import isaacsim.rendering.full.rtx as rtx
    import isaacsim.rendering.lite.gl as gl
    import isaacsim.rendering.manager as manager
    import isaacsim.viewports.authoring as authoring
    from isaacsim.application.host import RendererPlan
    from sim_viewer import scene

    class ParticipantsCaptured(Exception):
        """Stop world construction once the participants exist."""

    def open_world(text: str, *, participants: Callable[[], object], **options: object) -> None:
        raise ParticipantsCaptured(participants())

    monkeypatch.setitem(sys.modules, "isaacsim.physics_engines.physx", ModuleType("isaacsim.physics_engines.physx"))
    monkeypatch.setattr(physics_manager, "PhysicsConfig", SimpleNamespace)
    monkeypatch.setattr(physics_manager, "make_physics", lambda config: "physics")
    monkeypatch.setattr(manager, "make_renderer", lambda config: config)
    monkeypatch.setattr(manager, "RendererConfig", SimpleNamespace)
    monkeypatch.setattr(rtx, "RtxConfig", lambda: "rtx")
    monkeypatch.setattr(gl, "GlConfig", lambda: "gl")
    monkeypatch.setattr(authoring, "AuthoringSession", authoring_session)
    monkeypatch.setattr(scene.World, "open", staticmethod(open_world))
    specs = [dynamic_viewport_spec(index, (64, 48)) for index in range(3)]
    traced, lit = TRACED, GL
    plan = RendererPlan((lit, traced), {specs[1].product: traced})
    opener = scene.make_world_opener(specs, RationalRate(60))
    with pytest.raises(ParticipantsCaptured) as captured:
        opener(str(ANIMATED_SCENE), lambda: None, renderer_plan=plan)
    animation, physics, *renderers = captured.value.args[0]
    assert (animation.identity, animation.position, animation.simulation) == (
        "usd_animation",
        scene.POSITIONS.animation,
        True,
    )
    assert (physics.identity, physics.participant) == ("physics", "physics")
    assert [(entry.identity, entry.position, entry.participant.provider_config) for entry in renderers] == [
        ("viewport", scene.POSITIONS.renderer, "gl"),
        ("viewport_1", scene.POSITIONS.renderer + 1, "rtx"),
    ]
    # Unassigned viewports render with the default mode, the first of the plan.
    assert renderers[0].participant.render_products == [specs[0].product, specs[2].product]
    assert renderers[1].participant.render_products == [specs[1].product]
    with pytest.raises(ValueError, match="Unknown renderer: metal"):
        opener(str(DEFAULT_SCENE), lambda: None, renderer_plan=RendererPlan((scene.RendererMode("metal", "Lit"),)))


def test_a_viewer_offers_vulkan_where_it_is_installed(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Offer only Lit for lite.vk, and omit it where it is not built or cannot load."""
    import importlib
    import importlib.util
    import sys
    from types import ModuleType

    from sim_viewer import scene

    find_spec = importlib.util.find_spec
    # Stand in for the package, which only some platforms build, to inspect the offered settings.
    lite = ModuleType("isaacsim.rendering.lite.vk")
    lite.VkConfig = lambda: "lite"
    lite_tier = importlib.import_module("isaacsim.rendering.lite")
    monkeypatch.setitem(sys.modules, "isaacsim.rendering.lite.vk", lite)
    monkeypatch.setattr(lite_tier, "vk", lite, raising=False)

    def modes(installed: bool) -> list[RendererMode]:
        def spec(name: str, *arguments: object) -> object:
            if name == "isaacsim.rendering.lite.vk":
                return object() if installed else None
            return find_spec(name, *arguments)

        monkeypatch.setattr(importlib.util, "find_spec", spec)
        return list(scene.available_renderer_modes())

    assert [mode.renderer for mode in modes(False)] == ["full.rtx", "lite.gl"]
    assert scene.available_renderers() == ("full.rtx", "lite.gl")
    # Where lite.vk is not built, asking for it is a command-line error rather than a failed world.
    for arguments in (["--renderer", "lite.vk"], ["--preload-renderers", "lite.vk"]):
        with pytest.raises(SystemExit):
            parse_arguments(arguments)
    offered = modes(True)
    assert [(mode.renderer, mode.mode, mode.settings) for mode in offered] == [
        ("full.rtx", "RealTimePathTracing", None),
        ("lite.vk", "Lit", "lite"),
        ("lite.gl", "OpenGL", None),
    ]
    arguments = parse_arguments(["--renderer", "lite.vk", "--preload-renderers", "full.rtx", "lite.gl"])
    assert (arguments.renderer, arguments.preload_renderers) == ("lite.vk", ["full.rtx", "lite.gl"])
    # An installed lite.vk that fails to load is left out with a warning, so the other renderers still start.
    monkeypatch.setitem(sys.modules, "isaacsim.rendering.lite.vk", None)
    monkeypatch.delattr(lite_tier, "vk", raising=False)
    capsys.readouterr()
    assert [mode.renderer for mode in modes(True)] == ["full.rtx", "lite.gl"]
    assert "The Vulkan renderer is installed but cannot be loaded" in capsys.readouterr().err


def test_a_vulkan_mode_creates_a_vulkan_renderer_with_host_frames(monkeypatch: pytest.MonkeyPatch) -> None:
    """Create Vulkan renderers with the mode's settings and host frames, also beside full.rtx renderers."""
    import sys
    from collections.abc import Callable
    from types import ModuleType, SimpleNamespace

    import isaacsim.physics.manager as physics_manager
    import isaacsim.rendering.full.rtx as rtx
    import isaacsim.rendering.lite.gl as gl
    import isaacsim.rendering.manager as manager
    import isaacsim.viewports.authoring as authoring
    from isaacsim.application.host import RendererPlan
    from sim_viewer import scene

    class ParticipantsCaptured(Exception):
        """Stop world construction once the participants exist."""

    def open_world(text: str, *, participants: Callable[[], object], **options: object) -> None:
        raise ParticipantsCaptured(participants())

    monkeypatch.setitem(sys.modules, "isaacsim.physics_engines.physx", ModuleType("isaacsim.physics_engines.physx"))
    monkeypatch.setattr(physics_manager, "PhysicsConfig", SimpleNamespace)
    monkeypatch.setattr(physics_manager, "make_physics", lambda config: "physics")
    monkeypatch.setattr(manager, "make_renderer", lambda config: config)
    monkeypatch.setattr(manager, "RendererConfig", lambda: SimpleNamespace(device=manager.FrameDevice.CPU))
    monkeypatch.setattr(rtx, "RtxConfig", lambda: "rtx")
    monkeypatch.setattr(gl, "GlConfig", lambda: "gl")
    monkeypatch.setattr(authoring, "AuthoringSession", authoring_session)
    monkeypatch.setattr(scene.World, "open", staticmethod(open_world))
    specs = [dynamic_viewport_spec(index, (64, 48)) for index in range(2)]
    # The settings stand in for a VkConfig, which only some platforms build.
    traced, raster, lit = TRACED, RendererMode("lite.vk", "Lit", settings="lite"), GL
    opener = scene.make_world_opener(specs, RationalRate(60), device_frames=True)
    with pytest.raises(ParticipantsCaptured) as captured:
        opener(str(ANIMATED_SCENE), lambda: None, renderer_plan=RendererPlan((raster, lit), {specs[1].product: lit}))
    animation, physics, *renderers = captured.value.args[0]
    assert (animation.identity, physics.identity) == ("usd_animation", "physics")
    # The Vulkan renderer applies the mode's settings.
    assert [(entry.identity, entry.participant.provider_config) for entry in renderers] == [
        ("viewport", "lite"),
        ("viewport_1", "gl"),
    ]
    # Vulkan has no CUDA interop, so device frames stay off even when presentation asks for them.
    assert renderers[0].participant.device == manager.FrameDevice.CPU
    assert renderers[0].participant.render_products == [specs[0].product]
    # Each viewport can use its own renderer, full.rtx and lite.vk included.
    with pytest.raises(ParticipantsCaptured) as captured:
        opener(
            str(ANIMATED_SCENE),
            lambda: None,
            renderer_plan=RendererPlan((traced, raster, lit), {specs[0].product: raster, specs[1].product: lit}),
        )
    animation, physics, *renderers = captured.value.args[0]
    assert (animation.identity, physics.identity) == ("usd_animation", "physics")
    assert [entry.participant.provider_config for entry in renderers] == ["rtx", "lite", "gl"]
    assert [entry.participant.device for entry in renderers[:2]] == [manager.FrameDevice.CUDA, manager.FrameDevice.CPU]


def test_world_opener_plays_animation_from_the_authored_start(monkeypatch: pytest.MonkeyPatch) -> None:
    """The opener samples USD animation at the world's rate, starting where the scene's timing metadata says.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
    """
    import isaacsim.usd.ovstage as usd_ovstage
    import isaacsim.viewports.authoring as authoring
    from isaacsim.application.host import RendererPlan
    from sim_viewer import scene

    class AnimationCapturedError(Exception):
        """Stop world construction once the animation participant is created."""

    captured = []

    def make_usd_animation(config: usd_ovstage.UsdAnimationConfig) -> None:
        captured.append((config.rate, config.start_time_seconds))
        raise AnimationCapturedError

    monkeypatch.setattr(usd_ovstage, "make_usd_animation", make_usd_animation)
    monkeypatch.setattr(authoring, "AuthoringSession", authoring_session)
    opener = scene.make_world_opener([], RationalRate(60))
    with pytest.raises(AnimationCapturedError):
        opener(str(ANIMATED_SCENE), lambda: None, renderer_plan=RendererPlan((TRACED,)))
    # No explicit start: the participant reads the authored start from the stage the wrapper composes.
    assert captured == [(RationalRate(60), None)]


def spline_in_instance_scene(folder: Path) -> Path:
    """Write a scene whose only animated value is a spline inside an instanceable reference, without time samples.

    Args:
        folder: Folder for the scene and its referenced asset.

    Returns:
        The scene path.
    """
    from pxr import Ts, Usd, UsdGeom

    asset = Usd.Stage.CreateNew(str(folder / "animated_cube.usda"))
    UsdGeom.SetStageUpAxis(asset, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(asset, 1)
    asset.SetDefaultPrim(UsdGeom.Xform.Define(asset, "/Asset").GetPrim())
    size = Ts.Spline()
    size.SetKnot(Ts.Knot(time=0, value=1.0))
    size.SetKnot(Ts.Knot(time=24, value=2.0))
    UsdGeom.Cube.Define(asset, "/Asset/Cube").GetSizeAttr().SetSpline(size)
    asset.Save()
    scene = Usd.Stage.CreateNew(str(folder / "instanced.usda"))
    UsdGeom.SetStageUpAxis(scene, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(scene, 1)
    instance = UsdGeom.Xform.Define(scene, "/World/Cube").GetPrim()
    instance.GetReferences().AddReference("./animated_cube.usda")
    instance.SetInstanceable(True)
    scene.Save()
    return folder / "instanced.usda"


@pytest.mark.parametrize("animated", [False, True])
def test_only_a_scene_with_values_over_time_plays_usd_animation(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, animated: bool
) -> None:
    """Play USD animation only in a scene with values that vary over time, also by a spline inside an instance.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
        tmp_path: Folder for the instanced scene.
        animated: Whether to open a spline inside an instance rather than the static default scene.
    """
    import sys
    from collections.abc import Callable
    from types import ModuleType, SimpleNamespace

    import isaacsim.physics.manager as physics_manager
    import isaacsim.rendering.full.rtx as rtx
    import isaacsim.rendering.manager as manager
    import isaacsim.viewports.authoring as authoring
    from isaacsim.application.host import RendererPlan
    from sim_viewer import scene

    class ParticipantsCaptured(Exception):
        """Stop world construction once the participants exist."""

    def open_world(text: str, *, participants: Callable[[], object], **options: object) -> None:
        raise ParticipantsCaptured(participants())

    monkeypatch.setitem(sys.modules, "isaacsim.physics_engines.physx", ModuleType("isaacsim.physics_engines.physx"))
    monkeypatch.setattr(physics_manager, "PhysicsConfig", SimpleNamespace)
    monkeypatch.setattr(physics_manager, "make_physics", lambda config: "physics")
    monkeypatch.setattr(manager, "make_renderer", lambda config: config)
    monkeypatch.setattr(manager, "RendererConfig", SimpleNamespace)
    monkeypatch.setattr(rtx, "RtxConfig", lambda: "rtx")
    monkeypatch.setattr(authoring, "AuthoringSession", authoring_session)
    monkeypatch.setattr(scene.World, "open", staticmethod(open_world))
    path = spline_in_instance_scene(tmp_path) if animated else DEFAULT_SCENE
    with pytest.raises(ParticipantsCaptured) as captured:
        scene.make_world_opener([], RationalRate(60))(str(path), lambda: None, renderer_plan=RendererPlan((TRACED,)))
    expected = ["usd_animation", "physics", "viewport"] if animated else ["physics", "viewport"]
    assert [entry.identity for entry in captured.value.args[0]] == expected
