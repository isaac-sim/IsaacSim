# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Compose independent viewport, inspection, and editing services on a real CPU world."""

from __future__ import annotations

import os
from collections.abc import Iterator
from pathlib import Path

import isaacsim.physics_engines.physx  # noqa: F401 - register schemas before any test populates OVStage
import pytest
from isaacsim.application.host import (
    PipelinePositions,
    RendererMode,
    RendererPicker,
    RendererPlan,
    SelectionManipulation,
    ViewportSpec,
    World,
    attach_editing,
    attach_inspection,
    attach_viewports,
)
from isaacsim.common.interfaces import Query
from isaacsim.context.usd import make_scene_root_layer
from isaacsim.simulation import RationalRate
from isaacsim.viewports.authoring import AuthoringSession
from pxr import Sdf

RESOURCE_ROOT = Path(os.environ.get("ISAACSIM_TEST_RESOURCE_ROOT", Path(__file__).resolve().parents[2]))
SCENE = RESOURCE_ROOT / "resources/tests/falling_cube.usda"
TEMPLATE = "/Viewers/Template"
INITIAL = ViewportSpec(index=0, product="/Viewers/Initial/Product", camera="/Viewers/Initial/Camera")


def _viewer_tree(name: str) -> str:
    root = f"/Viewers/{name}"
    return f"""
    def Scope "{name}"
    {{
        def Camera "Camera" {{}}
        def RenderProduct "Product"
        {{
            rel camera = <{root}/Camera>
            uniform int2 resolution = (64, 64)
        }}
    }}
"""


def _root_layer() -> str:
    """Compose the falling cube under a root layer that carries its stage metadata, with the viewport template.

    Returns:
        The root layer as USDA.
    """
    # Stage metadata does not compose through sublayers, so the root carries the scene's own.
    layer = make_scene_root_layer(str(SCENE))
    viewers = Sdf.Layer.CreateAnonymous()
    viewers.ImportFromString(
        f'#usda 1.0\ndef Scope "Viewers"\n{{\n{_viewer_tree("Template")}\n{_viewer_tree("Initial")}\n}}\n'
    )
    Sdf.CopySpec(viewers, "/Viewers", layer, "/Viewers")
    return layer.ExportToString()


ROOT_LAYER = _root_layer()


class RecordingRenderer:
    """Stands in for a native renderer participant: records product registration and demand."""

    def __init__(self) -> None:
        self.calls: list[tuple[str, ...]] = []

    def add_product(self, product: str) -> None:
        """Record a registered product.

        Args:
            product: RenderProduct path.
        """
        self.calls.append(("add", product))

    def remove_product(self, product: str) -> None:
        """Record a released product.

        Args:
            product: RenderProduct path.
        """
        self.calls.append(("remove", product))

    def set_product_enabled(self, product: str, enabled: bool) -> None:
        """Record product demand.

        Args:
            product: RenderProduct path.
            enabled: Whether the product renders.
        """
        self.calls.append(("enabled", product, str(enabled)))

    def set_provider_config(self, settings: object) -> None:
        """Record renderer library settings.

        Args:
            settings: Settings of a render mode.
        """
        self.calls.append(("settings", str(settings)))


def _products(world: World) -> set[str]:
    return set(world.local_context.read(Query().in_("usd-prim-type", ["RenderProduct"]), "usd-path"))


@pytest.fixture
def opened() -> Iterator[tuple[World, AuthoringSession]]:
    """Open the falling cube with a viewport template, without optional services.

    Yields:
        The open world and the edit layer it was composed from.
    """
    authoring = AuthoringSession(str(SCENE))
    world = World.open(authoring.compose(ROOT_LAYER), scene=str(SCENE), rate=RationalRate(60))
    try:
        yield world, authoring
    finally:
        world.close()


def test_a_world_offers_no_optional_services_until_attached(opened: tuple[World, AuthoringSession]) -> None:
    """Every optional service is declared on a world and absent until attached.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    assert world.renderers == () and world.manipulation is None and world.manipulation_worker is None
    assert world.authoring is None and world.authoring_sync is None and world.inspection is None
    assert world.gizmo_capture is None and world.create_viewport is None and world.remove_viewport is None
    assert world.set_render_product_enabled is None and world.renderer_output_factory is None
    assert (world.viewport_specs, world.scene_render_products) == ((), ())
    assert len(world.command_sources) == 1
    assert world.command_sources[0].capture is world.external_client


@pytest.mark.parametrize("renderer_name", ["full.rtx", "lite.gl"])
def test_composing_viewports_editing_and_inspection_installs_every_service(
    opened: tuple[World, AuthoringSession], renderer_name: str
) -> None:
    """The world gets the picker of its backend, its workers, overlays, and product demand for its own slots.

    Args:
        opened: Open world and its edit layer.
        renderer_name: Renderer backend.
    """
    world, authoring = opened
    renderer = RecordingRenderer()
    attach_viewports(
        world,
        renderers={{"full.rtx": TRACED, "lite.gl": LIT}[renderer_name]: renderer},
        viewport_specs=[INITIAL],
        scene_render_products=["/Scene/Product"],
    )
    attach_editing(world, authoring=authoring, wake=lambda: None)
    attach_inspection(world, wake=lambda: None)
    default = world.renderers[0]
    assert isinstance(default.picker, RendererPicker)
    assert default.picker.capabilities["region"] is (renderer_name != "lite.gl")
    assert default.participant is renderer and default.mode.renderer == renderer_name
    assert world.authoring is authoring and world.authoring_revision == authoring.revision
    assert isinstance(world.manipulation, SelectionManipulation) and world.inspection is not None
    assert world.manipulation_worker in world.command_sources and len(world.command_sources) == 4
    assert world.gizmo_capture is not None and world.renderer_output_factory is not None
    assert world.viewport_specs == (INITIAL,) and world.scene_render_products == ("/Scene/Product",)
    # Without a template the world serves only the slots it opened with.
    assert world.create_viewport is None and world.remove_viewport is None
    world.set_render_product_enabled(INITIAL.product, False)
    world.set_render_product_enabled("/Viewers/Unknown/Product", True)
    assert renderer.calls == [("enabled", INITIAL.product, "False")]
    world.step_frame()


def test_attach_viewports_rejects_an_unknown_renderer(opened: tuple[World, AuthoringSession]) -> None:
    """An unknown backend fails before any service is attached.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    with pytest.raises(ValueError, match="Unknown renderer"):
        attach_viewports(world, renderers={RendererMode("metal", "Lit"): RecordingRenderer()})
    assert world.manipulation is None and len(world.command_sources) == 1
    assert world.command_sources[0].capture is world.external_client


@pytest.mark.parametrize("editing_order", [None, "before", "after"])
def test_client_viewports_clone_the_template_and_register_after_publication(
    opened: tuple[World, AuthoringSession], editing_order: str | None
) -> None:
    """Creating a viewport clones the template before the renderer sees its product; removing it releases both.

    Args:
        opened: Open world and its edit layer.
        editing_order: Attach editing before or after viewports, or omit it.
    """
    world, authoring = opened
    renderer = RecordingRenderer()
    if editing_order == "before":
        attach_editing(world, authoring=authoring, wake=lambda: None)
    attach_viewports(
        world,
        renderers={TRACED: renderer},
        viewport_specs=[INITIAL],
        viewport_template=TEMPLATE,
    )
    if editing_order == "after":
        attach_editing(world, authoring=authoring, wake=lambda: None)
    elif editing_order is None:
        assert world.authoring is None and world.gizmo_capture is None
    spec = ViewportSpec(index=1, product="/Viewers/Pane/Product", camera="/Viewers/Pane/Camera", resolution=(32, 24))
    pending = world.create_viewport(spec)
    assert renderer.calls == [] and spec.product not in _products(world)
    for _ in range(3):
        world.step_frame()
        if pending.done():
            break
    pending.result(timeout=5)
    assert renderer.calls == [("add", spec.product)] and spec.product in _products(world)
    if editing_order is not None:
        assert spec.product in world.gizmo_capture.products
    # Demand reaches a registered product; recreating it is already complete.
    world.set_render_product_enabled(spec.product, True)
    assert renderer.calls[-1] == ("enabled", spec.product, "True")
    assert world.create_viewport(spec).result(timeout=0) is None

    world.remove_viewport(spec)
    assert renderer.calls[-1] == ("remove", spec.product)
    if editing_order is not None:
        assert spec.product not in world.gizmo_capture.products
    world.set_render_product_enabled(spec.product, True)
    assert renderer.calls[-1] == ("remove", spec.product)
    world.step_frame()
    assert spec.product not in _products(world) and INITIAL.product in _products(world)


@pytest.mark.parametrize("published", [True, False])
def test_reuse_viewport_paths_before_removal_is_published(
    opened: tuple[World, AuthoringSession], published: bool
) -> None:
    """Keep the old removal ahead of a new clone that reuses the same camera and product.

    Args:
        opened: World with a viewport template.
        published: Replace an existing product or cancel its creation before the first activation.
    """
    world, _ = opened
    renderer = RecordingRenderer()
    attach_viewports(
        world,
        renderers={TRACED: renderer},
        viewport_specs=[INITIAL],
        viewport_template=TEMPLATE,
    )
    old = INITIAL if published else ViewportSpec(index=1, product="/Viewers/A/Product", camera="/Viewers/A/Camera")
    pending = [] if published else [world.create_viewport(old)]
    world.remove_viewport(old)
    new = ViewportSpec(index=2, product=old.product, camera=old.camera, resolution=(32, 24))
    pending.append(world.create_viewport(new))
    _step_until(world, *pending)
    expected = [("remove", old.product)] if published else []
    assert renderer.calls == [*expected, ("add", new.product)]
    assert tuple(world.local_context.read([new.product], "resolution").numpy()[0]) == new.resolution


def test_a_viewport_removed_before_its_clone_publishes_leaves_others_intact(
    opened: tuple[World, AuthoringSession],
) -> None:
    """Removing a pane whose clone has not published releases nothing it never registered.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    renderer = RecordingRenderer()
    attach_viewports(
        world,
        renderers={TRACED: renderer},
        viewport_template=TEMPLATE,
    )
    first = ViewportSpec(index=1, product="/Viewers/A/Product", camera="/Viewers/A/Camera")
    second = ViewportSpec(index=2, product="/Viewers/B/Product", camera="/Viewers/B/Camera")
    abandoned = world.create_viewport(first)
    kept = world.create_viewport(second)
    world.remove_viewport(first)
    for _ in range(10):
        world.step_frame()
        if kept.done() and abandoned.done():
            break
    kept.result(timeout=5)
    # The superseded clone's registration completes without registering anything.
    assert abandoned.exception(timeout=5) is None
    assert renderer.calls == [("add", second.product)]
    products = _products(world)
    assert second.product in products and first.product not in products


TRACED = RendererMode("full.rtx", "RealTimePathTracing")
LIT = RendererMode("lite.gl", "OpenGL")
LITE_LIT = RendererMode("lite.vk", "Lit", settings="lit")
LITE_DIFFUSE = RendererMode("lite.vk", "Diffuse", settings="diffuse")
#: Settings of another renderer, which never share a participant with lite.vk modes.
LITE_LIT_OTHER = RendererMode("lite.gl", "Lit", settings="lit")


def test_a_renderer_plan_assigns_products_to_its_modes_and_refuses_inconsistent_plans() -> None:
    """Render unassigned products with the first mode, compare plans by value, and refuse modes it does not open."""
    plan = RendererPlan([TRACED, LIT], {"/A": LIT})
    assert plan.modes == (TRACED, LIT) and plan.default == TRACED
    assert (plan.mode_of("/A"), plan.mode_of("/B")) == (LIT, TRACED)
    assert plan.products_of(TRACED, ["/A", "/B", "/C"]) == ["/B", "/C"]
    assert plan.products_of(LIT, ["/A", "/B"]) == ["/A"]
    assert plan == RendererPlan((TRACED, LIT), {"/A": LIT}) and hash(plan) == hash(RendererPlan((TRACED, LIT)))
    assert plan != RendererPlan((TRACED, LIT))
    with pytest.raises(TypeError):
        plan.assignment["/B"] = LIT  # type: ignore[index] - the plan is immutable
    with pytest.raises(ValueError, match="at least one render mode"):
        RendererPlan(())
    with pytest.raises(ValueError, match="must not repeat"):
        RendererPlan((TRACED, TRACED))
    with pytest.raises(ValueError, match=r"assigns modes it does not open: OpenGL \(lite\.gl\)"):
        RendererPlan((TRACED,), {"/A": LIT})
    # Modes with settings of one renderer share its participant, so a world runs one of them.
    with pytest.raises(ValueError, match=r"runs one mode of lite\.vk with settings"):
        RendererPlan((TRACED, LITE_LIT, LITE_DIFFUSE))
    # Modes without settings each have a participant, even of one renderer.
    assert RendererPlan((TRACED, RendererMode("full.rtx", "Lit"))).modes[1] == RendererMode("full.rtx", "Lit")
    assert LITE_LIT.shares_participant(LITE_DIFFUSE) and not LITE_LIT.shares_participant(LITE_LIT_OTHER)
    assert not RendererMode("lite.vk", "Lit").shares_participant(LITE_DIFFUSE)


def _step_until(world: World, *pending: object) -> None:
    """Step frames until every future in ``pending`` completes.

    Args:
        world: World to step.
        *pending: Futures returned by viewport operations.
    """
    for _ in range(10):
        if all(future.done() for future in pending):
            break
        world.step_frame()
    for future in pending:
        future.result(timeout=5)


def test_each_renderer_renders_its_planned_products_and_a_move_applies_at_the_capture_boundary(
    opened: tuple[World, AuthoringSession],
) -> None:
    """Route registration and demand to each product's renderer, and move a product between renderers between frames.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    rtx, gl = RecordingRenderer(), RecordingRenderer()
    plan = RendererPlan((TRACED, LIT), {INITIAL.product: LIT})
    attach_viewports(
        world,
        renderers={TRACED: rtx, LIT: gl},
        renderer_plan=plan,
        viewport_specs=[INITIAL],
        viewport_template=TEMPLATE,
    )
    assert [attached.mode for attached in world.renderers] == [TRACED, LIT]
    assert (world.renderers[0].participant, world.renderers[0].mode) == (rtx, TRACED)
    assert world.renderers[0].picker.capabilities["region"]
    attached = world.renderer_of(INITIAL.product)
    assert (attached.participant, attached.mode, attached.picker.capabilities["region"]) == (gl, LIT, False)
    assert world.renderer_of("/Scene/Product").participant is rtx
    world.set_render_product_enabled(INITIAL.product, True)
    assert gl.calls == [("enabled", INITIAL.product, "True")] and rtx.calls == []

    # A move waits for the capture participant, so renderers never change products during a frame.
    moved = world.move_viewport(INITIAL, TRACED)
    assert world.renderer_of(INITIAL.product).participant is gl
    _step_until(world, moved)
    assert gl.calls[-1] == ("remove", INITIAL.product)
    # The product keeps its demand on its new renderer.
    assert rtx.calls == [("add", INITIAL.product), ("enabled", INITIAL.product, "True")]
    assert world.renderer_of(INITIAL.product).participant is rtx and INITIAL.product not in world.product_renderers

    # Moves of one viewport coalesce: only the newest one applies.
    rtx.calls.clear()
    gl.calls.clear()
    _step_until(world, world.move_viewport(INITIAL, LIT), world.move_viewport(INITIAL, TRACED))
    assert rtx.calls == [] and gl.calls == []

    # A pane moved right after it is created registers with the default renderer first, then moves.
    pane = ViewportSpec(index=1, product="/Viewers/Pane/Product", camera="/Viewers/Pane/Camera")
    created = world.create_viewport(pane)
    _step_until(world, created, world.move_viewport(pane, LIT))
    assert rtx.calls == [("add", pane.product), ("remove", pane.product)]
    assert gl.calls == [("add", pane.product), ("enabled", pane.product, "False")]
    assert world.renderer_of(pane.product).participant is gl
    rtx.calls.clear()
    world.remove_viewport(pane)
    assert gl.calls[-1] == ("remove", pane.product) and pane.product not in world.product_renderers
    # A move of a removed pane fails and assigns nothing.
    with pytest.raises(ValueError, match="was removed"):
        _step_until(world, world.move_viewport(pane, LIT))
    assert rtx.calls == [] and world.renderer_of(pane.product).participant is rtx
    with pytest.raises(ValueError, match=r"Lit \(full\.rtx\) is not open in this world"):
        world.move_viewport(INITIAL, RendererMode("full.rtx", "Lit"))


def test_a_mode_that_shares_a_participant_applies_its_settings_to_every_product_it_renders(
    opened: tuple[World, AuthoringSession],
) -> None:
    """Switch a participant's settings at the capture boundary, relabel its products, and move a product onto it.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    lite, rtx = RecordingRenderer(), RecordingRenderer()
    pane = ViewportSpec(index=1, product="/Viewers/Pane/Product", camera="/Viewers/Pane/Camera")
    attach_viewports(
        world,
        renderers={LITE_LIT: lite, TRACED: rtx},
        renderer_plan=RendererPlan((LITE_LIT, TRACED), {INITIAL.product: TRACED}),
        viewport_specs=[INITIAL],
        viewport_template=TEMPLATE,
    )
    _step_until(world, world.create_viewport(pane))
    lite.calls.clear()
    default = world.renderers[0]

    # A pane on the shared participant only applies the settings; the scene's products switch with it.
    switched = world.move_viewport(pane, LITE_DIFFUSE)
    assert world.renderers[0] is default
    _step_until(world, switched)
    assert lite.calls == [("settings", "diffuse")] and rtx.calls == []
    assert [attached.mode for attached in world.renderers] == [LITE_DIFFUSE, TRACED]
    assert world.renderer_of(pane.product).mode == LITE_DIFFUSE
    assert world.renderer_of("/Scene/Product").participant is lite
    assert world.renderer_of(INITIAL.product).mode == TRACED

    # A pane on another renderer moves onto the participant after its settings apply.
    lite.calls.clear()
    _step_until(world, world.move_viewport(INITIAL, LITE_LIT))
    assert lite.calls == [("settings", "lit"), ("add", INITIAL.product), ("enabled", INITIAL.product, "True")]
    assert rtx.calls[-1] == ("remove", INITIAL.product)
    assert world.renderer_of(INITIAL.product).mode == LITE_LIT and INITIAL.product not in world.product_renderers
    assert world.renderers[0].mode == LITE_LIT

    # Settings the participant rejects keep its mode and leave the product where it was.
    def reject(settings: object) -> None:
        raise RuntimeError("settings rejected")

    lite.set_provider_config = reject
    _step_until(world, world.move_viewport(INITIAL, TRACED))
    rejected = world.move_viewport(INITIAL, LITE_DIFFUSE)
    for _ in range(10):
        if rejected.done():
            break
        world.step_frame()
    assert isinstance(rejected.exception(timeout=5), RuntimeError)
    assert world.renderers[0].mode == LITE_LIT and world.renderer_of(INITIAL.product).mode == TRACED
    with pytest.raises(ValueError, match=r"Lit \(lite\.gl\) is not open in this world"):
        world.move_viewport(INITIAL, LITE_LIT_OTHER)


def test_a_world_with_one_renderer_with_settings_offers_moves_between_its_modes(
    opened: tuple[World, AuthoringSession],
) -> None:
    """Offer moves to a world whose only renderer has settings, so a viewport can switch to a sibling mode.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    lite = RecordingRenderer()
    attach_viewports(world, renderers={LITE_LIT: lite}, viewport_specs=[INITIAL])
    assert world.move_viewport is not None
    _step_until(world, world.move_viewport(INITIAL, LITE_DIFFUSE))
    assert lite.calls == [("settings", "diffuse")]
    assert world.renderer_of(INITIAL.product).mode == LITE_DIFFUSE


def test_a_viewport_removed_before_its_move_applies_leaves_the_participants_settings_alone(
    opened: tuple[World, AuthoringSession],
) -> None:
    """Refuse a queued move whose viewport was removed before it applied, without applying its settings.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    lite = RecordingRenderer()
    pane = ViewportSpec(index=1, product="/Viewers/Pane/Product", camera="/Viewers/Pane/Camera")
    attach_viewports(world, renderers={LITE_LIT: lite}, viewport_specs=[INITIAL], viewport_template=TEMPLATE)
    _step_until(world, world.create_viewport(pane))
    moved = world.move_viewport(pane, LITE_DIFFUSE)
    world.remove_viewport(pane)
    with pytest.raises(ValueError, match="was removed before it moved"):
        _step_until(world, moved)
    # Every other viewport of the participant keeps rendering with its settings.
    assert not any(call[0] == "settings" for call in lite.calls)
    assert world.renderers[0].mode == LITE_LIT


def test_a_move_before_creation_or_a_failed_move_keeps_the_world_consistent(
    opened: tuple[World, AuthoringSession],
) -> None:
    """Register a pane moved before it exists with its new renderer, and keep a pane whose move fails where it was.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    rtx, gl = RecordingRenderer(), RecordingRenderer()
    attach_viewports(
        world, renderers={TRACED: rtx, LIT: gl}, renderer_plan=RendererPlan((TRACED, LIT)), viewport_template=TEMPLATE
    )
    early = ViewportSpec(index=1, product="/Viewers/Early/Product", camera="/Viewers/Early/Camera")
    _step_until(world, world.move_viewport(early, LIT))
    _step_until(world, world.create_viewport(early))
    assert gl.calls == [("add", early.product)] and rtx.calls == []
    assert world.renderer_of(early.product).participant is gl

    def broken(product: str) -> None:
        raise RuntimeError("renderer closed")

    gl.calls.clear()
    world.set_render_product_enabled(early.product, True)
    rtx.add_product = broken
    failed = world.move_viewport(early, TRACED)
    for _ in range(10):
        if failed.done():
            break
        world.step_frame()
    assert isinstance(failed.exception(timeout=5), RuntimeError)
    # The product is rendered again by the renderer the world still names.
    assert gl.calls[-2:] == [("add", early.product), ("enabled", early.product, "True")]
    assert world.renderer_of(early.product).participant is gl

    # A target that accepts the product but fails to enable it gives it up again.
    del rtx.add_product
    rtx.calls.clear()

    def refuse(product: str, demanded: bool) -> None:
        raise RuntimeError("cannot enable")

    rtx.set_product_enabled = refuse
    failed = world.move_viewport(early, TRACED)
    for _ in range(10):
        if failed.done():
            break
        world.step_frame()
    assert isinstance(failed.exception(timeout=5), RuntimeError)
    assert rtx.calls == [("add", early.product), ("remove", early.product)]
    assert world.renderer_of(early.product).participant is gl


def test_a_viewport_moved_before_any_demand_keeps_rendering(opened: tuple[World, AuthoringSession]) -> None:
    """Keep a configured product enabled on its new renderer, as renderers start with their products enabled.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    rtx, gl = RecordingRenderer(), RecordingRenderer()
    attach_viewports(
        world, renderers={TRACED: rtx, LIT: gl}, renderer_plan=RendererPlan((TRACED, LIT)), viewport_specs=[INITIAL]
    )
    _step_until(world, world.move_viewport(INITIAL, LIT))
    assert gl.calls == [("add", INITIAL.product), ("enabled", INITIAL.product, "True")]


def test_a_move_of_a_removed_viewport_fails_and_assigns_nothing(opened: tuple[World, AuthoringSession]) -> None:
    """Fail a move queued before, or requested after, its viewport's removal, leaving no renderer assignment.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    rtx, gl = RecordingRenderer(), RecordingRenderer()
    attach_viewports(
        world, renderers={TRACED: rtx, LIT: gl}, renderer_plan=RendererPlan((TRACED, LIT)), viewport_template=TEMPLATE
    )
    pane = ViewportSpec(index=1, product="/Viewers/Pane/Product", camera="/Viewers/Pane/Camera")
    _step_until(world, world.create_viewport(pane))
    queued = world.move_viewport(pane, LIT)
    world.remove_viewport(pane)
    late = world.move_viewport(pane, LIT)
    for future in (queued, late):
        for _ in range(10):
            if future.done():
                break
            world.step_frame()
        assert isinstance(future.exception(timeout=5), ValueError)
    assert pane.product not in world.product_renderers and gl.calls == []
    # Created again once its removal is published, the viewport moves normally.
    world.step_frame()
    world.step_frame()
    _step_until(world, world.create_viewport(pane))
    _step_until(world, world.move_viewport(pane, LIT))
    assert world.renderer_of(pane.product).participant is gl


def test_a_world_with_one_renderer_offers_no_moves_and_validates_its_renderers(
    opened: tuple[World, AuthoringSession],
) -> None:
    """Refuse mismatched renderers and plans, and offer no moves to a world with one renderer.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    renderer = RecordingRenderer()
    with pytest.raises(ValueError, match="exactly one participant for each mode"):
        attach_viewports(world, renderers={TRACED: renderer}, renderer_plan=RendererPlan((TRACED, LIT)))
    metal = RendererMode("metal", "Lit")
    with pytest.raises(ValueError, match="Unknown renderer: metal"):
        attach_viewports(world, renderers={metal: renderer}, renderer_plan=RendererPlan((metal,)))
    # Without a plan, the renderers' modes are opened in order and the first renders every product.
    attach_viewports(world, renderers={LIT: renderer})
    assert world.move_viewport is None and world.renderer_of(INITIAL.product).mode == LIT


def test_selection_outlines_reach_every_renderer_that_supports_them(opened: tuple[World, AuthoringSession]) -> None:
    """Outline the selection in each renderer with outlines and report whether any has them.

    Args:
        opened: Open world and its edit layer.
    """
    world, _ = opened
    rtx, gl = RecordingRenderer(), RecordingRenderer()
    rtx.supports_selection_outline, gl.supports_selection_outline = True, False
    rtx.set_selection_outline = lambda paths: rtx.calls.append(("outline", *paths))
    attach_viewports(world, renderers={TRACED: rtx, LIT: gl}, renderer_plan=RendererPlan((LIT, TRACED)))
    assert world.set_selection_outline(["/World/Cube"]) is True
    assert rtx.calls == [("outline", "/World/Cube")] and gl.calls == []
    rtx.supports_selection_outline = False
    assert world.set_selection_outline([]) is False


class RecordingSimulation:
    """Forwards to the world's simulation and records the participants attached to it.

    Args:
        simulation: Simulation to forward to.
    """

    def __init__(self, simulation: object) -> None:
        self._simulation = simulation
        self.attached: list[tuple[str, int]] = []

    def attach_participant(self, identity: str, participant: object, *, position: int) -> object:
        """Record and forward one attachment.

        Args:
            identity: Participant identity.
            participant: Participant to attach.
            position: Pipeline position.

        Returns:
            The simulation's result.
        """
        self.attached.append((identity, position))
        return self._simulation.attach_participant(identity, participant, position=position)

    def __getattr__(self, name: str) -> object:
        return getattr(self._simulation, name)


class RecordingOutput:
    """Record the simulation and render product used by an unwrapped context output."""

    def __init__(self, owner: object, path: str, *, product: str) -> None:
        self.owner, self.path, self.product = owner, path, product
        self.frame = object()
        self.closed = 0

    def read_frame(self) -> object:
        """Return a frame that an overlay wrapper can decorate.

        Returns:
            The output's stable frame marker.
        """
        return self.frame

    def close(self) -> None:
        """Record when setup replaces the output or the world closes it."""
        self.closed += 1


def test_viewports_and_inspection_work_without_editing_or_overlays(
    opened: tuple[World, AuthoringSession], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Read-only capabilities provide output, picking, and snapshots without editing participants.

    Args:
        opened: Open world with no attached capabilities.
        monkeypatch: Replaces the renderer output with a recorder.
    """
    import isaacsim.viewports.adapters as adapters

    world, _ = opened
    simulation = RecordingSimulation(world.simulation)
    world.simulation = simulation
    renderer = RecordingRenderer()
    monkeypatch.setattr(adapters, "ContextOutput", RecordingOutput)
    attach_viewports(world, renderers={LIT: renderer}, viewport_specs=[INITIAL])
    assert len(world.command_sources) == 1 and simulation.attached == []
    attach_inspection(world, wake=lambda: None, positions=PipelinePositions(inspection=72))
    assert simulation.attached == [("property_inspection", 72)]
    assert len(world.command_sources) == 2
    assert world.authoring is None and world.authoring_sync is None
    assert world.manipulation is None and world.manipulation_worker is None and world.gizmo_capture is None

    output = world.renderer_output_factory(f"{INITIAL.product}/LdrColor", INITIAL.product)
    assert isinstance(output, RecordingOutput)
    assert (output.owner, output.path, output.product) == (
        world.local_context,
        f"{INITIAL.product}/LdrColor",
        INITIAL.product,
    )
    world.set_render_product_enabled(INITIAL.product, False)
    assert renderer.calls == [("enabled", INITIAL.product, "False")]

    # Picks go through the world's command queue to the renderer participant, without a gizmo capture service.
    picker = world.renderers[0].picker
    assert picker.capabilities["point"] and not picker.capabilities["region"]

    snapshot = world.inspection.request("reader", ["/World/Cube"], ["size"], refresh=True)
    assert snapshot["state"] == "pending"
    for _ in range(12):
        world.step_frame()
        snapshot = world.inspection.request("reader", ["/World/Cube"], ["size"])
        if snapshot["state"] == "ready":
            break
    assert snapshot["state"] == "ready", snapshot
    assert snapshot["objects"]["/World/Cube"]["values"]["size"] == 1
    assert snapshot["objects"]["/World/Cube"]["pose"] is not None


def test_editing_without_viewports_does_not_attach_inspection_or_overlays(
    opened: tuple[World, AuthoringSession],
) -> None:
    """A headless editor opts into manipulation without acquiring renderer or inspection services.

    Args:
        opened: Open world and the edit layer it was composed from.
    """
    world, authoring = opened
    attach_editing(world, authoring=authoring, wake=lambda: None)
    assert world.authoring is authoring and isinstance(world.manipulation, SelectionManipulation)
    assert world.manipulation_worker in world.command_sources and len(world.command_sources) == 2
    assert world.renderers == () and world.renderer_output_factory is None
    assert world.inspection is None and world.gizmo_capture is None
    world.step_frame()


@pytest.mark.parametrize("capability", ["viewports", "inspection", "editing"])
def test_duplicate_capability_attachment_preserves_existing_services(
    opened: tuple[World, AuthoringSession], capability: str
) -> None:
    """Reject repeat setup before replacing services or adding participants.

    Args:
        opened: Open world and the edit layer it was composed from.
        capability: Capability to attach twice.
    """
    world, authoring = opened
    renderer = RecordingRenderer()

    def attach() -> None:
        """Attach the selected independent capability."""
        if capability == "viewports":
            attach_viewports(world, renderers={LIT: renderer})
        elif capability == "inspection":
            attach_inspection(world, wake=lambda: None)
        else:
            attach_editing(world, authoring=authoring, wake=lambda: None)

    attach()
    workers = tuple(world.command_sources)
    services = (world.renderer_output_factory, world.renderers, world.inspection, world.manipulation)
    with pytest.raises(ValueError, match="already attached"):
        attach()
    assert tuple(world.command_sources) == workers
    assert (world.renderer_output_factory, world.renderers, world.inspection, world.manipulation) == services


@pytest.mark.parametrize("editing_first", [False, True], ids=["viewports-first", "editing-first"])
@pytest.mark.parametrize("viewport_template", [None, TEMPLATE], ids=["static", "dynamic"])
def test_composed_services_place_workers_and_wrap_renderer_outputs(
    opened: tuple[World, AuthoringSession],
    monkeypatch: pytest.MonkeyPatch,
    editing_first: bool,
    viewport_template: str | None,
) -> None:
    """Either setup order retains editing configuration and decorates each output exactly once.

    Args:
        opened: Open world and its edit layer.
        monkeypatch: Replaces the context output with a recorder.
        editing_first: Attach editing before viewport services.
        viewport_template: Template for dynamic viewports, or None for static slots.
    """
    import isaacsim.viewports.adapters as adapters

    world, authoring = opened
    simulation = RecordingSimulation(world.simulation)
    world.simulation = simulation

    monkeypatch.setattr(adapters, "ContextOutput", RecordingOutput)
    positions = PipelinePositions(manipulation=61, inspection=72, gizmo_capture=98)
    renderer = RecordingRenderer()
    wakes = []

    def wake() -> None:
        """Record the editing callback used by both editing workers."""
        wakes.append(True)

    def edit() -> None:
        """Attach editing with the caller's worker configuration."""
        attach_editing(world, authoring=authoring, wake=wake, positions=positions)

    def viewports() -> None:
        """Attach static or dynamic viewport services."""
        attach_viewports(
            world,
            renderers={TRACED: renderer},
            viewport_specs=[INITIAL],
            viewport_template=viewport_template,
        )

    path = f"{INITIAL.product}/LdrColor"
    raw = None
    if editing_first:
        edit()
        assert world.gizmo_capture is None and world.renderer_output_factory is None
        assert simulation.attached == [("manipulation", 61)]
        viewports()
    else:
        viewports()
        raw = world.renderer_output(path, INITIAL.product)
        assert isinstance(raw, RecordingOutput)
        edit()
        assert raw.closed == 1, "Installing overlays must close and replace any cached raw output"

    assert simulation.attached == [("manipulation", 61), ("gizmo_capture", 98)]
    assert len(world.command_sources) == 3
    editing_workers = world.command_sources[1:]
    attach_inspection(world, wake=lambda: None, positions=positions)
    assert simulation.attached == [("manipulation", 61), ("gizmo_capture", 98), ("property_inspection", 72)]
    capture = world.gizmo_capture
    assert capture is not None and capture.products == [INITIAL.product]
    attached_frames = []

    def attach_frame(frame: object, product: str, render_var: str) -> object:
        """Record each overlay decoration while preserving the frame marker."""
        attached_frames.append((frame, product, render_var))
        return frame

    monkeypatch.setattr(capture, "attach", attach_frame)
    output = world.renderer_output(path, INITIAL.product)
    assert not isinstance(output, RecordingOutput)
    assert output is not raw and world.renderer_output(path, INITIAL.product) is output
    assert (output.owner, output.path, output.product) == (world.local_context, path, INITIAL.product)
    assert output.read_frame() is output.frame
    assert attached_frames == [(output.frame, INITIAL.product, path)]

    factory = world.renderer_output_factory
    workers = tuple(world.command_sources)
    for duplicate in (edit, viewports):
        with pytest.raises(ValueError, match="already attached"):
            duplicate()
    assert world.renderer_output_factory is factory and world.gizmo_capture is capture
    assert world.renderer_output(path, INITIAL.product) is output and output.closed == 0
    assert tuple(world.command_sources) == workers
    assert simulation.attached == [("manipulation", 61), ("gizmo_capture", 98), ("property_inspection", 72)]

    queued = [worker.submit("/World/Cube", "setup-test", lambda view: None) for worker in editing_workers]
    assert wakes == [True, True], "Both editing workers must retain the supplied wake callback"
    world.step_frame()
    for future in queued:
        future.result(timeout=5)
