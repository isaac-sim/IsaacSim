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

"""Display an authored RenderProduct/RenderVar in a viewport.

Binding a RenderProduct to a viewport makes the renderer author onto that
product (``orderedVars``, camera, resolution, render settings). To keep an
authored product untouched, the viewport is bound to a *proxy* instead: a
session-layer RenderProduct that internally references the authored one. The
proxy composes the product's camera, resolution, Vars and SPG shaders, and
receives everything the renderer authors.
"""

from __future__ import annotations

__all__ = ["set_render_output", "clear_render_output", "get_render_output", "get_render_output_status"]

import re
import weakref
from collections import namedtuple
from typing import TYPE_CHECKING, Any

import carb
import carb.eventdispatcher
import carb.settings
import omni.kit.app
import omni.usd
from pxr import Sdf, Tf, Usd, UsdGeom, UsdRender

if TYPE_CHECKING:
    from collections.abc import Iterable

    from omni.kit.widget.viewport import ViewportWidget
    from omni.kit.widget.viewport.api import ViewportAPI

PROXY_ROOT = Sdf.Path("/Render/OmniverseKit/RenderOutputs")
KIT_VARS = Sdf.Path("/Render/Vars")
# A proxy is deleted some updates after it is unbound, once the renderer has
# finished authoring for it, and once more later: a late write from the
# renderer can re-create an empty prim at its path.
_CLEANUP_DELAYS = (10, 30)
_PROBE_ATTEMPTS = 30
# Updates to give the renderer to deliver the first frame of a newly selected product.
_FIRST_FRAME_UPDATES = 90

# What the viewport was showing before an output was selected.
_Saved = namedtuple("_Saved", "product display_var fill_frame expand_viewport")

_routes = {}  # (usd_context_name, viewport id) -> _Route
_cleanups = []  # [updates left, usd_context_name, stage weakref, proxy path, later delays]
_leaving = []  # routes whose stage is closing, waiting for it to be gone
_stage_watch = {}  # usd_context_name -> (closing subscription, notice listener, stage weakref, callback)
_counter = 0
changed_fns = []  # called with the viewport whenever its selection changes
failed_fns = []  # called with the viewport and a message when a selection had to be abandoned


class _Route:
    """A viewport's selected output and the state needed to return it to camera view.

    Args:
        viewport: Viewport displaying the output.
        stage: Stage the output was selected on.
        saved: What the viewport showed before the output was selected.
    """

    def __init__(self, viewport: ViewportAPI, stage: Usd.Stage, saved: _Saved) -> None:
        self.viewport = viewport
        self.stage = stage
        self.saved = saved
        self.product_path = self.var_path = self.source_name = self.proxy_path = None
        self.camera = None
        self.signature = None
        self.settled = False  # the viewport has reported the product's camera at least once
        self.dirty = False  # the authored product or Var changed
        self.links = set()  # relationship paths forwarding camera/orderedVars
        self.message = ""
        self.label = None  # (text shown on the camera menu button, text it replaced)
        self.age = 0  # updates since the current product was bound
        self.old_stage = None  # weakref to the closing stage, while in _leaving
        self.resume_updates = False


def _key(viewport: ViewportAPI) -> tuple[str, int]:
    return viewport.usd_context_name, viewport.id


def _notify(viewport: ViewportAPI) -> None:
    for fn in list(changed_fns):
        try:
            fn(viewport)
        except Exception as error:  # noqa: BLE001 - a listener must not break selection
            carb.log_warn(f"Render output change callback failed: {error}")


def _widget(viewport: ViewportAPI) -> ViewportWidget | None:
    from omni.kit.widget.viewport import ViewportWidget

    for widget in ViewportWidget.get_instances():
        try:
            api = widget.viewport_api
            if api.id == viewport.id and api.usd_context_name == viewport.usd_context_name:
                return widget
        except ReferenceError:
            continue
    return None


def _multitick() -> bool:
    return bool(carb.settings.get_settings().get("/rtx/hydra/supportMultiTickRate"))


def _validate(
    stage: Usd.Stage, product_path: str | Sdf.Path, render_var_path: str | Sdf.Path
) -> tuple[UsdRender.Product, UsdRender.Var, Sdf.Path, str, tuple]:
    """Check that a RenderVar of a RenderProduct can be displayed.

    Args:
        stage: Stage holding the RenderProduct.
        product_path: Prim path of the RenderProduct.
        render_var_path: Prim path of the RenderVar.

    Returns:
        The product, the Var, the camera path, the Var's sourceName, and a signature that changes when any of
        these change.

    Raises:
        ValueError: If the selection cannot be displayed.
    """
    for path in (product_path, render_var_path):
        text = str(path)
        if not Sdf.Path.IsValidPathString(text) or not Sdf.Path(text).IsAbsoluteRootOrPrimPath() or text == "/":
            raise ValueError("RenderProduct and RenderVar paths must be absolute prim paths.")
    product = UsdRender.Product.Get(stage, product_path)
    var = UsdRender.Var.Get(stage, render_var_path)
    targets = product.GetOrderedVarsRel().GetForwardedTargets() if product else []
    if (
        not product
        or not var
        or not product.GetPrim().IsActive()
        or not var.GetPrim().IsActive()
        or var.GetPath() not in targets
    ):
        raise ValueError("Select a RenderVar connected to this RenderProduct's orderedVars.")
    if product.GetPath().HasPrefix(PROXY_ROOT):
        raise ValueError("Select an authored RenderProduct, not a viewport proxy.")
    cameras = product.GetCameraRel().GetForwardedTargets()
    if len(cameras) != 1 or not UsdGeom.Camera.Get(stage, cameras[0]) or not stage.GetPrimAtPath(cameras[0]).IsActive():
        raise ValueError("The RenderProduct must have exactly one valid camera.")
    resolution = product.GetResolutionAttr().Get()
    if not resolution or min(resolution) <= 0:
        raise ValueError("The RenderProduct must have a positive resolution.")
    source_name = var.GetSourceNameAttr().Get()
    if not source_name:
        raise ValueError("The RenderVar must have a sourceName.")
    # The viewport looks an output up by sourceName, not by prim path.
    connected = (UsdRender.Var.Get(stage, path) for path in targets)
    if sum(bool(item) and item.GetSourceNameAttr().Get() == source_name for item in connected) != 1:
        raise ValueError("The RenderVar sourceName must be unique within the RenderProduct.")
    if _uses_spg(stage, targets) and not omni.kit.app.get_app().get_extension_manager().get_enabled_extension_id(
        "omni.rtx.spg"
    ):
        raise ValueError(
            "This RenderProduct uses a sensor processing graph. " "Enable the omni.rtx.spg extension to display it."
        )
    signature = (cameras[0], tuple(resolution), tuple(targets), source_name)
    return product, var, cameras[0], source_name, signature


def _uses_spg(stage: Usd.Stage, var_paths: Iterable[Sdf.Path]) -> bool:
    """Check whether any of the Vars is produced by a sensor processing graph rather than by the renderer.

    Args:
        stage: Stage holding the Vars.
        var_paths: Prim paths of the Vars.

    Returns:
        True when at least one Var is produced by a sensor processing graph.
    """
    for path in var_paths:
        attr = stage.GetAttributeAtPath(path.AppendProperty("omni:rtx:aov"))
        if attr and attr.HasAuthoredConnections():
            return True
    return False


def _forward_links(stage: Usd.Stage, product_path: str | Sdf.Path) -> set[Sdf.Path]:
    """Collect the relationship paths that forward the product's camera/orderedVars, tolerating cycles.

    Args:
        stage: Stage holding the product.
        product_path: Prim path of the product.

    Returns:
        The product's camera and orderedVars relationships and every relationship they forward to.
    """
    pending = [Sdf.Path(product_path).AppendProperty(name) for name in ("camera", "orderedVars")]
    links = set()
    while pending:
        path = pending.pop()
        if path in links:
            continue
        links.add(path)
        relationship = stage.GetRelationshipAtPath(path)
        if relationship:
            pending.extend(target for target in relationship.GetTargets() if target.IsPropertyPath())
    return links


def _bind(viewport: ViewportAPI, path: str | Sdf.Path, **kwargs: Any) -> bool:
    """Bind a RenderProduct to the viewport.

    With multi-tick rendering the sensor scheduler keeps the previous product
    registered after a switch, and then fails every frame once that product is
    gone. Pausing viewport updates destroys the native viewport (and with it the
    registration); resuming sets it up again for the new product.

    Args:
        viewport: Viewport to bind.
        path: Prim path of the RenderProduct.
        **kwargs: Passed to ``ViewportAPI.set_render_product_path``.

    Returns:
        True when the viewport accepted the product.
    """
    retire = _multitick() and viewport.updates_enabled
    if retire:
        viewport.updates_enabled = False
    try:
        return viewport.set_render_product_path(str(path), **kwargs)
    finally:
        if retire:
            viewport.updates_enabled = True


def _reconcile_kit_vars(stage: Usd.Stage, product: UsdRender.Product, ignore: set[Sdf.Path]) -> None:
    """Make Kit's own RenderVar prims agree with the authored Vars about to be bound.

    Kit keys the Vars of every bound product by prim name under /Render/Vars and
    reuses a prim that already exists there. A leftover prim with the same name
    but another sourceName (an edited Var, or a different Var of that name) would
    silently deliver the wrong output.

    Args:
        stage: Stage holding the product.
        product: Authored RenderProduct about to be bound.
        ignore: Product paths whose Vars do not count as in use.

    Raises:
        ValueError: If another product uses a Kit RenderVar that would have to change.
    """
    stale = {}
    for target in product.GetOrderedVarsRel().GetForwardedTargets():
        var = UsdRender.Var.Get(stage, target)
        kit_path = KIT_VARS.AppendChild(target.name)
        kit_var = UsdRender.Var.Get(stage, kit_path)
        if not var or not kit_var or target == kit_path:
            continue
        source_name = var.GetSourceNameAttr().Get()
        if kit_var.GetSourceNameAttr().Get() != source_name:
            stale[kit_path] = source_name
    if not stale:
        return
    for prim in stage.Traverse():
        if not prim.IsA(UsdRender.Product) or prim.GetPath() in ignore:
            continue
        used = stale.keys() & set(UsdRender.Product(prim).GetOrderedVarsRel().GetForwardedTargets())
        if used:
            raise ValueError(
                f"RenderVar name '{sorted(used)[0].name}' is already used by {prim.GetPath()} with a different "
                "sourceName. Outputs are identified by RenderVar prim name; rename the RenderVar."
            )
    # Edit Kit's prim in place rather than deleting it for Kit to re-create:
    # the Fabric scene delegate does not pick the re-created prim up.
    for layer in stage.GetLayerStack(includeSessionLayers=True):
        for path, source_name in stale.items():
            spec = layer.GetAttributeAtPath(path.AppendProperty("sourceName"))
            if spec:
                spec.default = source_name


def _create_proxy(stage: Usd.Stage, viewport: ViewportAPI, product_path: str | Sdf.Path) -> Sdf.Path:
    global _counter
    _counter += 1
    name = re.sub(r"[^A-Za-z0-9_]", "_", f"{viewport.usd_context_name}_{viewport.id}_{_counter}")
    proxy = PROXY_ROOT.AppendChild(name)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        root = stage.DefinePrim(PROXY_ROOT, "Scope")
        root.SetMetadata("hide_in_stage_window", True)
        root.SetMetadata("no_delete", True)
        prim = stage.DefinePrim(proxy, "RenderProduct")
        prim.SetMetadata("hide_in_stage_window", True)
        prim.GetReferences().AddInternalReference(Sdf.Path(product_path))
    return proxy


def _remove_proxy(stage: Usd.Stage, proxy: Sdf.Path) -> None:
    """Delete a proxy and what the renderer authored for it. Authored products are never involved.

    Args:
        stage: Stage holding the proxy.
        proxy: Prim path of the proxy.
    """
    with Sdf.ChangeBlock():
        for layer in stage.GetLayerStack(includeSessionLayers=True):
            spec = layer.GetPrimAtPath(proxy)
            if spec and spec.nameParent:
                del spec.nameParent.nameChildren[spec.name]
            # Binding registers the product with Kit's RenderSettings prim.
            render = layer.GetPrimAtPath("/Render")
            for child in (render.nameChildren if render else ()):
                products = child.relationships.get("products")
                if products:
                    products.targetPathList.RemoveItemEdits(proxy)
            root = layer.GetPrimAtPath(PROXY_ROOT)
            if root and not root.nameChildren and root.nameParent:
                del root.nameParent.nameChildren[root.name]


def _schedule_cleanup(viewport: ViewportAPI, stage: Usd.Stage | None, proxy: Sdf.Path | None) -> None:
    _schedule_cleanup_in(viewport.usd_context_name, stage, proxy)


def _schedule_cleanup_in(usd_context_name: str, stage: Usd.Stage | None, proxy: Sdf.Path | None) -> None:
    if proxy and stage is not None:
        delays = list(_CLEANUP_DELAYS)
        _cleanups.append([delays.pop(0), usd_context_name, weakref.ref(stage), proxy, delays])


def _run_cleanups() -> None:
    for item in _cleanups[:]:
        item[0] -= 1
        if item[0] > 0:
            continue
        _, context_name, stage_ref, proxy, delays = item
        stage = stage_ref()
        # Only while that stage is still the open one, and the proxy is not in use again.
        if (
            stage is None
            or omni.usd.get_context(context_name).get_stage() != stage
            or any(route.proxy_path == proxy for route in _routes.values())
        ):
            _cleanups.remove(item)
            continue
        _remove_proxy(stage, proxy)
        if delays:
            item[0] = delays.pop(0)
        else:
            _cleanups.remove(item)


def _watch_stage(viewport: ViewportAPI, stage: Usd.Stage) -> None:
    """Follow edits to, and the closing of, the stage an output is selected on.

    Args:
        viewport: Viewport displaying an output.
        stage: Stage the output is selected on.
    """
    name = viewport.usd_context_name
    watch = _stage_watch.get(name)
    if watch:
        if watch[2]() == stage:
            return
        watch[1].Revoke()
    watched_stage = weakref.ref(stage)

    def changed(notice: Usd.Notice.ObjectsChanged, sender: Usd.Stage) -> None:
        current = watched_stage()
        routes = [route for route in _routes.values() if not route.dirty and route.stage == current]
        if not routes:
            return
        resynced = set(notice.GetResyncedPaths())
        paths = resynced | set(notice.GetChangedInfoOnlyPaths())
        for route in routes:
            product, var = Sdf.Path(route.product_path), Sdf.Path(route.var_path)
            for path in paths:
                if path.HasPrefix(PROXY_ROOT):
                    continue
                # An edit on or below the product or Var, or to a forwarding relationship...
                if path in route.links or path.HasPrefix(product) or path.HasPrefix(var):
                    route.dirty = True
                    break
                # ...or an ancestor of the product, Var or camera being added, removed or re-composed.
                if path in resynced and (
                    product.HasPrefix(path) or var.HasPrefix(path) or route.camera.HasPrefix(path)
                ):
                    route.dirty = True
                    break

    closing = carb.eventdispatcher.get_eventdispatcher().observe_event(
        observer_name="omni.kit.render.outputs",
        event_name=omni.usd.get_context(name).stage_event_name(omni.usd.StageEventType.CLOSING),
        on_event=lambda _: _on_stage_closing(name),
    )
    listener = Tf.Notice.Register(Usd.Notice.ObjectsChanged, changed, stage)
    # Tf holds plain Python functions weakly; keep the callback alive alongside its listener.
    _stage_watch[name] = (closing, listener, watched_stage, changed)


def _unwatch_unused() -> None:
    if not _stage_watch:
        return
    used = {key[0] for key in _routes}
    for name in [name for name in _stage_watch if name not in used]:
        _stage_watch.pop(name)[1].Revoke()


def _restore_fit(route: _Route) -> None:
    """Give the viewport widget its automatic resolution fitting back.

    Args:
        route: Selection whose viewport gets its fitting back.
    """
    widget = _widget(route.viewport)
    if widget:
        if route.saved.fill_frame:
            widget.fill_frame = True
        if route.saved.expand_viewport:
            widget.expand_viewport = True


def _discard_route(key: tuple[str, int]) -> None:
    """Forget a selection whose stage is going away, without authoring into that stage.

    Args:
        key: The selection's (usd_context_name, viewport id).
    """
    route = _routes.pop(key)
    _set_label(route, None)
    route.old_stage = weakref.ref(route.stage)
    route.stage = None
    try:
        viewport = route.viewport
        viewport.display_render_var = route.saved.display_var
        if _multitick() and viewport.updates_enabled:
            # Otherwise the scheduler carries the proxy's registration into the next stage.
            viewport.updates_enabled = False
            route.resume_updates = True
        # Re-enabling fitting writes a resolution; that waits until the stage is gone.
        _leaving.append(route)
        _notify(viewport)
    except ReferenceError:
        pass


def _on_stage_closing(usd_context_name: str) -> None:
    for key in [key for key in _routes if key[0] == usd_context_name]:
        _discard_route(key)
    _cleanups[:] = [item for item in _cleanups if item[1] != usd_context_name]
    _unwatch_unused()


def _finish_leaving() -> None:
    for route in _leaving[:]:
        try:
            old = route.old_stage()
            current = route.viewport.stage
            if old is not None and current == old:
                continue  # still closing
            _leaving.remove(route)
            if route.resume_updates:
                route.viewport.updates_enabled = True
            if current is not None:
                _restore_fit(route)
        except ReferenceError:
            _leaving.remove(route)


def set_render_output(viewport_api: ViewportAPI, product_path: str, render_var_path: str) -> bool:
    """Display a RenderVar of an authored RenderProduct, using the product's camera and resolution.

    The authored RenderProduct and RenderVar are not modified.

    Args:
        viewport_api: Viewport to display the output in.
        product_path: Prim path of the authored RenderProduct.
        render_var_path: Prim path of a RenderVar connected through the product's ``orderedVars``.

    Returns:
        True when the output is displayed.

    Raises:
        ValueError: If the viewport has no open stage, or the selection is invalid. The current view is unchanged.
        RuntimeError: If the renderer cannot bind the RenderProduct.

    Example:

    .. code-block:: python

        >>> from omni.kit.render.outputs import set_render_output
        >>> from omni.kit.viewport.utility import get_active_viewport
        >>>
        >>> viewport_api = get_active_viewport()
        >>> set_render_output(viewport_api, "/Render/RenderProduct", "/Render/Vars/LdrColor")  # doctest: +NO_CHECK
        True
    """
    stage = viewport_api.stage
    if not stage or not viewport_api.render_product_path:
        raise ValueError("The viewport must have an open stage and renderer.")
    product, var, camera, source_name, signature = _validate(stage, product_path, render_var_path)

    key = _key(viewport_api)
    route = _routes.get(key)
    if route and route.stage != stage:
        _discard_route(key)
        route = None
    # Last check that can reject the selection; nothing has been changed yet. Proxies this
    # viewport is leaving, or that are waiting to be deleted, do not count as users of a Var.
    ignore = {item[3] for item in _cleanups} | ({route.proxy_path} if route else set())
    _reconcile_kit_vars(stage, product, ignore)

    widget = _widget(viewport_api)
    if route is None:
        saved = _Saved(
            viewport_api.render_product_path,
            viewport_api.display_render_var or "",
            bool(widget and widget.fill_frame),
            bool(widget and widget.expand_viewport),
        )
        # Stop the widget resizing the bound product to fit the window. Do it while
        # the viewport's own product is still the one bound.
        if saved.fill_frame:
            widget.fill_frame = False
        if saved.expand_viewport:
            widget.expand_viewport = False
        new_route = _Route(viewport_api, stage, saved)
    else:
        new_route = None

    proxy = _create_proxy(stage, viewport_api, product.GetPath())
    if not _bind(viewport_api, proxy):
        _remove_proxy(stage, proxy)
        if new_route:
            _restore_fit(new_route)
        raise RuntimeError("The renderer could not bind the selected RenderProduct.")
    viewport_api.display_render_var = source_name

    previous = route.proxy_path if route else None
    if new_route:
        route = _routes[key] = new_route
    route.product_path, route.var_path = str(product.GetPath()), str(var.GetPath())
    route.source_name, route.proxy_path = source_name, proxy
    route.camera, route.signature = camera, signature
    route.settled = viewport_api.camera_path == camera
    route.dirty = False
    route.age = 0
    route.links = _forward_links(stage, route.product_path)
    route.message = ""
    _schedule_cleanup(viewport_api, stage, previous)
    _watch_stage(viewport_api, stage)
    _set_label(route, f"{product.GetPath().name}/{var.GetPath().name}")
    _probe(route)
    _notify(viewport_api)
    return True


def clear_render_output(viewport_api: ViewportAPI) -> bool:
    """Return the viewport to the camera view it had before ``set_render_output``.

    Args:
        viewport_api: Viewport to return to camera view.

    Returns:
        True when the viewport returned to camera view, False if no output was displayed.

    Raises:
        RuntimeError: If the viewport's previous RenderProduct cannot be bound. The output stays displayed.

    Example:

    .. code-block:: python

        >>> from omni.kit.render.outputs import clear_render_output
        >>> from omni.kit.viewport.utility import get_active_viewport
        >>>
        >>> clear_render_output(get_active_viewport())  # doctest: +NO_CHECK
        True
    """
    return _leave(viewport_api, keep_camera=False)


def _leave(viewport: ViewportAPI, keep_camera: bool) -> bool:
    key = _key(viewport)
    route = _routes.get(key)
    if route is None:
        return False
    stage = route.stage
    if stage == viewport.stage:
        if viewport.render_product_path == str(route.proxy_path):
            # keep_camera: the user picked a camera, which the viewport already has.
            # Otherwise the viewport's own product brings back the camera it had.
            if not _bind(viewport, route.saved.product, keep_camera=keep_camera):
                # Stay on the output rather than delete the product the viewport is bound to.
                raise RuntimeError("Could not restore the viewport's camera RenderProduct.")
            viewport.display_render_var = route.saved.display_var
        _schedule_cleanup(viewport, stage, route.proxy_path)
    del _routes[key]
    _set_label(route, None)
    _restore_fit(route)
    _unwatch_unused()
    _notify(viewport)
    return True


def get_render_output(viewport_api: ViewportAPI) -> tuple[str, str] | None:
    """Get the RenderProduct and RenderVar displayed in a viewport.

    Args:
        viewport_api: Viewport to query.

    Returns:
        The RenderProduct and RenderVar prim paths, or None when the viewport shows its camera view.

    Example:

    .. code-block:: python

        >>> from omni.kit.render.outputs import get_render_output
        >>> from omni.kit.viewport.utility import get_active_viewport
        >>>
        >>> get_render_output(get_active_viewport())  # doctest: +NO_CHECK
        ('/Render/RenderProduct', '/Render/Vars/LdrColor')
    """
    route = _routes.get(_key(viewport_api))
    return (route.product_path, route.var_path) if route and route.stage == viewport_api.stage else None


def get_render_output_status(viewport_api: ViewportAPI) -> str:
    """Get why the displayed output cannot be shown as authored.

    Args:
        viewport_api: Viewport to query.

    Returns:
        A status message, or an empty string when the output is displayed as authored or no output is displayed.

    Example:

    .. code-block:: python

        >>> from omni.kit.render.outputs import get_render_output_status
        >>> from omni.kit.viewport.utility import get_active_viewport
        >>>
        >>> get_render_output_status(get_active_viewport())  # doctest: +NO_CHECK
        ''
    """
    route = _routes.get(_key(viewport_api))
    return route.message if route else ""


def _probe(route: _Route, attempts: int = _PROBE_ATTEMPTS) -> None:
    """Inspect a delivered frame: is the output produced, and as an RGBA8 texture?

    Args:
        route: Selection to inspect. Its ``message`` is set from the result.
        attempts: How many more frames to inspect while the output is not delivered yet.
    """
    from omni.kit.widget.viewport.capture import Capture

    proxy, source_name = route.proxy_path, route.source_name

    class Probe(Capture):
        def capture(self, aov_map: Any, frame_info: Any, hydra_texture: Any, result_handle: Any) -> None:
            self._set_completed(True)
            if route.proxy_path != proxy or route.source_name != source_name:
                return  # the selection changed meanwhile
            info = hydra_texture.get_aov_info(result_handle, aov_name=source_name, include_texture=True)
            if not info and attempts > 0:
                # Frames of the previously bound product are still arriving; look again.
                _probe(route, attempts - 1)
                return
            texture = info[0].get("texture") if info else None
            if not info:
                message = f"'{source_name}' is not produced by the renderer; the viewport shows color instead."
            elif texture is None:
                message = f"'{source_name}' is not a texture; the viewport cannot display it."
            elif texture["format"].name != "RGBA8_UNORM":
                message = f"'{source_name}' ({texture['format'].name}) is shown without display conversion."
            else:
                message = ""
            route.message = message
            if message:
                carb.log_warn(f"Render output {route.product_path} {route.var_path}: {message}")

    try:
        route.viewport.schedule_capture(Probe())
    except Exception as error:  # noqa: BLE001 - diagnostics must never break selection
        carb.log_info(f"Render output probe unavailable: {error}")


def _set_label(route: _Route, text: str | None) -> None:
    """Best effort: show 'Product/Var' on the camera menu button, or put the previous text back.

    The camera menu has no public way to relabel its button, so this reaches a
    private member and does nothing if that member is not there.

    Args:
        route: Selection whose viewport's camera menu is relabeled.
        text: Text to show, or None to put the previous text back.
    """
    if not carb.settings.get_settings().get("/exts/omni.kit.render.outputs/labelCameraMenu"):
        return
    try:
        from omni.kit.viewport.menubar.camera import get_instance

        contexts = getattr(getattr(get_instance(), "_camera_menu", None), "_CameraMenuContainer__menu_context", None)
        context = contexts.get(route.viewport.id) if contexts else None
        delegate = getattr(context, "delegate", None)
        if delegate is None:
            return
        if text is None:
            if route.label and delegate.text == route.label[0]:
                delegate.text = route.label[1]
            route.label = None
        elif delegate.text != text:
            previous = route.label[1] if route.label else delegate.text
            delegate.text = text
            route.label = (text, previous)
    except (AttributeError, ReferenceError, TypeError) as error:
        # Cosmetic only: the camera menu's private layout changed or its widgets are gone.
        carb.log_info(f"Could not update the camera menu label: {error}")


def _update_route(key: tuple[str, int], route: _Route) -> None:
    viewport = route.viewport
    if viewport.stage != route.stage:
        _discard_route(key)
        return
    if viewport.render_product_path != str(route.proxy_path):
        # Something else rebound the viewport, such as a script setting render_product_path. Follow it.
        del _routes[key]
        _set_label(route, None)
        if viewport.display_render_var == route.source_name:
            viewport.display_render_var = route.saved.display_var
        if _multitick() and viewport.updates_enabled:
            viewport.updates_enabled = False
            viewport.updates_enabled = True
        _schedule_cleanup(viewport, route.stage, route.proxy_path)
        _restore_fit(route)
        _unwatch_unused()
        _notify(viewport)
        return
    route.age += 1
    if route.age == _FIRST_FRAME_UPDATES and min(viewport.resolution, default=0) <= 0:
        # The renderer rejected the product and reports an error every frame. Go back.
        message = (
            f"The renderer could not render {route.product_path}; returned to camera view. "
            "See the log for the renderer's error."
        )
        carb.log_warn(message)
        _leave(viewport, keep_camera=False)
        for fn in list(failed_fns):
            fn(viewport, message)
        return
    camera = viewport.camera_path
    if not route.settled:
        route.settled = camera == route.camera
    elif camera and camera != route.camera:
        # A camera was picked while viewing an output: leave output mode with that camera.
        try:
            _leave(viewport, keep_camera=True)
        except RuntimeError as error:
            route.message = str(error)
            route.camera = camera
        return
    widget = _widget(viewport)
    if widget and (widget.fill_frame or widget.expand_viewport):
        # Fit-to-window was re-enabled, which is a camera-view feature: leave output mode with it on.
        route.saved = route.saved._replace(fill_frame=widget.fill_frame, expand_viewport=widget.expand_viewport)
        widget.fill_frame = widget.expand_viewport = False
        try:
            _leave(viewport, keep_camera=False)
        except RuntimeError as error:
            route.message = str(error)
        return
    if route.dirty:
        route.dirty = False
        try:
            if _validate(route.stage, route.product_path, route.var_path)[4] != route.signature:
                set_render_output(viewport, route.product_path, route.var_path)
            else:
                route.links = _forward_links(route.stage, route.product_path)
        except (ValueError, RuntimeError) as error:
            route.message = str(error)
    if route.label:
        # The camera menu rewrites its button when the camera changes.
        _set_label(route, route.label[0])


def update() -> None:
    """Per-frame upkeep. Does nothing unless an output is selected or being cleaned up."""
    if _leaving:
        _finish_leaving()
    if _cleanups:
        _run_cleanups()
    for key, route in list(_routes.items()):
        try:
            _update_route(key, route)
        except ReferenceError:
            # The viewport was destroyed. Remove its proxy from the stage it was created on.
            _routes.pop(key, None)
            _schedule_cleanup_in(key[0], route.stage, route.proxy_path)
            _unwatch_unused()


def shutdown() -> None:
    """Return every viewport to camera view and remove all proxies."""
    for route in list(_routes.values()):
        try:
            clear_render_output(route.viewport)
        except ReferenceError:
            continue
        except Exception as error:  # noqa: BLE001
            carb.log_warn(f"Could not restore a viewport while disabling Render Outputs: {error}")
    for route in _leaving:
        try:
            if route.resume_updates:
                route.viewport.updates_enabled = True
        except ReferenceError:
            continue
    for _, context_name, stage_ref, proxy, _ in _cleanups:
        stage = stage_ref()
        if stage is not None and omni.usd.get_context(context_name).get_stage() == stage:
            _remove_proxy(stage, proxy)
    _cleanups.clear()
    _leaving.clear()
    _routes.clear()
    _unwatch_unused()
