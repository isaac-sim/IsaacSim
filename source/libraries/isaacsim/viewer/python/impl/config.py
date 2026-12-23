# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Presentation and interaction settings for an attached viewer."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

from isaacsim.simulation import RationalRate


@dataclass(frozen=True)
class ViewerConfig:
    """Settings for an attached viewer, validated when the ``Viewer`` is created.

    Every interaction is enabled by default. To watch a running simulation, keep navigation and set
    ``clicks=False, layout_editing=False``.
    """

    #: Window title.
    title: str = "Viewport"
    #: Stable name used to store panel layouts.
    application_id: str = "attached-viewer"
    #: Enabled panel IDs. Besides ``viewports`` and ``toolbar``, the read-only ``stage`` and ``property`` panes need a
    #: viewport whose context reads simulation data, and custom IDs need an application renderer entry.
    panels: Sequence[str] = ("viewports",)
    #: Declarative split/tab/panel tree from the application layout API.
    layout: Mapping[str, Any] | None = None
    #: Optional directory containing a custom ``index.js`` using ``startViewer``.
    renderer: Path | None = None
    #: Launch Electron when true; otherwise serve the browser client only.
    desktop: bool = True
    #: HTTP port, or zero for an available port.
    port: int = 0
    #: Scheduled control rate; defaults to 60 Hz. Frame delivery has an independent cadence.
    rate: RationalRate | None = None
    #: Let users orbit, pan, zoom and fly the viewport's navigation camera.
    navigation: bool = True
    #: Forward left clicks to the viewport's ``on_click`` callback.
    clicks: bool = True
    #: Let users move, resize, close and open docked panels, and keep those changes for the next session.
    layout_editing: bool = True
    #: HTTP image codec. ``auto`` prefers JPEG with PNG fallback; ``png`` preserves pixels and alpha and disables video.
    image_codec: Literal["auto", "jpeg", "png"] = "auto"
