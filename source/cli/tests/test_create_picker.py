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

"""Drive the library picker screen against the real library graph."""

from __future__ import annotations

from pathlib import Path

from isaacsim_cli.tui.create import CreateScreen
from textual.app import App
from textual.pilot import Pilot
from textual.widgets import Input, OptionList, Static


class Host(App):
    """Minimal app that shows the picker and records how it is dismissed.

    Args:
        *args: Positional arguments for CreateScreen.
        **kwargs: Keyword arguments for CreateScreen.
    """

    CSS_PATH = Path(__file__).resolve().parents[1] / "tui" / "theme.tcss"

    def __init__(self, *args: object, **kwargs: object) -> None:
        super().__init__()
        self.picker = CreateScreen(*args, **kwargs)
        self.dismissed: list = []

    def on_mount(self) -> None:
        """Push the picker screen on mount."""
        self.push_screen(self.picker, self.dismissed.append)


def _row(app: Host, library: str) -> str:
    """Get the display text for a library row.

    Args:
        app: Test host app.
        library: Library identifier.

    Returns:
        Row display text.
    """
    options = app.picker.query_one("#libraries", OptionList)
    return str(options.get_option(library).prompt)


async def _focus(pilot: Pilot, app: Host, library: str) -> None:
    """Focus a library row in the picker.

    Args:
        pilot: Textual test pilot.
        app: Test host app.
        library: Library identifier.
    """
    options = app.picker.query_one("#libraries", OptionList)
    options.focus()
    options.highlighted = options.get_option_index(library)
    await pilot.pause()


async def test_toggle_adds_and_removes_dependencies(packages: dict[str, dict]) -> None:
    """Verify toggling libraries updates selection and dependencies.

    Args:
        packages: Package catalog fixture.
    """
    app = Host(packages)
    async with app.run_test(size=(120, 40)) as pilot:
        await pilot.pause()
        await _focus(pilot, app, "isaacsim_context")
        await pilot.press("space")
        assert app.picker.chosen == {"isaacsim_context"}
        assert _row(app, "isaacsim_context").startswith("[x]")
        assert _row(app, "isaacsim_physics").startswith("[+]")
        assert "required by isaacsim_context" in _row(app, "isaacsim_physics")
        assert _row(app, "isaacsim_rendering").startswith("[ ]")
        await _focus(pilot, app, "isaacsim_context")
        await pilot.press("space")
        assert app.picker.chosen == set()
        assert _row(app, "isaacsim_physics").startswith("[ ]")


async def test_implied_rows_are_not_toggleable(packages: dict[str, dict]) -> None:
    """Verify implied dependencies cannot be toggled directly.

    Args:
        packages: Package catalog fixture.
    """
    app = Host(packages, selection=["isaacsim_context"])
    async with app.run_test(size=(120, 40)) as pilot:
        await pilot.pause()
        assert app.picker.query_one("#libraries", OptionList).get_option("isaacsim_physics").disabled
        app.picker.query_one("#libraries", OptionList).highlighted = None
        app.picker.action_toggle()
        assert app.picker.chosen == {"isaacsim_context"}


async def test_native_templates_disable_libraries_without_sdks(packages: dict[str, dict]) -> None:
    """Verify native templates drop and lock libraries that lack a native SDK.

    Args:
        packages: Package catalog fixture.
    """
    app = Host(packages, sdks=["isaacsim_common"], selection=["isaacsim_client"])
    async with app.run_test(size=(120, 40)) as pilot:
        await pilot.pause()
        await pilot.click("#c")
        await pilot.pause()
        assert app.picker.chosen == set()
        await _focus(pilot, app, "isaacsim_client")
        await pilot.press("space")
        assert app.picker.chosen == set()


async def test_status_shows_command_and_physics_warning(packages: dict[str, dict]) -> None:
    """Verify status displays create command and physics warnings.

    Args:
        packages: Package catalog fixture.
    """
    app = Host(packages, name="demo", selection=["isaacsim_physics"])
    async with app.run_test(size=(120, 40)) as pilot:
        await pilot.pause()
        await pilot.click("#python")
        await pilot.pause()
        status = str(app.picker.query_one("#picker-status", Static).render())
        assert "isaacsim-cli create demo --template python --libs isaacsim_physics" in status
        assert "runs no simulation" in status


async def test_create_is_blocked_until_selection_and_name_are_valid(packages: dict[str, dict]) -> None:
    """Verify create button activates only when template, selection, and name are valid.

    Args:
        packages: Package catalog fixture.
    """
    app = Host(packages, taken=["taken"], name="taken")
    async with app.run_test(size=(120, 40)) as pilot:
        await pilot.pause()
        app.picker.action_create()
        assert not app.dismissed
        app.picker.chosen.add("isaacsim_client")
        await pilot.click("#python")
        app.picker.action_create()
        assert not app.dismissed
        app.picker.query_one("#project-name", Input).value = "fresh"
        await pilot.pause()
        app.picker.action_create()
        await pilot.pause()
    assert app.dismissed == [("fresh", "python", ("isaacsim_client",))]


async def test_cancel_returns_nothing(packages: dict[str, dict]) -> None:
    """Verify cancel dismisses picker without returning selection.

    Args:
        packages: Package catalog fixture.
    """
    app = Host(packages, selection=["isaacsim_client"])
    async with app.run_test(size=(120, 40)) as pilot:
        await pilot.press("escape")
        await pilot.pause()
    assert app.dismissed == [None]


async def test_copy_puts_the_create_command_on_the_clipboard(packages: dict[str, dict]) -> None:
    """Verify copy action places create command on clipboard.

    Args:
        packages: Package catalog fixture.
    """
    app = Host(packages, name="demo", selection=["isaacsim_client"])
    async with app.run_test(size=(120, 40)) as pilot:
        await pilot.pause()
        await pilot.click("#python")
        await pilot.pause()
        assert app.picker.query_one("#copy").region.bottom <= app.screen.size.height
        assert await pilot.click("#copy")
        await pilot.pause()
        assert app.clipboard == "isaacsim-cli create demo --template python --libs isaacsim_client"
        assert not app.dismissed
