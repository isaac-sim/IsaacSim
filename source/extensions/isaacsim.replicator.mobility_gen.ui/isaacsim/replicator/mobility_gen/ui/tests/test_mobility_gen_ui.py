# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Tests for the MobilityGen control window."""

import os
import tempfile

import numpy as np
import omni.kit.test
import omni.kit.ui_test as ui_test
from isaacsim.replicator.experimental.mobility_gen import OccupancyMap
from isaacsim.replicator.mobility_gen.ui.extension import (
    _TAB_OCCUPANCY_MAP,
    _TAB_RECORD,
    _TAB_SETUP,
    _TAB_TITLES,
    MobilityGenExtension,
)


def _write_occupancy_map(directory: str) -> str:
    """Write a small ROS occupancy map to a directory.

    Args:
        directory: Directory the ``map.yaml`` and ``map.png`` pair is written to.

    Returns:
        Path to the written ``map.yaml``.
    """
    freespace_mask = np.zeros((16, 16), dtype=bool)
    freespace_mask[4:12, 4:12] = True
    occupancy_map = OccupancyMap.from_masks(
        freespace_mask=freespace_mask,
        occupied_mask=~freespace_mask,
        resolution=0.05,
        origin=(0.0, 0.0, 0.0),
    )
    occupancy_map.save_ros(directory)
    return os.path.join(directory, OccupancyMap.ROS_YAML_FILENAME)


class TestMobilityGenUI(omni.kit.test.AsyncTestCase):
    """Verify how the control window lays its tabs out and gates its recording controls."""

    async def setUp(self) -> None:
        """Start a MobilityGen extension instance of its own for each test."""
        self._extension = MobilityGenExtension()
        self._extension.on_startup("isaacsim.replicator.mobility_gen.ui")
        await ui_test.human_delay()

    async def tearDown(self) -> None:
        """Shut the extension instance down, removing its window and menu item."""
        self._extension.on_shutdown()
        self._extension = None
        await ui_test.human_delay()

    async def _show_tab(self, tab_index: int) -> None:
        """Show the window on a tab, and let its build function run.

        Args:
            tab_index: Index of the tab to show.
        """
        self._extension._window.visible = True
        self._extension._select_tab(tab_index)
        await ui_test.human_delay()

    async def test_window_is_shown_on_startup(self) -> None:
        """Enabling the extension shows the window, without a trip through the menu."""
        self.assertIsNotNone(self._extension._window)
        self.assertTrue(self._extension._window.visible)

    async def test_menu_toggles_window(self) -> None:
        """The menu item hides the window, then brings it back."""
        self._extension._menu_callback()
        self.assertFalse(self._extension._window.visible)
        self._extension._menu_callback()
        self.assertTrue(self._extension._window.visible)

    async def test_setup_tab_is_selected_on_startup(self) -> None:
        """Startup leaves the window on the Setup tab."""
        self.assertTrue(self._extension._tab_buttons[_TAB_SETUP].selected)
        self.assertTrue(self._extension._tab_frames[_TAB_SETUP].visible)

    async def test_selecting_a_tab_hides_the_others(self) -> None:
        """Exactly one tab frame and one tab button are selected at a time."""
        for tab_index in (_TAB_SETUP, _TAB_OCCUPANCY_MAP, _TAB_RECORD):
            self._extension._select_tab(tab_index)
            expected = [index == tab_index for index in range(len(_TAB_TITLES))]
            self.assertEqual([button.selected for button in self._extension._tab_buttons], expected)
            self.assertEqual([frame.visible for frame in self._extension._tab_frames], expected)

    async def test_record_controls_absent_without_a_scenario(self) -> None:
        """The Record tab shows its placeholder, so no recording control exists yet."""
        await self._show_tab(_TAB_RECORD)

        self.assertIsNone(self._extension._start_recording_button)
        self.assertIsNone(self._extension._stop_recording_button)
        self.assertIsNone(self._extension._reset_button)

    async def test_build_progress_hidden_until_a_build_runs(self) -> None:
        """Build progress only appears once the user asks for a build."""
        await self._show_tab(_TAB_SETUP)

        self.assertIsNotNone(self._extension._build_progress_frame)
        self.assertFalse(self._extension._build_progress_frame.visible)

    async def test_occupancy_map_preview_absent_without_a_map(self) -> None:
        """Without a map or a scenario there is nothing to draw."""
        await self._show_tab(_TAB_OCCUPANCY_MAP)

        self._extension.draw_visualization_image()
        self.assertFalse(self._extension._has_omap_image)

    async def test_occupancy_map_is_previewed_before_a_build(self) -> None:
        """Entering a map path previews it, without building a scenario first."""
        await self._show_tab(_TAB_OCCUPANCY_MAP)
        with tempfile.TemporaryDirectory() as directory:
            self._extension.omap_field_string_model.set_value(_write_occupancy_map(directory))
            await ui_test.human_delay()

            self.assertTrue(self._extension._has_omap_image)
            self.assertIsNotNone(self._extension._omap_preview_image_data)

    async def test_unreadable_occupancy_map_leaves_no_preview(self) -> None:
        """A path that is not a readable map is reported as having no preview."""
        await self._show_tab(_TAB_OCCUPANCY_MAP)
        self._extension.omap_field_string_model.set_value("/nonexistent/map.yaml")
        await ui_test.human_delay()

        self.assertFalse(self._extension._has_omap_image)
        self.assertIsNone(self._extension._omap_preview_image_data)

    async def test_output_directory_drives_the_recording_count(self) -> None:
        """Editing the output directory counts the recordings that directory holds."""
        with tempfile.TemporaryDirectory() as directory:
            for name in ("recording_a", "recording_b"):
                os.makedirs(os.path.join(directory, name))
            self._extension._output_dir_model.set_value(directory)

            self.assertEqual(self._extension._recordings_dir, os.path.normpath(directory))
            self.assertEqual(self._extension._recording_count_model.as_string, "2")

    async def test_output_directory_reaches_a_built_session(self) -> None:
        """Editing the output directory after a build redirects the next recording."""
        self._extension.session.recordings_dir = "/stale/recordings"
        with tempfile.TemporaryDirectory() as directory:
            self._extension._output_dir_model.set_value(directory)

            self.assertEqual(self._extension.session.recordings_dir, os.path.normpath(directory))

    async def test_stage_cache_path_is_not_treated_as_a_stage(self) -> None:
        """The temporary stage a build opens is never mistaken for the source stage."""
        cache_path = os.path.join(tempfile.gettempdir(), "mobility_gen_cache", "scene.usd")
        self._extension._cached_stage_paths.add(os.path.normcase(cache_path))

        self.assertTrue(self._extension._is_stage_cache_path(cache_path))
        self._extension._remember_stage_path(cache_path)
        self.assertEqual(self._extension._source_stage_path, "")

    async def test_a_users_own_temporary_stage_is_accepted(self) -> None:
        """Only this session's stage copies are caches; any other temp path is a real stage."""
        with tempfile.TemporaryDirectory() as directory:
            stage_path = os.path.join(directory, "warehouse.usd")
            open(stage_path, "w").close()

            self.assertFalse(self._extension._is_stage_cache_path(stage_path))
            self._extension._remember_stage_path(stage_path)
            self.assertEqual(self._extension._source_stage_path, stage_path)

    async def test_urls_are_accepted_as_stage_paths(self) -> None:
        """A stage URL is kept verbatim and accepted without touching the filesystem."""
        url = "omniverse://server/Projects/warehouse.usd"

        self.assertEqual(self._extension._normalize_path(url), url)
        self.assertTrue(self._extension._stage_path_exists(url))
        self.assertFalse(self._extension._is_stage_cache_path(url))
