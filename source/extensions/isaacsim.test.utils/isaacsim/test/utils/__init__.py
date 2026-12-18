# SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Utilities for testing Isaac Sim applications including image comparison, file validation, and UI testing."""

from __future__ import annotations

from .button_utils import *
from .file_validation import *
from .image_capture import *
from .image_comparison import *
from .image_io import *
from .layout_utils import *
from .menu_ui_test import *
from .menu_utils import *
from .stage_utils import *
from .timed_async_test import *
from .usd_utils import *
from .viewport_utils import *

__all__ = [
    "get_widget_screen_center",
    "deferred_click",
    "deferred_click_widget",
    "discover_template_buttons",
    "validate_folder_contents",
    "get_folder_file_summary",
    "validate_file_list",
    "capture_annotator_data_async",
    "capture_rgb_data_async",
    "capture_depth_data_async",
    "capture_viewport_annotator_data_async",
    "capture_app_screenshot_async",
    "capture_viewport_screenshot_async",
    "capture_frame_sequence_async",
    "compute_difference_metrics",
    "print_difference_statistics",
    "compare_arrays_within_tolerances",
    "compare_images_within_tolerances",
    "compare_images_in_directories",
    "save_rgb_image",
    "save_depth_image",
    "save_annotator_data",
    "read_image_as_array",
    "close_windows",
    "ensure_dock_height",
    "ensure_dock_height_async",
    "ensure_window_visible",
    "ensure_window_visible_async",
    "reset_to_default_layout",
    "reset_to_default_layout_async",
    "MenuUITestCase",
    "find_widget_with_retry",
    "find_enabled_widget_with_retry",
    "wait_for_widget_enabled",
    "scroll_to_widget",
    "menu_click_with_retry",
    "trigger_menu_item",
    "list_menu_paths",
    "perform_widget_action",
    "get_all_menu_paths",
    "count_menu_items",
    "navigate_menu_visual",
    "poll_until",
    "poll_until_async",
    "wait_for_prim",
    "wait_for_prim_async",
    "wait_for_stage_prims",
    "wait_for_stage_prims_async",
    "project_world_to_screen",
    "TimedAsyncTestCase",
    "compare_usd_files",
    "check",
]
