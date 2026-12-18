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

"""Packaged checks for the test utilities' top-level await examples."""

import ast
import doctest
import inspect

import omni.kit.app
import omni.kit.test
from isaacsim.core.experimental.utils import stage as stage_utils
from isaacsim.test.utils import image_capture, layout_utils, menu_utils
from pxr import UsdGeom, UsdLux


class TestAsyncDocstrings(omni.kit.test.AsyncTestCase):
    """Run the real camera, viewport, menu, and layout docstrings in Kit."""

    async def test_top_level_await_examples(self) -> None:
        """Check all twelve docstrings using a local USD stage and the active application window."""
        from isaacsim.test.docstring import AsyncDocTestCase

        stage = await stage_utils.create_new_stage_async()
        UsdGeom.Cube.Define(stage, "/World/SceneCube")
        UsdLux.DistantLight.Define(stage, "/World/Light")
        app = omni.kit.app.get_app()
        for _ in range(5):
            await app.next_update_async()

        examples = (
            image_capture.capture_annotator_data_async,
            image_capture.capture_app_screenshot_async,
            image_capture.capture_depth_data_async,
            image_capture.capture_frame_sequence_async,
            image_capture.capture_rgb_data_async,
            image_capture.capture_viewport_annotator_data_async,
            image_capture.capture_viewport_screenshot_async,
            menu_utils.menu_click_with_retry,
            menu_utils.navigate_menu_visual,
            menu_utils.perform_widget_action,
            menu_utils.trigger_menu_item,
            layout_utils.reset_to_default_layout_async,
        )
        parser = doctest.DocTestParser()
        for member in examples:
            name = member.__name__
            with self.subTest(example=name):
                commands = parser.get_examples(inspect.getdoc(member) or "")
                self.assertTrue(
                    any(
                        compile(command.source, name, "single", ast.PyCF_ALLOW_TOP_LEVEL_AWAIT).co_flags
                        & inspect.CO_COROUTINE
                        for command in commands
                        if not command.options.get(doctest.SKIP)
                    ),
                    f"{name} must exercise top-level await",
                )
                await AsyncDocTestCase().assertDocTestAsync(member)
                print(f"Verified top-level await example {name}")
