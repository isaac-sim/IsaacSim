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

"""Verify ROS 2 helpers handle unavailable platform and render-product data."""

from unittest.mock import patch

import omni.kit.test
from isaacsim.ros2.core.impl.collect_namespace import collect_namespace
from isaacsim.ros2.core.impl.ros2_common import get_ubuntu_version, print_environment_setup_instructions


class TestPythonUtils(omni.kit.test.AsyncTestCase):
    """Exercise pure-Python ROS 2 helper failure paths."""

    async def test_collect_namespace_with_stale_render_product(self) -> None:
        """Return an empty namespace when a render product no longer resolves to a camera."""
        self.assertEqual(collect_namespace("", "/Definitely/Stale/RenderProduct"), "")

    async def test_get_ubuntu_version_for_supported_releases(self) -> None:
        """Select Jazzy on Ubuntu 24.04 and Lyrical on Ubuntu 26.04."""
        for version, expected in (("24.04", "jazzy"), ("26.04", "lyrical")):
            with (
                self.subTest(version=version),
                patch("isaacsim.ros2.core.impl.ros2_common.sys.platform", "linux"),
                patch(
                    "isaacsim.ros2.core.impl.ros2_common.platform.freedesktop_os_release",
                    return_value={"ID": "ubuntu", "NAME": "Ubuntu", "VERSION_ID": version},
                ),
            ):
                self.assertEqual(get_ubuntu_version(), expected)

    async def test_windows_setup_instructions_without_extension_path(self) -> None:
        """Do not print copyable commands when the bundled path is unknown."""
        with (
            patch("isaacsim.ros2.core.impl.ros2_common.sys.platform", "win32"),
            patch("omni.kit.app.get_app") as get_app,
        ):
            print_environment_setup_instructions("", "jazzy")
            log = get_app.return_value.print_and_log
            log.assert_called_once()
            self.assertIn("extension path is unavailable", log.call_args.args[0])
            self.assertNotIn("PATH=", log.call_args.args[0])

    async def test_windows_setup_instructions_quote_path(self) -> None:
        """Quote paths with spaces and shell metacharacters in both Windows shells."""
        with (
            patch("isaacsim.ros2.core.impl.ros2_common.sys.platform", "win32"),
            patch("omni.kit.app.get_app") as get_app,
        ):
            print_environment_setup_instructions("C:/SDK & Tools/O'Brien's $SDK/exts/isaacsim.ros2.core", "jazzy")
            output = get_app.return_value.print_and_log.call_args.args[0]
            self.assertIn(
                r'''set "PATH=%PATH%;C:\SDK & Tools\O'Brien's $SDK\exts\isaacsim.ros2.core\jazzy\lib"''',
                output,
            )
            self.assertIn(
                r"$env:PATH += ';C:\SDK & Tools\O''Brien''s $SDK\exts\isaacsim.ros2.core\jazzy\lib'",
                output,
            )

    async def test_get_ubuntu_version_without_version_id(self) -> None:
        """Select Lyrical when Linux release metadata omits VERSION_ID."""
        with (
            patch("isaacsim.ros2.core.impl.ros2_common.sys.platform", "linux"),
            patch(
                "isaacsim.ros2.core.impl.ros2_common.platform.freedesktop_os_release",
                return_value={"ID": "ubuntu", "NAME": "Ubuntu"},
            ),
        ):
            self.assertEqual(get_ubuntu_version(), "lyrical")
