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

import asyncio
import os

import carb
import omni.kit.app
import omni.kit.test


class TestSubscriberLifetime(omni.kit.test.AsyncTestCase):
    async def test_subscriber_lifetime(self):
        ext_path = omni.kit.app.get_app().get_extension_manager().get_extension_path_by_module(__name__)
        carb.get_framework().load_plugins(
            loaded_file_wildcards=["isaacsim.ros2.tf_viewer.plugin"],
            search_paths=[os.path.abspath(os.path.join(ext_path, "bin"))],
        )
        from .. import _transform_listener as module

        interface = module.acquire_transform_listener_interface()
        try:
            for _ in range(2):
                self.assertTrue(interface.initialize(os.environ.get("ROS_DISTRO", "").lower()))
                self.assertTrue(interface.spin())
                await asyncio.sleep(1)
                self.assertTrue(interface.spin())
                interface.finalize()
        finally:
            module.release_transform_listener_interface(interface)
