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

"""Load the bundled SimReady environment only in the retrieval worker."""

import asyncio
import sys
from pathlib import Path

import carb.settings
import omni.ext
import omni.kit.app


class Extension(omni.ext.IExt):
    """Keep worker packages outside the interactive app's Python environment."""

    def on_startup(self, ext_id: str) -> None:
        """Load worker packages and start a request when running in worker mode.

        Args:
            ext_id: Identifier of this extension instance.
        """
        self._path = None
        self._added = False
        self._task = None
        if not carb.settings.get_settings().get("/exts/isaacsim.asset.retrieve/workerMode"):
            return
        manager = omni.kit.app.get_app().get_extension_manager()
        self._path = str(Path(manager.get_extension_path(ext_id)) / "pip_prebundle")
        self._added = self._path not in sys.path
        if self._added:
            sys.path.append(self._path)
        if carb.settings.get_settings().get("/exts/isaacsim.asset.retrieve/requestFile"):
            from isaacsim.asset.retrieve.worker import run

            self._task = asyncio.ensure_future(run())

    def on_shutdown(self) -> None:
        """Cancel the pending worker task and remove its added package path."""
        if self._task is not None and not self._task.done():
            self._task.cancel()
        if self._added and self._path in sys.path:
            sys.path.remove(self._path)
