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

"""Extension entry point for the thumbnail runtime."""

from __future__ import annotations

import carb
import omni.ext

__all__ = ["Extension"]


class Extension(omni.ext.IExt):
    """Load the thumbnail runtime and report whether its SimReady dependency is available."""

    def on_startup(self, ext_id: str) -> None:
        """Check that `simready-thumbnail` can be imported.

        Args:
            ext_id: Extension identifier provided by the extension manager.
        """
        try:
            import simready.thumbnail  # noqa: F401
        except ImportError:
            carb.log_warn("simready-thumbnail is not installed; thumbnail generation is unavailable")

    def on_shutdown(self) -> None:
        """Nothing to release; captures and workers clean up per call."""
