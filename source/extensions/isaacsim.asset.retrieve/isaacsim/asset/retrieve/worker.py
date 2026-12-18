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

"""Execute one retrieval request in the headless Kit worker."""

import json
import traceback
from pathlib import Path

import carb.settings
import omni.kit.app


async def run() -> None:
    """Run the requested retrieval, write the USD path or error to the result file, and quit.

    The worker exits with code 0 on success and 1 on any failure.
    """
    exit_code = 1
    try:
        settings = carb.settings.get_settings()
        result = Path(settings.get("/exts/isaacsim.asset.retrieve/resultFile"))
        try:
            # Import here so a missing or broken bundled runtime is reported like any request failure.
            from simready.retrieve import fetch

            request = json.loads(Path(settings.get("/exts/isaacsim.asset.retrieve/requestFile")).read_text())
            path = await fetch(
                request["uri"], request.get("profile"), derive_cache_path=request.get("derive_cache_path")
            )
            response = {"path": path}
            exit_code = 0
        except Exception as error:
            traceback.print_exc()
            response = {"error": f"{type(error).__name__}: {error}"}
        result.write_text(json.dumps(response))
    except Exception:
        exit_code = 1
        traceback.print_exc()
    finally:
        omni.kit.app.get_app().post_quit(exit_code)
