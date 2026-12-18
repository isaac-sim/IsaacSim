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

"""Private fresh-Kit worker for persisted-asset validation; invoked only through the service."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path

import omni.kit.app
import omni.usd


async def _main() -> None:
    from isaacsim.asset.validation.ui.controller import ValidationController
    from isaacsim.asset.validation.ui.profile_resolver import ProfileResolver
    from isaacsim.asset.validation.ui.report import build_report
    from isaacsim.asset.validation.ui.saved_validation import _failure_report

    request = json.loads(Path("request.json").read_text(encoding="utf-8"))
    controller = ValidationController()
    try:
        controller.set_profile(ProfileResolver().resolve(request["profile_id"], request["version"]))
        context = omni.usd.get_context()
        opened, message = await context.open_stage_async(request["asset_to_open"])
        if not opened or context.get_stage() is None:
            raise RuntimeError(f"Could not open saved asset: {message}")
        controller.set_asset(context.get_stage())
        controller.validate_sync()
        report = build_report(
            controller.results,
            controller.profile,
            request["asset"],
            [feature.definition.feature_id for feature in controller.selected_features],
        )
        report["run"] = {
            "status": "error" if controller.error_message else "complete",
            "error": controller.error_message,
            "persisted_asset": True,
        }
    except Exception as exc:
        report = _failure_report(request["asset"], request["profile_id"], request["version"], str(exc))
    Path("report.json").write_text(json.dumps(report), encoding="utf-8")
    controller.cleanup()
    omni.usd.get_context().close_stage()
    omni.kit.app.get_app().post_quit()


asyncio.ensure_future(_main())
