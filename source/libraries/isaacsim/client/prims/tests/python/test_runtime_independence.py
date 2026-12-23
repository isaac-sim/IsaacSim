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


"""Verify that client imports and sensor authoring work with minimal runtime dependencies."""

import subprocess
import sys
import textwrap


def test_client_imports_with_common_only() -> None:
    """Import all client entry points with other Isaac Sim packages blocked."""
    script = textwrap.dedent("""
        import importlib
        import importlib.abc
        import sys
        from collections.abc import Sequence
        from types import ModuleType

        class RejectOtherIsaacSimPackages(importlib.abc.MetaPathFinder):
            def find_spec(
                self, fullname: str, path: Sequence[str] | None = None, target: ModuleType | None = None
            ) -> None:
                if fullname.startswith("isaacsim.") and fullname.split(".")[1] not in {"client", "common"}:
                    raise AssertionError(f"Unexpected Isaac Sim package import: {fullname}")
                return None

        sys.meta_path.insert(0, RejectOtherIsaacSimPackages())
        for name in ("isaacsim.client.prims", "isaacsim.client.stage", "isaacsim.client.utils"):
            importlib.import_module(name)
    """)
    subprocess.run([sys.executable, "-c", script], check=True, timeout=30)


def test_client_sensor_authoring_without_renderer() -> None:
    """Create and wrap sensors with renderer imports blocked in a fresh process."""
    script = textwrap.dedent("""
        import importlib
        import importlib.abc
        import sys

        forbidden = (
            "isaacsim.simulation", "isaacsim.rendering", "isaacsim.sensors", "ovrtx", "carb", "omni.kit",
        )

        class RejectRenderer(importlib.abc.MetaPathFinder):
            def find_spec(self, fullname, path=None, target=None):
                if any(fullname == name or fullname.startswith(name + ".") for name in forbidden):
                    raise AssertionError("Client attempted a renderer or simulation import: " + fullname)
                return None

        sys.meta_path.insert(0, RejectRenderer())
        for name in (
            "isaacsim.client.prims",
            "isaacsim.client.prims.materials",
            "isaacsim.client.prims.physics",
            "isaacsim.client.stage",
            "isaacsim.client.utils",
        ):
            importlib.import_module(name)
        from isaacsim.client.prims.sensors.rendered import (
            AcousticSensor, CameraSensor, DepthCameraSensor, LidarSensor, RadarSensor, StructuredLightSensor,
        )
        from isaacsim.context.usd import Backend, make_usd_context

        for backend in (Backend.OPENUSD, Backend.OVSTAGE):
            context = make_usd_context(backend)
            context.create()
            try:
                for sensor_type in (AcousticSensor, CameraSensor, DepthCameraSensor, LidarSensor, RadarSensor):
                    paths = [f"/{sensor_type.__name__}/A", f"/{sensor_type.__name__}/B"]
                    sensor = sensor_type.define(context, paths)
                    wrapped = sensor_type(context, paths)
                    assert wrapped.get_render_products().paths == sensor.get_render_products().paths
                    assert wrapped.get_render_vars().paths
                sensor = StructuredLightSensor.define(context, "/Structured", pattern_textures=["file:///pattern.png"], direction_texture="file:///direction.png")
                assert StructuredLightSensor(context, "/Structured").get_render_products().paths == (
                    sensor.get_render_products().paths
                )
            finally:
                context.close()
        assert not any(
            name == prefix or name.startswith(prefix + ".")
            for name in sys.modules for prefix in forbidden
        )
    """)
    subprocess.run([sys.executable, "-c", script], check=True, timeout=30)


def test_client_and_ovstage_imports_without_openusd() -> None:
    """Import client and native OVStage packages without loading application OpenUSD."""
    script = textwrap.dedent("""
        import importlib.abc
        import sys

        class RejectOpenUsd(importlib.abc.MetaPathFinder):
            def find_spec(self, fullname, path=None, target=None):
                if fullname == "pxr" or fullname.startswith("pxr.") or fullname.startswith("isaacsim.usd.openusd"):
                    raise AssertionError("Unexpected application OpenUSD import: " + fullname)
                return None

        sys.meta_path.insert(0, RejectOpenUsd())
        import isaacsim.client.prims
        import isaacsim.usd.ovstage
    """)
    result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stdout + result.stderr
