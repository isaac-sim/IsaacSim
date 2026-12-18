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

"""Exercise the bundled Retrieve and Derive runtime against local USD packages."""

import functools
import json
import sys
import tempfile
from contextlib import AbstractContextManager, ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import omni.kit.test
from pxr import Gf, Usd, UsdGeom, UsdPhysics


class _LocalBackend:
    """Provide deterministic package files through Retrieve's storage protocol."""

    def __init__(self) -> None:
        """Start with no warmed files."""
        self.warmed = []

    def workspace_uri(self, uri: str) -> str:
        """Use the package path as its workspace URI."""
        return uri

    def read_json(self, uri: str) -> dict:
        """Read a package metadata file."""
        from simready.retrieve.backends.base import RetrieveNotFoundError

        path = Path(uri)
        if not path.exists():
            raise RetrieveNotFoundError(uri)
        return json.loads(path.read_text())

    def warm(self, uri: str) -> None:
        """Record a package file as downloaded."""
        from simready.retrieve.backends.base import RetrieveNotFoundError

        if not Path(uri).is_file():
            raise RetrieveNotFoundError(uri)
        self.warmed.append(uri)

    def join_uri(self, base: str, relative: str) -> str:
        """Join a package-relative path to its base."""
        return str(Path(base) / relative)


class TestRetrieve(omni.kit.test.AsyncTestCase):
    """Verify the delivered runtime with real USD and the upstream async API."""

    async def setUp(self) -> None:
        """Create a local package with two meshes, a dependency, and its metadata."""
        from simready.retrieve import fetch
        from simready.retrieve.backends.base import BOM_PATH, PACKAGING_NAME

        self._fetch = fetch
        self._temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self._temporary.cleanup)
        self._asset = Path(self._temporary.name) / "asset"
        self._asset.mkdir()
        self._source = self._asset / "asset.usda"
        stage = Usd.Stage.CreateNew(str(self._source))
        body = UsdGeom.Xform.Define(stage, "/Asset").GetPrim()
        stage.SetDefaultPrim(body)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdPhysics.RigidBodyAPI.Apply(body)
        for index in range(2):
            mesh = UsdGeom.Mesh.Define(stage, f"/Asset/Mesh{index}")
            mesh.CreatePointsAttr([Gf.Vec3f(index * 2, 0, 0), Gf.Vec3f(index * 2 + 1, 0, 0), Gf.Vec3f(index * 2, 1, 0)])
            mesh.CreateFaceVertexCountsAttr([3])
            mesh.CreateFaceVertexIndicesAttr([0, 1, 2])
            mesh.CreateSubdivisionSchemeAttr("none")
            UsdPhysics.CollisionAPI.Apply(mesh.GetPrim()).CreateCollisionEnabledAttr(False)
        stage.GetRootLayer().Save()
        stage = None
        (self._asset / "dependency.txt").write_text("preserve package dependencies")
        (self._asset / ".metadata").mkdir()
        (self._asset / BOM_PATH).write_text(
            json.dumps({"items": [{"relative_path": "asset.usda"}, {"relative_path": "dependency.txt"}]})
        )
        (self._asset / PACKAGING_NAME).write_text(json.dumps({"primary_usd": "asset.usda"}))

    async def test_fetch_preserves_package_dependencies(self) -> None:
        """Return the primary USD and download every file in the package."""
        backend = _LocalBackend()
        result = await self._fetch(str(self._asset), backend=backend)
        self.assertEqual(Path(result), self._source)
        self.assertIn(str(self._asset / "dependency.txt"), backend.warmed)
        stage = Usd.Stage.Open(result)
        self.assertEqual(len([p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]), 2)

    async def test_worker_quits_when_result_cannot_be_written(self) -> None:
        """Quit with an error code when the result file setting or path is unusable."""
        from isaacsim.asset.retrieve import worker

        for result_path in (None, self._temporary.name):
            with self.subTest(result_path=result_path):
                settings = {"/exts/isaacsim.asset.retrieve/resultFile": result_path}
                quit_app = Mock()
                with (
                    patch.object(worker.carb.settings, "get_settings", return_value=settings),
                    patch.object(worker.omni.kit.app, "get_app", return_value=SimpleNamespace(post_quit=quit_app)),
                    patch.object(worker.traceback, "print_exc"),
                ):
                    await worker.run()
                quit_app.assert_called_once_with(1)

    async def _run_worker(self, request: dict, *patches: AbstractContextManager) -> tuple[dict, Mock]:
        """Run the worker on a request and return its result and exit-code mock."""
        from isaacsim.asset.retrieve import worker

        result = Path(self._temporary.name) / "result.json"
        request_file = Path(self._temporary.name) / "request.json"
        request_file.write_text(json.dumps(request))
        settings = {
            "/exts/isaacsim.asset.retrieve/requestFile": str(request_file),
            "/exts/isaacsim.asset.retrieve/resultFile": str(result),
        }
        quit_app = Mock()
        with ExitStack() as stack:
            for context in (
                *patches,
                patch.object(worker.carb.settings, "get_settings", return_value=settings),
                patch.object(worker.omni.kit.app, "get_app", return_value=SimpleNamespace(post_quit=quit_app)),
                patch.object(worker.traceback, "print_exc"),
            ):
                stack.enter_context(context)
            await worker.run()
        return json.loads(result.read_text()), quit_app

    async def test_worker_derives_profile_copy(self) -> None:
        """Derive an optimized copy through the worker and leave the downloaded package unchanged."""
        import simready.retrieve

        source = self._source.read_bytes()
        local_fetch = functools.partial(self._fetch, backend=_LocalBackend())
        response, quit_app = await self._run_worker(
            {"uri": str(self._asset), "profile": "Asset-Optimization@1.1.0"},
            patch.object(simready.retrieve, "fetch", local_fetch),
        )
        quit_app.assert_called_once_with(0)
        derived = Path(response["path"])
        self.assertNotEqual(derived, self._source)
        self.assertEqual(self._source.read_bytes(), source)
        stage = Usd.Stage.Open(str(derived))
        self.assertTrue(stage.GetDefaultPrim())
        meshes = [prim for prim in stage.Traverse() if prim.IsA(UsdGeom.Mesh)]
        # The fixture's two render-only meshes are merged and lose their disabled collision schemas.
        self.assertEqual(len(meshes), 1)
        self.assertFalse(meshes[0].HasAPI(UsdPhysics.CollisionAPI))

    async def test_worker_reports_missing_runtime(self) -> None:
        """Report an unavailable bundled runtime through the result file and quit with an error code."""
        response, quit_app = await self._run_worker(
            {"uri": str(self._asset)}, patch.dict(sys.modules, {"simready.retrieve": None})
        )
        self.assertIn("simready.retrieve", response["error"])
        quit_app.assert_called_once_with(1)
