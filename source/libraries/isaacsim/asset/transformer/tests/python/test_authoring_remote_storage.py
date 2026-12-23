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

"""Fake opaque storage verifies portable remote Save revision and recovery behavior."""

import hashlib
import tempfile
import unittest
from pathlib import Path

from isaacsim.asset.transformer.authoring.targeted_save import (
    AuthoringBaseline,
    SaveConflictError,
    ValidatedSave,
    _decode_layer_image,
    _encode_layer_image,
    collect_authored_deltas,
    commit_targeted_save,
    plan_targeted_save,
    retry_targeted_save,
    validate_targeted_save,
)
from isaacsim.asset.transformer.models import RuleProfile, RuleSpec
from pxr import Sdf, Usd


class FakeRemoteStorage:
    """In-memory remote URL map with conditional replacement and fault hooks.

    Args:
        layers: File-backed USD layers whose bytes seed the fake service.
    """

    def __init__(self, layers: tuple[Sdf.Layer, ...]) -> None:
        self.images = {layer.identifier: Path(layer.realPath).read_bytes() for layer in layers if layer.realPath}
        self.writable = True
        self.fail_after_write = False
        self.fail_on_write_number = 0
        self.corrupt_on_write_number = 0
        self.writes = 0
        self.urls = {
            identifier: f"omniverse://test.example/asset/{Path(identifier).name}" for identifier in self.images
        }

    def read_bytes(self, layer: Sdf.Layer) -> bytes:
        """Read the exact image from the fake remote namespace.

        Args:
            layer: Layer identifying the stored image.

        Returns:
            Stored bytes.
        """
        return self.images[layer.identifier]

    def can_write(self, layer: Sdf.Layer) -> bool:
        """Check the fake remote ACL.

        Args:
            layer: Layer being checked.

        Returns:
            Whether replacement is permitted.
        """
        return self.writable and layer.identifier in self.images

    def replace_if_revision(self, layer: Sdf.Layer, expected_digest: str, contents: bytes) -> None:
        """Conditionally replace one fake URL, optionally failing around the write.

        Args:
            layer: Layer identifying the stored image.
            expected_digest: Reviewed SHA-256 image digest.
            contents: Exact output bytes.
        """
        if not self.can_write(layer):
            raise PermissionError(self.urls[layer.identifier])
        if hashlib.sha256(self.images[layer.identifier]).hexdigest() != expected_digest:
            raise SaveConflictError("Fake remote revision changed")
        self.writes += 1
        if self.fail_on_write_number == self.writes and not self.fail_after_write:
            raise RuntimeError("injected remote write failure")
        self.images[layer.identifier] = contents
        if self.corrupt_on_write_number == self.writes:
            self.images[layer.identifier] += b"\n"
        if self.fail_on_write_number == self.writes and self.fail_after_write:
            raise RuntimeError("injected after durable write")


class TestRemoteStorage(unittest.TestCase):
    """Exercise Save through injected bytes with no USD resolver or Kit imports."""

    def setUp(self) -> None:
        """Build an eligible local composition but store writes only in memory."""
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        physics = self.root / "payloads" / "Physics"
        physics.mkdir(parents=True)
        base = Usd.Stage.CreateNew(str(self.root / "base.usda"))
        base.SetDefaultPrim(base.DefinePrim("/Robot", "Xform"))
        base.GetRootLayer().Save()
        shared = Usd.Stage.CreateNew(str(physics / "physics.usda"))
        shared.SetDefaultPrim(shared.DefinePrim("/Robot", "Xform"))
        shared.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(0.5)
        shared.GetRootLayer().Save()
        engine = Usd.Stage.CreateNew(str(physics / "physx.usda"))
        engine.SetDefaultPrim(engine.DefinePrim("/Robot", "Xform"))
        engine.GetRootLayer().subLayerPaths.append("physics.usda")
        engine.GetRootLayer().Save()
        self.stage = Usd.Stage.CreateNew(str(self.root / "asset.usda"))
        robot = self.stage.DefinePrim("/Robot", "Xform")
        self.stage.SetDefaultPrim(robot)
        robot.GetReferences().AddReference("base.usda")
        robot.GetReferences().AddReference("payloads/Physics/physx.usda")
        robot.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(1.0)
        self.stage.GetRootLayer().Save()
        self.profile = RuleProfile(
            "Remote",
            rules=[
                RuleSpec(
                    "Physics",
                    "test.PropertyRoutingRule",
                    "payloads/Physics",
                    {"stage_name": "physics.usda", "properties": ["physics:mass"]},
                )
            ],
        )
        self.backend = FakeRemoteStorage(tuple(self.stage.GetUsedLayers()))

    def _review(self) -> ValidatedSave:
        """Review one interface-to-shared routed edit with fake storage.

        Returns:
            Validated selective Save carrying the same backend.
        """
        baseline = AuthoringBaseline.capture(self.stage, storage=self.backend)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(2.0)
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        selected = [
            delta.id for delta in deltas if delta.spec_path == "/Robot.physics:mass" and delta.field == "attributeSpec"
        ]
        self.assertEqual(len(selected), 1)
        return validate_targeted_save(self.stage, baseline, plans, selected, storage=self.backend)

    def test_remote_success_writes_exact_images_without_touching_local_files(self) -> None:
        """Destination and cleanup commit through fake URLs and checkpoint there."""
        disk = {identifier: Path(identifier).read_bytes() for identifier in self.backend.images}
        reviewed = self._review()
        result = commit_targeted_save(self.stage, reviewed, storage=self.backend)
        self.assertEqual(result.failed, ())
        self.assertEqual(len(result.persisted), 2)
        self.assertIs(result.checkpoint.storage, self.backend)
        self.assertEqual({identifier: Path(identifier).read_bytes() for identifier in disk}, disk)
        source_bytes = self.backend.images[self.stage.GetRootLayer().identifier]
        destination = next(layer for layer in self.stage.GetUsedLayers() if layer.realPath.endswith("physics.usda"))
        destination_bytes = self.backend.images[destination.identifier]
        self.assertIn(
            "float physics:mass = 2", _decode_layer_image(self.backend.urls[destination.identifier], destination_bytes)
        )
        self.assertNotIn(
            "float physics:mass = 2",
            _decode_layer_image(self.backend.urls[self.stage.GetRootLayer().identifier], source_bytes),
        )
        self.assertEqual(collect_authored_deltas(self.stage, result.checkpoint), ())

    def test_remote_revision_and_permission_changes_abort_before_write(self) -> None:
        """A stale fake URL or changed ACL cannot clear source opinions."""
        reviewed = self._review()
        source = self.stage.GetRootLayer()
        before = source.ExportToString()
        self.backend.writable = False
        result = commit_targeted_save(self.stage, reviewed, storage=self.backend)
        self.assertTrue(result.failed)
        self.assertEqual(self.backend.writes, 0)
        self.assertEqual(source.ExportToString(), before)
        self.backend.writable = True
        destination = next(layer for layer in self.stage.GetUsedLayers() if layer.realPath.endswith("physics.usda"))
        self.backend.images[destination.identifier] += b"\n"
        with self.assertRaisesRegex(SaveConflictError, "changed after review"):
            commit_targeted_save(self.stage, reviewed, storage=self.backend)
        self.assertEqual(self.backend.writes, 0)
        self.assertEqual(source.ExportToString(), before)

    def test_remote_partial_recovery_confirms_durable_output_and_retries_cleanup(self) -> None:
        """Throw-after-write is recognized, and retry preserves destination bytes."""
        reviewed = self._review()
        self.backend.fail_on_write_number = 1
        self.backend.fail_after_write = True
        partial = commit_targeted_save(self.stage, reviewed, storage=self.backend)
        self.assertTrue(partial.failed)
        self.assertIsNotNone(partial.recovery)
        self.assertEqual(len(partial.persisted), 1)
        destination_image = self.backend.images[partial.persisted[0]]
        self.backend.fail_on_write_number = 0
        done = retry_targeted_save(partial.recovery, storage=self.backend)
        self.assertEqual(done.failed, ())
        self.assertEqual(self.backend.images[partial.persisted[0]], destination_image)
        self.assertEqual(collect_authored_deltas(self.stage, done.checkpoint), ())

    def test_output_verification_data_loss_preserves_prior_recovery(self) -> None:
        """A later corrupt output retains the earlier confirmed layer and retry token."""
        reviewed = self._review()
        source_identifier = self.stage.GetRootLayer().identifier
        source_before = self.backend.images[source_identifier]
        self.backend.corrupt_on_write_number = 2

        partial = commit_targeted_save(self.stage, reviewed, storage=self.backend)

        self.assertEqual(len(partial.persisted), 1)
        self.assertEqual(partial.failed, (source_identifier,))
        self.assertIsNotNone(partial.recovery)

        self.backend.images[source_identifier] = source_before
        self.backend.corrupt_on_write_number = 0
        done = retry_targeted_save(partial.recovery, storage=self.backend)
        self.assertEqual(done.failed, ())
        self.assertEqual(collect_authored_deltas(self.stage, done.checkpoint), ())

    def test_url_crate_encoding_and_snapshot_decode_are_byte_exact(self) -> None:
        """Opaque .usd URL uses backend bytes to retain underlying crate format."""
        text = self.stage.GetRootLayer().ExportToString()
        crate = _encode_layer_image("omniverse://test.example/asset/model.usd", text, format_id="usdc")
        self.assertTrue(crate.startswith(b"PXR-USDC"))
        changed = text.replace("physics:mass = 1", "physics:mass = 3")
        output = _encode_layer_image("omniverse://test.example/asset/model.usd", changed, existing_bytes=crate)
        self.assertTrue(output.startswith(b"PXR-USDC"))
        self.assertIn("physics:mass = 3", _decode_layer_image("omniverse://test.example/asset/model.usd", output))


if __name__ == "__main__":
    unittest.main()
