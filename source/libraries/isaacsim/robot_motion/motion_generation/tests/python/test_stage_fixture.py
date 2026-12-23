# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Native stage contexts remain independent and release their cache entries."""

from isaacsim.context.usd import Backend, make_usd_context
from pxr import Usd, UsdUtils

from .stage_fixture import StandaloneStageTestCase


def test_stage_fixture_isolation() -> None:
    """A fixture closes its stage without affecting another live context."""
    previous = make_usd_context(Backend.OPENUSD)
    previous.create()
    try:
        previous_id = previous.stage_id

        class StageProbe(StandaloneStageTestCase):
            def test_owned_stage(self) -> None:
                self.assertNotEqual(self._local_context.stage_id, previous_id)

        probe = StageProbe("test_owned_stage")
        result = probe.run()
        assert result.wasSuccessful(), result.errors + result.failures
        assert not UsdUtils.StageCache.Get().Contains(Usd.StageCache.Id.FromLongInt(probe._stage_id))
        assert previous.stage_id == previous_id
    finally:
        previous.close()
