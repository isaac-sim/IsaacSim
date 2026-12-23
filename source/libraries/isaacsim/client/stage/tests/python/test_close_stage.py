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

"""Test that closing the stage through the stage view lets the context's operations in progress finish."""

import sys
import threading
import time

import isaacsim_test
import numpy as np
import pytest
from isaacsim.client.stage import Stage
from isaacsim.context.usd import Backend, make_usd_context


def _close_while_a_listener_reads() -> None:
    """Close the stage from another thread while a notice listener of a write reads the context."""
    from pxr import Tf, Usd, UsdUtils

    context = make_usd_context(Backend.OPENUSD)
    context.create_from_string('#usda 1.0\ndef Xform "Body"\n{\n    float x = 1\n}\n')
    stage = UsdUtils.StageCache.Get().Find(Usd.StageCache.Id.FromLongInt(context.stage_id))
    closer = threading.Thread(target=Stage(context).close_stage, daemon=True)
    read: list[np.ndarray] = []

    def on_change(_notice, _sender):
        if closer.is_alive() or read:
            return
        closer.start()
        # Give `close_stage()` time to wait for the write, which holds the context shared.
        time.sleep(0.2)
        read.append(context.read("/Body", "x").numpy())

    listener = Tf.Notice.Register(Usd.Notice.ObjectsChanged, on_change, stage)
    try:
        context.write("/Body", "x", np.array([[2.0]], np.float32))
    finally:
        listener.Revoke()
    closer.join()
    np.testing.assert_array_equal(read[0].reshape(-1), [2.0])
    assert context.stage_id == -1


@pytest.mark.xfail(
    sys.platform == "win32",
    reason="std::shared_mutex is an SRW lock on Windows; a nested shared hold waits behind a waiting exclusive one",
    strict=True,
)
def test_close_stage_lets_a_listener_read_during_the_write_it_waits_for() -> None:
    """Check a notice listener can read the context during a write while `close_stage()` waits on another thread."""
    isaacsim_test.run_in_subprocess(__file__, "_close_while_a_listener_reads", timeout=30)
