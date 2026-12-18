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

"""One owned USD change listener per observed stage, used by read-only stage checks."""

from __future__ import annotations

from collections.abc import Callable

from pxr import Sdf, Tf, Usd


class StageWatch:
    """Hold a stage and its ``ObjectsChanged`` listener together so both are released at once.

    Args:
        stage: Stage to observe.
        on_changed: Called with each change notice for this stage.
    """

    def __init__(self, stage: Usd.Stage, on_changed: Callable[[Usd.Notice.ObjectsChanged], None]) -> None:
        self.stage: Usd.Stage | None = stage
        self._notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, lambda notice, _sender: on_changed(notice), stage)

    def close(self) -> None:
        """Stop observing and drop the stage reference; safe to call repeatedly."""
        if self._notice is not None:
            self._notice.Revoke()
            self._notice = None
        self.stage = None


def changed_prim_paths(
    notice: Usd.Notice.ObjectsChanged, include_info_change: Callable[[Sdf.Path], bool] = lambda _path: True
) -> list[Sdf.Path]:
    """Return the prims a notice resynced or changed, filtering property-only changes.

    Args:
        notice: Change notice to read.
        include_info_change: Whether a changed property or metadata path counts.

    Returns:
        Prim paths of every structural change and every included property change.
    """
    paths = [path.GetPrimPath() for path in notice.GetResyncedPaths()]
    paths.extend(path.GetPrimPath() for path in notice.GetChangedInfoOnlyPaths() if include_info_change(path))
    return paths
