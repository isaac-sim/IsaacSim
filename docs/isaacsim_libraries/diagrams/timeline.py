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

"""Diagram: Activations run in time order, then in position order."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_timeline.svg"


def _slug_ms(ms: float) -> str:
    return str(round(ms * 10))


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "Activations run in time order, then in position order",
        key="Filled = wrote output. Hollow = no output. All start at zero. Arrows show later triggers.",
        sid="tl",
    )
    left, right = 272, 712
    X = lambda ms: round(left + (right - left) * ms / 100)  # noqa: E731
    rows = {"producer": 112, "controller": 168, "reporter": 224}
    d.label("lane-producer", 24, rows["producer"] + 4, "producer: 60 Hz, position 1", quiet=False)
    d.label("lane-controller", 24, rows["controller"] + 4, "controller: reactive, position 2", quiet=False)
    d.label("lane-reporter", 24, rows["reporter"] + 4, "reporter: 30 Hz, position 3", quiet=False)
    for y in rows.values():
        d.rule(left - 16, y, right + 8, y)
    producer = [
        (0, True),
        (100 / 6, False),
        (100 / 3, True),
        (50, True),
        (200 / 3, True),
        (250 / 3, False),
        (100, True),
    ]
    for k, (ms, wrote) in enumerate(producer):
        d.dot(f"p{k}", X(ms), rows["producer"], hollow=not wrote)
        if wrote and ms > 0:
            d.edge(f"trigger-{k}", [(X(ms), rows["producer"] + 8), (X(ms), rows["controller"] - 8)], kind="new")
    for k, ms in enumerate([0, 100 / 3, 50, 200 / 3, 100]):
        d.dot(f"c{k}", X(ms), rows["controller"])
    for k, ms in enumerate([0, 100 / 3, 200 / 3, 100]):
        d.dot(f"r{k}", X(ms), rows["reporter"], hollow=True)
    axis = 264
    d.rule(left, axis, right, axis)
    for ms, words in [
        (0, "0"),
        (100 / 6, "16.7"),
        (100 / 3, "33.3"),
        (50, "50"),
        (200 / 3, "66.7"),
        (250 / 3, "83.3"),
        (100, "100 ms"),
    ]:
        d.rule(X(ms), axis, X(ms), axis + 6)
        d.label(f"tick-{_slug_ms(ms)}", X(ms), axis + 22, words, anchor="middle")
    d.label("axis", 24, axis + 22, "simulation time")
    return d
