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

"""Diagram: Array views share one allocation; access scopes serialize on it."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "source/libraries/isaacsim/common/array/docs/images/array_views_and_access.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "Array views share one allocation; access scopes serialize on it",
        key="A scope on any view blocks a conflicting scope on every other view of the same allocation.",
        sid="av",
    )
    for code, x in (("a", 120), ("a.at(0)", 256), ("transpose(a)", 392)):
        v = d.box(f"view-{x}", x, 72, 112, name="Array", code=code)
        d.edge(f"shares-{x}", [(v["cx"], v["bot"]), (v["cx"], 200)])
    d.label("view-fields-1", 520, 94, "shape, strides, offset,")
    d.label("view-fields-2", 520, 110, "dtype, writeability")
    alloc = d.box(
        "alloc",
        120,
        200,
        384,
        name="Allocation (internal)",
        kind="hi",
        lines=["base pointer, capacity, device,", "producer event, reader events"],
    )
    d.label("refcount", 520, 240, "reference counted")

    rd = d.box("read", 40, 344, 240, name="ArrayReadAccess", code="const void*", lines=["readers overlap"], kind="ok")
    wr = d.box(
        "write",
        456,
        344,
        280,
        name="ArrayWriteAccess",
        code="void*",
        lines=["at most one; blocks every reader"],
        kind="bad",
    )
    d.edge("acq-read", [(200, alloc["bot"]), (200, rd["top"])], label="acquireRead(view)", at=(208, 316))
    d.edge("acq-write", [(472, alloc["bot"]), (472, wr["top"])], label="acquireWrite, tryAcquireWrite", at=(480, 316))
    d.rule(rd["r"], rd["cy"], wr["l"], wr["cy"])
    d.label("exclusive", (rd["r"] + wr["l"]) / 2, rd["cy"] - 8, "mutually exclusive", anchor="middle", quiet=False)
    return d
