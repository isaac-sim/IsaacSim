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

"""Diagram: Preparing a USD asset."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_asset_preparation.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "How do I prepare a USD asset?",
        key="Start with an existing USD asset or convert another format. Export is optional.",
        sid="assets",
    )
    d.box("existing", 24, 64, 224, name="Existing USD asset", lines=["local or via isaacsim.storage"])
    d.box("source", 24, 176, 224, name="Source file", lines=["URDF, MJCF, heightmap"])
    d.box("usd", 336, 120, 160, name="USD asset", lines=["for your scene"], kind="hi")
    d.box("export", 568, 120, 168, name="URDF file", lines=["articulated robots only"])
    d.edge("open", [(248, 92), (416, 92), (416, 120)], label="open", at=(272, 80))
    d.edge("convert", [(248, 204), (416, 204), (416, 176)], label="import", at=(272, 192))
    d.edge("save", [(496, 148), (568, 148)], label="export", at=(512, 136))
    return d
