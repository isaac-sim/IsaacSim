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

"""The list of declared string names matches the ``string`` attributes Isaac's own schemas declare.

``isaacsim.usd.ovstage`` reads these names as text and the host keeps them read-only, both from one installed list.
The schemas are read as plain layers, with no plugin registration, so no copy of a schema can stand in for another.
"""

from __future__ import annotations

import os
from pathlib import Path

import isaacsim
from isaacsim.application.host.impl.stage_access import declared_strings
from isaacsim.usd.ovstage import declared_strings as installed_list
from pxr import Sdf

_STRING_TYPES = {"string": False, "string[]": True}


def _declarations(layer: Sdf.Layer) -> tuple[set[str], dict[str, bool]]:
    """The schema classes of a layer and the string attributes they declare directly, with each one's rank."""
    classes = set()
    declared: dict[str, bool] = {}
    for prim in layer.rootPrims:
        if prim.name == "GLOBAL":
            continue
        classes.add(prim.name)
        strings = [attribute for attribute in prim.attributes if str(attribute.typeName) in _STRING_TYPES]
        if strings and prim.customData.get("apiSchemaType") == "multipleApply":
            raise AssertionError(f"{layer.identifier}: multiple-apply {prim.name} declares strings by template")
        for attribute in strings:
            array = _STRING_TYPES[str(attribute.typeName)]
            if declared.setdefault(attribute.name, array) != array:
                raise AssertionError(f"{layer.identifier}: {attribute.name} is declared with two ranks")
    return classes, declared


def _source_families() -> dict[Path, tuple[set[str], dict[str, bool]]]:
    """Every schema source layer of the libraries, found by its GLOBAL library name, with its declarations."""
    resources = Path(os.environ["ISAACSIM_TEST_RESOURCE_ROOT"]).resolve()
    libraries = next(path for path in resources.parents if (path / "isaacsim_usd_schemas").is_dir())
    families = {}
    for path in sorted(libraries.rglob("*.usda")):
        if path.name == "generatedSchema.usda" or "tests" in path.parts or "node_modules" in path.parts:
            continue
        text = path.read_text(encoding="utf-8", errors="replace")
        if '"GLOBAL"' in text and "libraryName" in text:
            families[path] = _declarations(Sdf.Layer.OpenAsAnonymous(str(path)))
    return families


def _installed_artifacts() -> list[Path]:
    """Each schema artifact the libraries install for OVStage, one per installing module where the tree keeps them."""
    artifacts = set()
    for directory in map(Path, isaacsim.__path__):
        artifacts.update(directory.glob("lib/third-party-schemas/*/generatedSchema.usda"))
        for root in directory.parents[:3]:
            artifacts.update(root.glob("modules/*/lib/third-party-schemas/*/generatedSchema.usda"))
    return sorted(artifacts)


def test_the_list_equals_the_strings_isaac_schemas_declare() -> None:
    """The union of the families' string declarations is the list, which the host reads too."""
    families = _source_families()
    names = {path.stem for path in families}
    assert {"RobotSchema", "SensorSchema"} <= names, names
    union: dict[str, bool] = {}
    for path, (_, declared) in families.items():
        for name, array in declared.items():
            assert union.setdefault(name, array) == array, (path, name)
    listed = dict(installed_list())
    assert union == listed
    assert declared_strings() == frozenset(listed)


def test_each_installed_schema_artifact_matches_its_source() -> None:
    """Every installed copy, such as the robot schema under both OVStage and PhysX, declares its source's strings."""
    families = _source_families()
    artifacts = _installed_artifacts()
    matched = set()
    for artifact in artifacts:
        classes, declared = _declarations(Sdf.Layer.OpenAsAnonymous(str(artifact)))
        sources = [path for path, (source_classes, _) in families.items() if classes & source_classes]
        if not sources:
            continue  # a third-party schema that Isaac does not own
        assert len(sources) == 1, (artifact, sources)
        assert declared == families[sources[0]][1], artifact
        matched.add((artifact, sources[0].stem))
    robot = {artifact for artifact, source in matched if source == "RobotSchema"}
    assert robot and any(source == "SensorSchema" for _, source in matched), artifacts
    # A build tree keeps each module's copy apart: OVStage's and PhysX's robot schema are checked one by one.
    if any("modules" in artifact.parts for artifact in artifacts):
        owners = {artifact.parents[3].name for artifact in robot if "modules" in artifact.parts}
        assert {"isaacsim.usd.ovstage", "isaacsim.physics_engines.physx"} <= owners, robot
