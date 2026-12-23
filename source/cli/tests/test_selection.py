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

"""Library selection rules, checked against the real library graph."""

import pytest
from isaacsim_cli.core import selection


def test_closure_lists_dependencies_first(packages: dict[str, dict]) -> None:
    """Verify selection closure returns dependencies in dependency order.

    Args:
        packages: Package catalog fixture.
    """
    result = selection.resolve(["isaacsim_context"], packages)
    assert not result.errors and result.explicit == ("isaacsim_context",)
    assert result.closure[-1] == "isaacsim_context" and result.closure.index("isaacsim_common") == 0
    assert result.required_by["isaacsim_physics"] == ("isaacsim_context",)


def test_names_are_interchangeable_and_deduplicated(packages: dict[str, dict]) -> None:
    """Verify package and artifact names resolve to the same selection.

    Args:
        packages: Package catalog fixture.
    """
    spellings = ["isaacsim-client", "isaacsim_client", "Isaacsim.Client", "isaacsim_client"]
    assert selection.resolve(spellings, packages) == selection.resolve(["isaacsim_client"], packages)


def test_implied_reasons_name_the_chosen_libraries(packages: dict[str, dict]) -> None:
    """Verify implied dependencies show why they were included.

    Args:
        packages: Package catalog fixture.
    """
    two = selection.resolve(["isaacsim_physics", "isaacsim_rendering_lite_gl"], packages)
    assert "isaacsim_simulation" not in two.closure
    assert two.required_by["isaacsim_common"] == ("isaacsim_physics", "isaacsim_rendering_lite_gl")
    assert two.required_by["isaacsim_rendering"] == ("isaacsim_rendering_lite_gl",)
    assert "isaacsim_physics" not in two.required_by


@pytest.mark.parametrize(
    ("chosen", "warns"),
    [
        (["isaacsim_physics"], True),
        (["isaacsim_physics", "isaacsim_physics_engines"], True),
        (["isaacsim_physics", "isaacsim_physics_engines_physx"], False),
        (["isaacsim_physics", "isaacsim_physics_engines_newton"], False),
        (["isaacsim_robot_motion"], False),
        (["isaacsim_robot_schema"], False),
    ],
)
def test_physics_without_an_engine_warns(packages: dict[str, dict], chosen: list[str], warns: bool) -> None:
    """Verify physics without an engine produces a warning.

    Args:
        packages: Package catalog fixture.
        chosen: Selected libraries.
        warns: Whether a warning is expected.
    """
    result = selection.resolve(chosen, packages)
    assert not result.errors and bool(result.warnings) == warns
    assert not warns or "PhysX" in result.warnings[0] and "Newton" in result.warnings[0]


def test_bad_selections_are_errors(packages: dict[str, dict]) -> None:
    """Verify invalid library names are rejected.

    Args:
        packages: Package catalog fixture.
    """
    result = selection.resolve(["isaacsim_clinet", "isaacsim_common"], packages)
    assert result.errors == ("Unknown library: isaacsim_clinet. Did you mean isaacsim_client?",)
    assert result.explicit == ("isaacsim_common",)
    assert selection.resolve([], packages).errors == ("Select at least one library.",)


def test_missing_dependencies_are_errors() -> None:
    """Verify missing required dependencies are reported."""
    catalog = {"isaacsim-a": {"dependencies": ["isaacsim-b"]}, "isaacsim-b": {"dependencies": ["isaacsim-gone"]}}
    result = selection.resolve(["isaacsim-a"], catalog)
    assert result.errors == ("isaacsim_b requires isaacsim_gone, which is not in this release.",)


def test_rule_is_skipped_when_catalog_has_no_engines() -> None:
    """Verify physics engine rule is skipped when catalog has no engines."""
    catalog = {"isaacsim-physics": {"dependencies": []}}
    assert not selection.resolve(["isaacsim_physics"], catalog).warnings
