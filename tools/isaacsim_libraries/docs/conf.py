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

"""Sphinx configuration for the standalone Isaac Sim library documentation."""

from pathlib import Path
from typing import Any

import physx_usd_schemas  # noqa: F401 — register full schemas before autodoc imports library wrappers.

from tools.isaacsim_libraries.docs.isaacsim_libraries_versions import LIBRARY_VERSION, PROJECT_NAME, RELEASE_SERIES

ROOT = Path(__file__).resolve().parents[3]
BUILD = ROOT / "_build/docs/isaacsim-libraries"
project = PROJECT_NAME
version = RELEASE_SERIES
release = LIBRARY_VERSION
copyright = "2023-2026, NVIDIA CORPORATION & AFFILIATES"
# Declare theme defaults before Sphinx compares cached configuration. The theme
# otherwise sets these at builder-inited, forcing a source reread on every run.
author = "NVIDIA Corporation"
toc_object_entries_show_parents = "hide"
maximum_signature_line_length = 70

extensions = [
    "sphinx.ext.autodoc",
    "sphinx.ext.autosummary",
    "sphinx.ext.napoleon",
    "myst_parser",
    "sphinx_design",
    "sphinx_copybutton",
    "sphinxcontrib.mermaid",
    "breathe",
    "exhale",
    "tools.isaacsim_libraries.docs.isaacsim_libraries_native_api",
    "tools.isaacsim_libraries.docs.references",
    # Fails every builder on links to internal-only hosts, including raw HTML hrefs.
    "tools.isaacsim_libraries.docs.external_link_policy",
]
source_suffix = {".rst": "restructuredtext", ".md": "markdown"}
master_doc = "index"
exclude_patterns = ["**/__pycache__", ".pixi", "applications/*/*.md"]
myst_heading_anchors = 6
autosummary_generate = True
html_theme = "nvidia_sphinx_theme"
html_static_path = [str(BUILD / "source/_static")]
html_title = project
html_theme_options = {
    "announcement": "Alpha: These incomplete and rapidly evolving APIs can change without notice. Do not use them in production.",
}
breathe_projects = {"isaacsim-libraries": str(BUILD / "doxygen/xml")}
breathe_default_project = "isaacsim-libraries"
breathe_default_members = ("members", "protected-members")
exhale_args = {
    "containmentFolder": str(BUILD / "source/native-api"),
    "rootFileName": "EXCLUDE",
    "doxygenStripFromPath": str(BUILD / "doxygen-input"),
    "exhaleExecutesDoxygen": False,
    "pageLevelConfigMeta": ":orphan:",
}

# Scheduled external link check (`build_docs.py --linkcheck`). Third-party anchors
# are often inserted by JavaScript, so only page availability is checked; local
# targets are validated by validate_rendered_docs. Do not ignore whole external
# domains: 403 and 404 results are the evidence this check exists to collect.
linkcheck_ignore = [
    # API comments name URL schemes and loopback addresses that are not pages.
    r"^[a-z][a-z0-9+.-]*://$",
    r"^https?://(?:127\.0\.0\.1|localhost|\[::1\])(?::\d+)?(?:/.*)?$",
]
linkcheck_anchors = False

autoclass_content = "both"
autodoc_member_order = "groupwise"
nitpicky = True
nitpick_ignore_regex = [
    # External SDK types and implementation details have no public API targets.
    # Library names remain strict; abbreviated public names resolve via references.py.
    ("cpp:identifier", r"(?:pxr|nanobind|nlohmann)(?:::.*)?"),
    # Generated OV Sim protocol messages are build-private; the installed headers only forward-declare them.
    ("cpp:identifier", r"nvidia::omniverse::simulation(?:::.*)?"),
    ("cpp:identifier", r"(?:u?int(?:8|16|32|64)_t|size_t)"),
    ("cpp:identifier", r"DL(?:DataType|Tensor|ManagedTensor|ManagedTensorVersioned)"),
    ("cpp:identifier", r"ovstage_(?:instance|population_desc)_t"),
    ("cpp:identifier", r"ovsensors_[a-z_]+"),
    ("cpp:identifier", r"ovx_string_t"),
    # ovperf-collector C API entry points that isaacsim.common.profiling resolves at runtime.
    ("cpp:identifier", r"ovpc_(?:category|region)_[a-z_]+"),
    ("cpp:identifier", r"ovrtx_(?:result|renderer|render_var_output_handle|timeout)_t"),
    # OVRTX function declarations belong to the external SDK, outside this inventory.
    (
        "cpp:identifier",
        r"ovrtx_(?:create_renderer|destroy_renderer|attach_ovstage|detach_ovstage|update_from_stage|step_with_stage|"
        r"wait_op|fetch_results|map_render_var_output|unmap_render_var_output|destroy_results|get_last_error)",
    ),
    ("cpp:identifier", r"(?:.*::)?details(?:::.*)?"),
    # Unqualified implementation type from robot::schema::details.
    ("cpp:identifier", r"DeprecatedDofAttributeDescriptor"),
    # Metadata aliases nlohmann::json; its factory belongs to that external type.
    ("cpp:identifier", r"manager::Metadata::object"),
    # Array declaration macros are expanded away before Doxygen builds its inventory.
    ("cpp:identifier", r"ISAACSIM_COMMON_ARRAY_(?:SCALARS|DIM[0-4])"),
    ("py:class", r"abc\.ABC"),
    ("py:class", r"argparse\.ArgumentParser"),
    ("py:class", r"collections\.abc\..*"),
    ("py:class", r"(?:concurrent\.futures\.(?:_base\.)?)?Future"),
    ("py:class", r"ctypes\.CDLL"),
    ("py:class", r"http\.HTTPStatus"),
    ("py:class", r"threading\.Event"),
    ("py:class", r"subprocess\.Popen"),
    # HTTP handlers are private server plumbing, not an application-facing type.
    ("py:class", r"isaacsim\.application\.host\.impl\.transport\._Handler"),
    # StageAccess optionally borrows the private simulation owner for application-side edits.
    ("py:class", r"SimulationHost"),
    ("py:class", r"enum\.Enum"),
    ("py:class", r"enum\.StrEnum"),
    ("py:class", r"(?:numpy|np)\.ndarray"),
    ("py:class", r"(?:numpy\.typing|npt)\.ArrayLike"),
    ("py:class", r"os\.PathLike"),
    ("py:class", r"pathlib\.Path"),
    ("py:class", r"PIL\.Image\.Image"),
    ("py:class", r"RuleRegistry"),
    ("py:class", r"isaacsim\.common\.profiling\.impl\._Callable"),
    # Public viewport sources share a private implementation base with no public API target.
    ("py:class", r"isaacsim\.viewports\.adapters\.impl\.sources\._Source"),
    ("py:class", r"isaacsim\.asset\.transformer\.manager\.Singleton\.<locals>\.getinstance"),
    ("py:class", r"isaacsim\.asset\.transformer\.manager\.T"),
    ("py:class", r"pxr\..*"),
    ("py:exc", r"pxr\..*"),
    # Annotations name pxr types through their module, as in ``from pxr import Sdf``.
    ("py:class", r"Sdf\.Path"),
    # Optional ONNX policy executors raise the ONNX checker's own error type.
    ("py:exc", r"onnx\..*"),
    # PyYAML owns its parsing exception type.
    ("py:exc", r"yaml\.YAMLError"),
    # NumPy owns its linear-algebra exception type.
    ("py:exc", r"numpy\.linalg\.LinAlgError"),
    # The standard library's task cancellation exception has no target without intersphinx.
    ("py:exc", r"asyncio\.CancelledError"),
    ("py:class", r"warp\..*"),
    # OVStage population descriptions belong to the external ovstage package.
    ("py:class", r"ovstage\..*"),
    # Motion solver and Warp annotations describe objects owned by dependencies whose
    # API inventories are not part of the standalone Isaac Sim documentation.
    ("py:class", r"_?cumotion\..*"),
    ("py:class", r"pink\..*"),
    ("py:exc", r"pink\.exceptions\.(?:TaskDefinitionError|NotWithinConfigurationLimits|NoSolutionFound|TargetNotSet)"),
    ("py:exc", r"qpsolvers\.exceptions\.SolverNotFound"),
    ("py:class", r"pinocchio\..*"),
    ("py:class", r"wp\..*"),
    ("py:func", r"wp\..*"),
    # Public USD schema wrappers intentionally inherit from a private compatibility
    # base, so autodoc cannot expose a public target for the inheritance link.
    ("py:class", r"isaacsim\.physics_engines\.newton\.impl\.solver_config\.SolverConfig"),
    # Both native and legacy WorldBinding expose a generic parameter without a public API target.
    (
        "py:class",
        r"isaacsim\.robot_motion\.(?:experimental\.)?motion_generation\.impl\.world_binding\.TWorldInterface",
    ),
    (
        "py:obj",
        r"isaacsim\.robot_motion\.(?:experimental\.)?motion_generation\.impl\.world_binding\.TWorldInterface",
    ),
    # Compatibility API pages use :no-index: to avoid indexing re-exported native APIs twice.
    # Annotations naming compatibility-only wrappers therefore have no autodoc target to link to.
    ("py:class", r"isaacsim\.core\.experimental\.(objects|prims)\.impl\..*"),
    ("py:obj", r"isaacsim\.core\.experimental\.(objects|prims)\.impl\..*"),
    (
        "py:class",
        r"isaacsim\.robot_motion\.experimental\.motion_generation\.impl\.obstacle_strategy\.ObstacleStrategy",
    ),
    # Breathe links Doxygen @deprecated text to an internal deprecated-list
    # anchor that it does not emit as a Sphinx target.
    ("std:ref", r"deprecated_1_deprecated[0-9]+"),
]


def substitute_versions(app: Any, docname: str, source: list[str]) -> None:
    """Expand release tokens in authored and generated pages.

    Args:
        app: Sphinx application.
        docname: Current source document.
        source: Mutable source text.
    """
    source[0] = source[0].replace("${isaacsim_version}", version).replace("${isaacsim_libraries_release}", release)


def substitute_include_versions(app: Any, relative_path: Path, parent_docname: str, source: list[str]) -> None:
    """Expand release tokens when Sphinx reads an included source file.

    Args:
        app: Sphinx application.
        relative_path: Included file path relative to the Sphinx source directory.
        parent_docname: Document that includes the file.
        source: Mutable included source text.
    """
    substitute_versions(app, parent_docname, source)


def setup(app: Any) -> dict[str, bool]:
    """Register source substitutions and dropdown links.

    Args:
        app: Sphinx application.

    Returns:
        Parallel-build safety declarations.
    """
    app.connect("source-read", substitute_versions)
    app.connect("include-read", substitute_include_versions)
    app.add_js_file("dropdown-links.js", loading_method="defer")
    return {"parallel_read_safe": True, "parallel_write_safe": True}
