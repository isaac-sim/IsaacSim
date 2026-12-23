# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Static inventory helper for Isaac Sim 6.x to 7.0 migration planning.

Isaac Sim 7.0 replaces Kit applications and extensions with standalone
libraries. Run this script against a project checkout before editing code. It
reports Kit runtime imports, Kit launchers, app and extension metadata, and
Isaac Sim extension modules that were removed or now ship as standalone
library wheels.

Run ``audit_isaac_sim_6_0.py`` first when the project still targets 5.x; this
audit assumes the project already uses Isaac Sim 6.x names.

This script is not a complete migration analyzer. It can miss project wrappers,
generated files, binary USD layers, dynamic imports, and behavior that only
appears at runtime. It reuses the scanner from ``audit_isaac_sim_6_0.py``, so
keep both files together when copying the tool into a project.

By default, findings are reported as migration inventory and the script exits
successfully. Use ``--fail-on required`` or ``--fail-on any`` only when a CI
job intentionally gates on unresolved migration findings.
"""

from __future__ import annotations

import argparse
import ast
import json
import re
import sys
from dataclasses import asdict, replace
from pathlib import Path

_HERE = str(Path(__file__).resolve().parent)
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from audit_isaac_sim_6_0 import TEXT_SUFFIXES, Finding, Rule, iter_files, scan_file  # noqa: E402

GUIDE = "isaacsim_libraries/index#isaacsim-libraries-migration"

# 7.0 also scans launch scripts, container and build files, and C/C++ sources, where Kit launchers
# and Carbonite usage commonly appear.
SCAN_SUFFIXES = TEXT_SUFFIXES | {".sh", ".bat", ".ps1", ".cmake", ".txt", ".c", ".cc", ".cpp", ".h", ".hpp"}
SCAN_NAMES = {"Dockerfile"}

# Prose that merely mentions a removed API is reported for review rather than as a required change.
DOC_SUFFIXES = {".md", ".rst"}

# Isaac Sim 6.x extension namespaces with no standalone 7.0 library yet.
_REMOVED_NAMESPACES = (
    r"ros2|sensors(?!\.physics(?:\.schema\b|\s+import\s+schema\b))|replicator|storage(?=\.(?!(?:native|retrieve)\b))|code_editor|gui|examples|test|zmq|ucx|hsb|streaming|util|app"
    r"|physics\.newton|benchmark\.examples"
    r"|robot\.(?:policy|surface_gripper|poser|wheeled_robots|manipulators|experimental)"
    r"|robot_setup\.(?:wizard|gain_tuner|sysid|assembler|grasp_editor|xrdf_editor|collision_detector|virtual_gantry)"
    r"|robot_motion\.(?:lula|lula_test_widget|examples|(?:pink|cumotion)\.examples)"
    r"|asset\.(?:gen|validation|browser)"
    r"|core\.(?:api|prims|utils|nodes|cloner|rendering_manager|deprecation_manager|version|throttling|includes)"
    r"|core\.experimental\.(?:materials|actuators|primdata)"
)

# Isaac Sim 6.x extension modules whose import path now ships as a standalone library.
_LIBRARY_MODULES = (
    r"asset\.importer\.(?:urdf|mjcf|heightmap|utils)|asset\.exporter\.urdf|asset\.transformer"
    r"|robot_motion\.(?:pink|cumotion|controllers|motion_generation|schema)"
    r"|robot_setup\.virtual_gantry_schema"
    r"|storage\.native"
)

# Removed public names and direct submodules from the 6.3 Kit motion-generation package.
# The standalone namespace also exports Trajectory and WorldInterface; those root names remain advisory.
_KIT_MOTION_GENERATION_EXPORTS = (
    r"ArticulationKinematicsSolver|ArticulationMotionPolicy|ArticulationTrajectory|KinematicsSolver"
    r"|LulaCSpaceTrajectoryGenerator|LulaKinematicsSolver|LulaTaskSpaceTrajectoryGenerator"
    r"|MotionPolicy|MotionPolicyController|PathPlanner|PathPlannerVisualizer|RmpFlow|RmpFlowSmoothed"
    r"|get_supported_robot_path_planner_pairs|get_supported_robot_policy_pairs|get_supported_robots_with_lula_kinematics"
    r"|load_supported_lula_kinematics_solver_config|load_supported_motion_policy_config|load_supported_path_planner_config"
)
_KIT_MOTION_GENERATION_SUBMODULES = (
    r"articulation_kinematics_solver|articulation_motion_policy|articulation_trajectory|interface_config_loader"
    r"|kinematics_interface|lula|motion_policy_controller|motion_policy_interface|path_planner_visualizer"
    r"|path_planning_interface|examples|tests|trajectory|world_interface"
)
_KIT_MOTION_GENERATION_NAMES = rf"(?:{_KIT_MOTION_GENERATION_EXPORTS}|{_KIT_MOTION_GENERATION_SUBMODULES})"

RULES = [
    Rule(
        "Kit motion generation",
        rf"\bisaacsim\.robot_motion\.motion_generation\.{_KIT_MOTION_GENERATION_NAMES}\b"
        r"|\bfrom\s+isaacsim\.robot_motion\.motion_generation\s+import\s+\(?\s*"
        rf"(?:[^#\n]*,\s*)?{_KIT_MOTION_GENERATION_NAMES}\b",
        "This Kit motion-generation export or submodule is unavailable in the standalone package. "
        "Port RmpFlow to isaacsim.robot_motion.cumotion.RmpFlowController. "
        "For other APIs, review standalone cuMotion kinematics, planning, and trajectory support before porting.",
        GUIDE,
        "required",
    ),
    Rule(
        "Experimental motion generation",
        r"\bisaacsim\.robot_motion\.experimental\.motion_generation\b"
        r"|\bfrom\s+isaacsim\.robot_motion\.experimental\s+import\s+\(?\s*"
        r"(?:[^#\n]*,\s*)?motion_generation\b"
        r"|\bimport\s+isaacsim\.robot_motion\.experimental\b(?!\s*\.)",
        "Replace this removed compatibility import with isaacsim.robot_motion.motion_generation. "
        "Pass stage contexts explicitly and reorder quaternion inputs to xyzw.",
        GUIDE,
        "required",
    ),
    Rule(
        "SimulationApp",
        r"\bSimulationApp\b|\bisaacsim\.simulation_app\b",
        "Kit SimulationApp is removed. Orchestrate simulation with isaacsim.context.local, "
        "isaacsim.simulation, and isaacsim.physics.manager, or build an app under source/applications.",
        GUIDE,
        "required",
    ),
    Rule(
        "Kit runtime",
        r"\bomni\.(?:kit|ext|timeline|ui|graph|replicator|syntheticdata|physx)\b",
        "Kit runtime modules are not available to standalone libraries. Replace them with isaacsim.* library "
        "APIs (for example isaacsim.physics_engines.physx for PhysX) or keep the workflow on Isaac Sim 6.x.",
        GUIDE,
        "required",
    ),
    Rule(
        "Kit USD context",
        r"\bomni\.usd\b(?!\.schema)",
        "omni.usd stage contexts are Kit-only. Open stages with pxr or isaacsim.usd.openusd / isaacsim.usd.ovstage.",
        GUIDE,
        "required",
    ),
    Rule(
        "Carbonite",
        r"^\s*(?:import\s+carb\b|from\s+carb\b|#\s*include\s*[<\"]carb/)"
        r"|\bcarb\.(?:log_\w+|settings|events|input|profiler|tokens|eventdispatcher)\b",
        "Carbonite is not part of the public library API. Log through isaacsim.common.logging and pass "
        "configuration explicitly instead of reading carb.settings.",
        GUIDE,
        "required",
    ),
    Rule(
        "Kit app file",
        r"^\s*\[(?:dependencies|settings[^\]]*|package)\]",
        "Kit .kit applications have no 7.0 equivalent. Compose applications from isaacsim.application "
        "and the standalone libraries.",
        GUIDE,
        "required",
        ("*.kit",),
    ),
    Rule(
        "Kit extension manifest",
        r"^\s*\[(?:dependencies|\[python\.module\]|\[native\.plugin\]|\[test\])\]",
        "Kit extension manifests are not loaded in 7.0. Package code as a Python project that depends on "
        "isaacsim-* wheels instead of Kit extension dependencies.",
        GUIDE,
        "required",
        ("extension.toml",),
    ),
    Rule(
        "Kit launcher",
        r"\b(?:python\.sh|python\.bat|isaac-sim\.sh|isaac-sim\.bat|isaac-sim\.selector\.sh|ISAAC_SIM_DIR|EXP_PATH)\b",
        "Replace Kit launchers with a Python environment that installs the isaacsim-* wheels, the isaacsim-cli "
        "workspace, or the developer-environment from ./build.sh libraries.",
        GUIDE,
    ),
    Rule(
        "Kit UI extension",
        r"\bisaacsim\.[a-z_.]+\.ui\b",
        "Kit UI extensions were removed. Use isaacsim.viewports.* for debug and authoring views.",
        GUIDE,
        "required",
    ),
    Rule(
        "Removed extension",
        rf"\bisaacsim\.(?:{_REMOVED_NAMESPACES})\b(?!\.ui\b)",
        "This Isaac Sim 6.x extension has no standalone 7.0 library yet. Keep the workflow on 6.x or track "
        "its replacement before migrating.",
        GUIDE,
        "required",
    ),
    Rule(
        "Simulation manager",
        r"\bisaacsim\.core\.simulation_manager\b|\bSimulationManager\b",
        "isaacsim.core.simulation_manager was removed. Use isaacsim.physics.manager for physics lifecycle and "
        "isaacsim.context.local for stage-backed simulation.",
        GUIDE,
        "required",
    ),
    Rule(
        "Benchmark services",
        r"\bisaacsim\.benchmark\.services\b",
        "Benchmarking moved to isaacsim.performance.benchmarking (ovperf-collector). Port recorders and KPI names.",
        GUIDE,
        "required",
    ),
    Rule(
        "Library module",
        rf"\bisaacsim\.(?:{_LIBRARY_MODULES})\b(?!\.(?:ui|examples)\b)",
        "This import path now ships as a standalone isaacsim-* wheel. Install the wheel instead of enabling the "
        "extension and verify API differences in the module docs and tests.",
        GUIDE,
    ),
    Rule(
        "Removed sensor schema",
        r"\bomni\.isaac\.(?:IsaacSensorSchema|RangeSensorSchema)\b"
        r"|\bfrom\s+omni\.isaac\s+import\s+[^\n#]*\b(?:IsaacSensorSchema|RangeSensorSchema)\b"
        r"|\bsensor_tokens\.hpp\b"
        r"|\bIsaac(?:BaseSensor|RtxLidarSensorAPI|RtxRadarSensorAPI|LightBeamSensor)\b"
        r'|\b(?:def|over|class)\s+(?:RangeSensor|Lidar|Generic)\s+"',
        "Legacy sensor schema imports and tokens are removed. Register physics schemas with "
        "isaacsim.sensors.physics.schema; C++ tokens are in isaacsim/sensors/physics/schema/Tokens.hpp. "
        "Use RTX sensor schemas for rendered sensors. IsaacRaycastSensor prims can still be authored, but no "
        "physics sensor model serves them yet, so a raycast sensor produces no output. "
        "IsaacContactSensor, IsaacImuSensor, and IsaacRaycastSensor USD type names remain supported.",
        GUIDE,
        "required",
    ),
    Rule(
        "Removed sensor period",
        r"\bsensorPeriod\b|\b(?:Get|Create)SensorPeriodAttr\b",
        "Physics sensor schemas no longer define sensorPeriod. Assets that author it still load, but nothing reads it: "
        "set the sampling frequency with omni:sensor:frameRate, for example the frame_rate of the define() methods or "
        "set_frame_rates() in isaacsim.client.prims.sensors.physics, then remove sensorPeriod.",
        GUIDE,
    ),
    Rule(
        "Removed sensor enabled",
        r"^\s*(?:custom\s+)?(?:uniform\s+)?bool\s+enabled(?:\.(?:timeSamples|connect))?\s*=",
        "Physics sensor schemas no longer define enabled. Assets that author it on IsaacContactSensor, IsaacImuSensor, "
        "IsaacJointStateSensor or IsaacRaycastSensor prims still load, but nothing reads it: a sensor participant "
        "serves a sensor while isaac:sensor:enabled of its RenderProduct is true; set it with "
        "get_render_products().set_publication(enabled=...) in isaacsim.client.prims, then remove enabled. Ignore "
        "this on other prims.",
        GUIDE,
        "review",
        ("*.usd", "*.usda"),
    ),
    Rule(
        "Sensor provider token",
        r'^\s*def\s+RenderProduct\s+"',
        "A sensor participant serves a RenderProduct only when its isaac:sensor:provider token names one of the "
        "participant's providers; it no longer picks a provider by the applied schema of the product's camera. Author "
        "the token with the provider= of the sensor define() methods or get_render_products().set_publication("
        "provider=...) in isaacsim.client.prims. Ignore this for products that author it, or that no sensor "
        "participant serves.",
        GUIDE,
        "review",
        ("*.usd", "*.usda"),
    ),
    Rule(
        "Robot schema",
        r"\bisaacsim\.robot\.schema\b(?!\.ui\b)|\busd\.schema\.isaac\b",
        "The robot schema ships as the isaacsim-robot-schema wheel with the usd.schema.isaac import.",
        GUIDE,
    ),
    Rule(
        "Compatibility import",
        r"\bisaacsim\.core\.experimental\.(?:objects|prims|utils)\b",
        "Provided only by the isaacsim-deprecated compatibility distribution while APIs migrate. "
        "Prefer isaacsim.client / isaacsim.usd APIs for new code.",
        GUIDE,
    ),
]


def _scan_python_imports(root: Path, path: Path, rules: list[tuple[Rule, re.Pattern[str]]]) -> list[Finding]:
    """Resolve complete absolute robot-motion imports without treating aliases as API names."""
    try:
        tree = ast.parse(path.read_text(encoding="utf-8", errors="ignore"))
    except (OSError, SyntaxError, ValueError):
        # Keep the existing text scan for incomplete files and unsupported Python syntax.
        return []

    findings: list[Finding] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names = [alias.name for alias in node.names]
        elif isinstance(node, ast.ImportFrom) and not node.level:
            names = [f"{node.module}.{alias.name}" for alias in node.names]
        else:
            continue
        for name in names:
            if not name.startswith("isaacsim.robot_motion."):
                continue
            for rule, regex in rules:
                match = regex.search("import " + name)
                if match:
                    findings.append(
                        Finding(
                            file=path.relative_to(root).as_posix(),
                            line=node.lineno,
                            category=rule.category,
                            severity=rule.severity,
                            match=match.group(0),
                            message=rule.message,
                            guide=rule.guide,
                        )
                    )
    return findings


def scan(root: Path) -> list[Finding]:
    """Scan every text, script, build, and C/C++ file under root with the 7.0 rules."""
    compiled = [(rule, re.compile(rule.pattern)) for rule in RULES]
    import_rules = [
        (rule, regex)
        for rule, regex in compiled
        if rule.category
        in {"Kit motion generation", "Experimental motion generation", "Removed extension", "Library module"}
    ]
    findings: list[Finding] = []
    for path in iter_files(root, SCAN_SUFFIXES, SCAN_NAMES):
        file_findings = scan_file(root, path, compiled)
        if path.suffix == ".py":
            existing = {(finding.line, finding.category) for finding in file_findings}
            for finding in _scan_python_imports(root, path, import_rules):
                key = (finding.line, finding.category)
                if key not in existing:
                    file_findings.append(finding)
                    existing.add(key)
        if path.suffix in DOC_SUFFIXES:
            file_findings = [
                replace(finding, severity="review") if finding.severity == "required" else finding
                for finding in file_findings
            ]
        findings.extend(file_findings)
    return findings


def print_text(findings: list[Finding], max_results: int) -> None:
    shown = findings if max_results == 0 else findings[:max_results]
    if not findings:
        print("No Isaac Sim 7.0 migration patterns were found.")
        return

    for finding in shown:
        print(f"{finding.severity.upper()}: {finding.file}:{finding.line}: {finding.category}")
        print(f"  match: {finding.match}")
        print(f"  action: {finding.message}")
        print(f"  guide: {finding.guide}")

    hidden = len(findings) - len(shown)
    if hidden > 0:
        print(f"\n{hidden} additional findings hidden. Re-run with --max-results 0 to show all findings.")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="Project root to scan.")
    parser.add_argument("--json", action="store_true", help="Emit JSON instead of text.")
    parser.add_argument("--max-results", type=int, default=200, help="Maximum findings to print; use 0 for all.")
    parser.add_argument(
        "--fail-on",
        choices=("none", "required", "any"),
        default="none",
        help=(
            "Exit nonzero for matching findings. The default, 'none', treats "
            "the report as migration inventory rather than a CI gate."
        ),
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    root = args.root.expanduser().resolve()
    if not root.exists():
        raise SystemExit(f"Path does not exist: {root}")
    if not root.is_dir():
        raise SystemExit(f"Path is not a directory: {root}")

    findings = scan(root)
    findings.sort(key=lambda item: (item.severity != "required", item.file, item.line, item.category))
    if args.json:
        print(json.dumps([asdict(finding) for finding in findings], indent=2))
    else:
        print_text(findings, args.max_results)
    if args.fail_on == "any" and findings:
        return 1
    if args.fail_on == "required" and any(finding.severity == "required" for finding in findings):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
