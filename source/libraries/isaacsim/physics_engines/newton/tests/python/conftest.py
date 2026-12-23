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

"""Initialize the shared physics test runtime for Newton tests."""

from __future__ import annotations

import os
import re
from collections.abc import Iterator
from dataclasses import replace

import pytest
from isaacsim.physics_engines.newton.impl.newton_config import NewtonConfig
from isaacsim.physics_engines.newton.impl.solver_config import (
    FeatherstoneSolverConfig,
    MuJoCoSolverConfig,
    SolverConfig,
    XPBDSolverConfig,
)

_SOLVER_CONFIGS: dict[str, SolverConfig] = {
    "xpbd": XPBDSolverConfig(),
    "mujoco-warp": MuJoCoSolverConfig(),
    "mujoco-cpu": MuJoCoSolverConfig(use_mujoco_cpu=True),
    "featherstone": FeatherstoneSolverConfig(),
}
_NEWTON_SOLVER_ENV = "ISAACSIM_NEWTON_SOLVER"
_NEWTON_SOLVER_EXCLUDE = "exclude"
_NEWTON_SOLVER_IDS = frozenset(_SOLVER_CONFIGS)


def keep_newton_solver_item(uses_solver: bool, solver_id: str | None, selected: str | None) -> bool:
    """Decide whether one collected item belongs in this Newton solver selection.

    Args:
        uses_solver: Whether the item requests the ``newton_solver`` fixture.
        solver_id: Pytest id of that item's solver parameter.
        selected: ``ISAACSIM_NEWTON_SOLVER`` value, or None when the variable is unset.

    Returns:
        True when the item should run.
    """
    if selected is None:
        return True
    if selected == _NEWTON_SOLVER_EXCLUDE:
        return not uses_solver
    return uses_solver and solver_id == selected


def read_newton_solver_selection() -> str | None:
    """Read ``ISAACSIM_NEWTON_SOLVER`` and reject an unknown value.

    Returns:
        The selection, or None when the variable is unset or empty.

    Raises:
        pytest.UsageError: The variable is set to a value other than ``exclude`` or a solver id.
    """
    selected = os.environ.get(_NEWTON_SOLVER_ENV)
    if selected is None or selected == "":
        return None
    if selected == _NEWTON_SOLVER_EXCLUDE or selected in _NEWTON_SOLVER_IDS:
        return selected
    allowed = ", ".join((_NEWTON_SOLVER_EXCLUDE, *sorted(_NEWTON_SOLVER_IDS)))
    raise pytest.UsageError(f"{_NEWTON_SOLVER_ENV} must be unset, or one of: {allowed}. Got {selected!r}.")


def read_newton_device_selection() -> str:
    """Read and validate the requested CPU or GPU test partition.

    Returns:
        The requested device partition, defaulting to all tests.
    """
    selected = os.environ.get("ISAACSIM_NEWTON_TEST_DEVICE") or "all"
    if selected not in {"all", "cpu", "gpu"}:
        raise pytest.UsageError(f"Unknown Newton test device: {selected}")
    return selected


def original_test_name(item: pytest.Item) -> str:
    """Return a test's function name without its parameter IDs.

    Args:
        item: Collected test.

    Returns:
        The original function name.
    """
    return getattr(item, "originalname", None) or item.name.partition("[")[0]


def is_gpu_test_name(name: str) -> bool:
    """Tell whether a test name carries a GPU simulation-device suffix.

    Args:
        name: Original test function name, without parameter IDs.

    Returns:
        True for the GPU simulation variants.
    """
    return name.endswith(("_newton_gg", "_newton_gc"))


def keep_newton_device_item(name: str, selected: str) -> bool:
    """Match exact simulation-device suffixes independently of pytest keyword filters.

    Args:
        name: Original test function name, without parameter IDs.
        selected: Validated device partition.

    Returns:
        Whether this test belongs to the requested partition.
    """
    gpu = is_gpu_test_name(name)
    return selected == "all" or (gpu if selected == "gpu" else not gpu)


def pytest_configure(config: object) -> None:
    """Register the per-solver skip marker and reject an unknown solver selection."""
    global _XDIST_WORKER
    _XDIST_WORKER = hasattr(config, "workerinput")
    read_newton_solver_selection()
    read_newton_device_selection()
    if add_marker := getattr(config, "addinivalue_line", None):
        add_marker(
            "markers",
            "skip_newton_solver(solver_id, reason, until_newton): Skip one Newton solver configuration in the "
            "scenario matrix. until_newton disables the skip once that Newton release is installed.",
        )
        add_marker("markers", "xdist_group(name): Run tests with the same name on one pytest-xdist worker.")


@pytest.fixture(scope="session", autouse=True)
def _register_isaac_schemas_first() -> None:
    """Register Isaac Sim's OVStage schemas before any test populates a stage.

    OVStage accepts schemas only until its first population. Some tests populate a raw OVStage stage, which does not
    register them, so a later engine registration in the same process would fail. The first population registration
    registers them; this one is removed at once so no test sees it.
    """
    from isaacsim.physics_engines.runtime import setup

    setup()
    import ovnewton
    from isaacsim.usd.ovstage import register_population, unregister_population

    name = "isaacsim-newton-tests-schema-registration"
    register_population(name, ovnewton.population_desc())
    unregister_population(name)


_XDIST_GROUP_SUFFIX = re.compile(r"@get-set-contract-[\w.-]+$")


def pytest_itemcollected(item: pytest.Item) -> None:
    """Keep the batched get/set contract tests of one device and solver on a single pytest-xdist worker.

    The contract tests run each batch of scenarios once per process and cache the outcomes, so spreading a batch's
    tests over several workers makes every one of them run the whole batch.

    Args:
        item: Test that was just collected.
    """
    if item.path.name != "test_get_set_contract.py":
        return
    device = "gpu" if is_gpu_test_name(original_test_name(item)) else "cpu"
    param = getattr(getattr(item, "callspec", None), "params", {}).get("newton_solver")
    solver = param[0] if isinstance(param, tuple) and isinstance(param[0], str) else "any"
    # Add the marker here and not in pytest_collection_modifyitems: pytest-xdist reads it in an earlier hook of that name.
    item.add_marker(pytest.mark.xdist_group(f"get-set-contract-{device}-{solver}"))


_XDIST_WORKER = False


@pytest.hookimpl(tryfirst=True)
def pytest_runtest_logreport(report: pytest.TestReport) -> None:
    """Report grouped tests under their plain node IDs.

    Args:
        report: Report of one test phase.
    """
    # pytest-xdist appends ``@<group>`` to a grouped test's node ID so it can schedule the group. Strip it so the
    # JUnit and console names match an ungrouped or serial run. A worker must keep the ID, because pytest-xdist checks
    # its reports against the collected tests; the controller, which writes the reports, may change it.
    if not _XDIST_WORKER:
        report.nodeid = _XDIST_GROUP_SUFFIX.sub("", report.nodeid)


def pytest_collection_modifyitems(config: pytest.Config, items: list[pytest.Item]) -> None:
    """Drop newton items that ``ISAACSIM_NEWTON_SOLVER`` does not select.

    Args:
        config: Active pytest configuration.
        items: Collected tests for this directory.
    """
    selected = read_newton_solver_selection()
    device = read_newton_device_selection()
    if selected is None and device == "all":
        return
    kept: list[pytest.Item] = []
    deselected: list[pytest.Item] = []
    for item in items:
        uses_solver = "newton_solver" in item.fixturenames
        solver_id = None
        if uses_solver and (callspec := getattr(item, "callspec", None)) is not None:
            param = callspec.params.get("newton_solver")
            if isinstance(param, tuple) and isinstance(param[0], str) and isinstance(param[1], SolverConfig):
                solver_id = param[0]
        name = original_test_name(item)
        if keep_newton_solver_item(uses_solver, solver_id, selected) and keep_newton_device_item(name, device):
            kept.append(item)
        else:
            deselected.append(item)
    items[:] = kept
    if deselected:
        config.hook.pytest_deselected(items=deselected)
    if not kept:
        pytest.exit(
            f"{_NEWTON_SOLVER_ENV}={selected!r}, device={device!r} selected no newton tests",
            returncode=pytest.ExitCode.NO_TESTS_COLLECTED,
        )


def _skip_marked_solver(node: pytest.Item, solver_id: str) -> None:
    """Skip this item when a marker excludes the active solver.

    A marker may set ``until_newton`` to a version string. That marker will be disabled if the specific Newton release
    or newer is installed.

    Args:
        node: Collected test item.
        solver_id: Pytest id of the solver parameter.

    Raises:
        InvalidVersion: If the installed Newton version or ``until_newton`` is not a valid version string.
    """
    installed_newton = None

    for mark in node.iter_markers("skip_newton_solver"):
        if mark.args[0] == solver_id:
            until_newton = mark.kwargs.get("until_newton")
            if until_newton is not None:
                from packaging.version import Version

                if installed_newton is None:
                    import newton

                    installed_newton = Version(str(newton.__version__))

                if installed_newton >= Version(str(until_newton)):
                    continue

            pytest.skip(str(mark.kwargs["reason"]))


@pytest.fixture(params=tuple(_SOLVER_CONFIGS.items()), ids=tuple(_SOLVER_CONFIGS))
def newton_solver(request: pytest.FixtureRequest, monkeypatch: pytest.MonkeyPatch) -> Iterator[SolverConfig]:
    """Run the test once for each named Newton solver configuration.

    The active configuration replaces ``NewtonConfig.solver`` inside ``register``, after a
    scenario ``configure_newton`` hook has set output flags.

    Yields:
        Fresh solver configuration for this test item.
    """
    import _legacy_runner
    import isaacsim.physics_engines.newton.impl as newton_impl

    solver_id, solver_prototype = request.param
    solver = replace(solver_prototype)
    scope_token = _legacy_runner.scenario_batch_scope.set(solver_id)
    original_register = newton_impl.register

    def register(config: NewtonConfig | None = None, simulation_name: str | None = None) -> object:
        """Assign the matrix solver, then register the Newton backend.

        Args:
            config: Backend configuration supplied by the scenario runner.
            simulation_name: Optional registration name forwarded to Newton.

        Returns:
            Simulation identifier returned by the original registrar.
        """
        if config is not None:
            config.solver = solver
        return original_register(config, simulation_name)

    monkeypatch.setattr(newton_impl, "register", register)
    try:
        _skip_marked_solver(request.node, solver_id)
        yield solver
    finally:
        _legacy_runner.scenario_batch_scope.reset(scope_token)
