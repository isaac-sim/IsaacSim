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

"""Verify the cooked-collider cache directory that the PhysX backend gives the OvPhysX runtime it starts.

OvPhysX reads the directory when the first instance of a runtime starts, so each case runs in its own child process
with a controlled environment.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

# Bounds each child; a normal run takes a few seconds.
_CHILD_TIMEOUT_S = 120

# Defines report(label), which prints the directory OvPhysX uses. The runtime setup loads OVStage before ovphysx, as
# the backend import does.
_PRELUDE = """
    import json
    import os

    from isaacsim.physics_engines.runtime import setup

    setup()
    import ovphysx
    from ovphysx.types import GlobalConfigKey


    def report(label):
        directory = ovphysx.get_global_config(GlobalConfigKey.COOKED_COLLIDER_CACHE_DIRECTORY)
        print(json.dumps({"label": label, "directory": directory}), flush=True)
    """

# Sets an application directory before the backend starts OvPhysX.
_APPLICATION_DIRECTORY = """
    ovphysx.set_global_config(GlobalConfigKey.COOKED_COLLIDER_CACHE_DIRECTORY, os.environ["APPLICATION_DIRECTORY"])
    """

_START = """
    import isaacsim.physics_engines.physx as physx

    report("start")
    """

# Restarts the backend after the variable changes, and after the application sets a directory.
_RESTARTS = """
    second = os.environ["SECOND_DIRECTORY"]
    for label, selection in (("second", second), ("none", ""), ("again", second)):
        physx.shutdown()
        os.environ["ISAACSIM_PHYSX_CACHE_DIR"] = selection
        if not physx.activate():
            raise RuntimeError("Reactivation failed.")
        report(label)
    physx.shutdown()
    ovphysx.set_global_config(GlobalConfigKey.COOKED_COLLIDER_CACHE_DIRECTORY, os.environ["APPLICATION_DIRECTORY"])
    os.environ["ISAACSIM_PHYSX_CACHE_DIR"] = os.environ["SECOND_DIRECTORY"]
    if not physx.activate():
        raise RuntimeError("Reactivation failed.")
    report("application")
    """


def _cache_directories(tmp_path: Path, environment: dict[str, str], *snippets: str) -> dict[str, Path]:
    """Run a child process that starts the PhysX backend and return the directories OvPhysX reports.

    Args:
        tmp_path: Per-test directory, used as the child's ``TMPDIR``; its ``xdg`` folder is the child's
            ``XDG_CACHE_HOME``, so the default directory never lands in the user's cache.
        environment: Variables to set in the child, over the current environment without ISAACSIM_PHYSX_CACHE_DIR.
        *snippets: Code that runs after the prelude.

    Returns:
        The reported directory by label.

    """
    child_temp = tmp_path / "tmp"
    child_temp.mkdir(exist_ok=True)
    child_environment = {name: value for name, value in os.environ.items() if name != "ISAACSIM_PHYSX_CACHE_DIR"}
    child_environment.update({"XDG_CACHE_HOME": str(tmp_path / "xdg")}, TMPDIR=str(child_temp))
    child_environment.update(environment)
    script = "".join(textwrap.dedent(snippet) for snippet in (_PRELUDE, *snippets))
    result = subprocess.run(
        [sys.executable, "-c", script],
        check=False,
        capture_output=True,
        text=True,
        env=child_environment,
        timeout=_CHILD_TIMEOUT_S,
    )
    output = f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    assert result.returncode == 0, f"Child exited with {result.returncode}.\n{output}"
    reports = [json.loads(line) for line in result.stdout.splitlines() if line.startswith('{"label"')]
    assert all(report["directory"] for report in reports), f"OvPhysX reported no directory.\n{output}"
    return {report["label"]: Path(report["directory"]) for report in reports}


def _is_private(directory: Path, tmp_path: Path) -> bool:
    """Return whether a directory is the private one OvPhysX creates in the child's ``TMPDIR``.

    Args:
        directory: Reported directory.
        tmp_path: Per-test directory whose ``tmp`` folder is the child's ``TMPDIR``.

    Returns:
        Whether the directory is OvPhysX's private cache.

    """
    return directory.parent == tmp_path / "tmp" and directory.name.startswith("ovphysx-cache-")


def test_selected_directory(tmp_path: Path) -> None:
    """Use the directory that ISAACSIM_PHYSX_CACHE_DIR selects.

    Args:
        tmp_path: Per-test directory.

    """
    selected = tmp_path / "selected"
    directories = _cache_directories(tmp_path, {"ISAACSIM_PHYSX_CACHE_DIR": str(selected)}, _START)
    assert directories["start"] == selected


def test_default_directory(tmp_path: Path) -> None:
    """Use ovphysx under the user cache directory when ISAACSIM_PHYSX_CACHE_DIR is unset.

    Args:
        tmp_path: Per-test directory.

    """
    directories = _cache_directories(tmp_path, {}, _START)
    assert directories["start"] == tmp_path / "xdg" / "ovphysx"


def test_application_directory_is_kept(tmp_path: Path) -> None:
    """Keep a directory the application set before the backend started OvPhysX.

    Args:
        tmp_path: Per-test directory.

    """
    application = tmp_path / "application"
    environment = {"ISAACSIM_PHYSX_CACHE_DIR": str(tmp_path / "selected"), "APPLICATION_DIRECTORY": str(application)}
    directories = _cache_directories(tmp_path, environment, _APPLICATION_DIRECTORY, _START)
    assert directories["start"] == application


@pytest.mark.skipif(sys.platform != "linux", reason="OvPhysX keeps its private cache in TMPDIR only on Linux.")
@pytest.mark.parametrize("selection", ["", "relative/physx"])
def test_no_selection_keeps_private_cache(tmp_path: Path, selection: str) -> None:
    """Leave OvPhysX on its private cache when ISAACSIM_PHYSX_CACHE_DIR selects no directory.

    Args:
        tmp_path: Per-test directory.
        selection: Value of ISAACSIM_PHYSX_CACHE_DIR.

    """
    directories = _cache_directories(tmp_path, {"ISAACSIM_PHYSX_CACHE_DIR": selection}, _START)
    assert _is_private(directories["start"], tmp_path)


@pytest.mark.skipif(sys.platform != "linux", reason="OvPhysX keeps its private cache in TMPDIR only on Linux.")
def test_restart_reads_the_variable_again(tmp_path: Path) -> None:
    """Follow ISAACSIM_PHYSX_CACHE_DIR at each start, unless the application set a directory since the last one.

    Args:
        tmp_path: Per-test directory.

    """
    environment = {
        "ISAACSIM_PHYSX_CACHE_DIR": str(tmp_path / "first"),
        "SECOND_DIRECTORY": str(tmp_path / "second"),
        "APPLICATION_DIRECTORY": str(tmp_path / "application"),
    }
    directories = _cache_directories(tmp_path, environment, _START, _RESTARTS)
    assert directories["start"] == tmp_path / "first"
    assert directories["second"] == tmp_path / "second"
    assert _is_private(directories["none"], tmp_path)
    assert directories["again"] == tmp_path / "second"
    assert directories["application"] == tmp_path / "application"


@pytest.mark.skipif(sys.platform != "linux", reason="OvPhysX can move the active datastore on restart on Linux.")
def test_application_directory_survives_restart_without_an_override(tmp_path: Path) -> None:
    """Keep the application's initial directory across a restart with no environment selection.

    Args:
        tmp_path: Per-test directory.

    """
    application = tmp_path / "application"
    restart = """
        physx.shutdown()
        if not physx.activate():
            raise RuntimeError("Reactivation failed.")
        report("second")
        """
    directories = _cache_directories(
        tmp_path, {"APPLICATION_DIRECTORY": str(application)}, _APPLICATION_DIRECTORY, _START, restart
    )
    assert directories == {"start": application, "second": application}


@pytest.mark.skipif(sys.platform != "linux", reason="OvPhysX can move the active datastore on restart on Linux.")
def test_restart_after_an_unusable_selection(tmp_path: Path) -> None:
    """Use the new selection after OvPhysX replaced a previous one with its private directory.

    Args:
        tmp_path: Per-test directory.

    """
    unusable = tmp_path / "file"
    unusable.touch()
    environment = {
        "ISAACSIM_PHYSX_CACHE_DIR": str(unusable),
        "SECOND_DIRECTORY": str(tmp_path / "second"),
        "APPLICATION_DIRECTORY": str(tmp_path / "application"),
    }
    directories = _cache_directories(tmp_path, environment, _START, _RESTARTS)
    assert _is_private(directories["start"], tmp_path)
    assert directories["second"] == tmp_path / "second"
