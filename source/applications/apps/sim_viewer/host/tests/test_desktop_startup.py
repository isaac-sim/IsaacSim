# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Keep desktop startup independent of rendering and preserve the child host options."""

from __future__ import annotations

import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path
from unittest.mock import patch

import pytest
from sim_viewer.cli import content_writes_enabled, parse_arguments
from sim_viewer.desktop import launch_desktop

HOST = Path(__file__).resolve().parents[1] / "host.py"


@pytest.mark.parametrize("options", [[], ["--read-only-content"], ["--content-writes"]])
def test_desktop_preserves_host_options_and_content_permissions(options: list[str]) -> None:
    """Verify desktop preserves host options and content permissions.

    Args:
        options: Test input for options.
    """
    argv = ["--serve", "--scene", "/scene with spaces.usda", "--port", "8239", *options]
    with (
        patch("isaacsim.application.client.launch_desktop", return_value=0) as execute,
        patch.dict(os.environ, {"SIM_VIEWER_ATTACH_URL": "http://old", "SIM_VIEWER_ATTACH_TOKEN": "old"}),
    ):
        assert launch_desktop(parse_arguments(argv), argv) == 0
    environment = execute.call_args.kwargs["environment"]
    assert execute.call_args.args[0].name == "main.cjs"
    assert environment["SIM_VIEWER_ATTACH_URL"] is None and environment["SIM_VIEWER_ATTACH_TOKEN"] is None
    launch = json.loads(environment["SIM_VIEWER_HOST_LAUNCH"])
    assert launch["command"] == sys.executable
    assert launch["launcher"] == [str(HOST)]
    assert launch["extraArgs"][: len(argv)] == argv
    child = parse_arguments(launch["extraArgs"])
    assert child.ui_backend == "web" and child.port == 8239
    assert child.scene == "/scene with spaces.usda"
    assert content_writes_enabled(child) == content_writes_enabled(parse_arguments(argv))


def test_ephemeral_port_and_bind_address_reach_electron() -> None:
    """Verify ephemeral port and bind address reach electron."""
    argv = ["--serve", "--port", "0", "--host", "127.0.0.2"]
    with (
        patch("sim_viewer.desktop.socket.socket") as socket_factory,
        patch("isaacsim.application.client.launch_desktop", return_value=0) as execute,
    ):
        socket_factory.return_value.__enter__.return_value.getsockname.return_value = ("127.0.0.2", 12345)
        launch_desktop(parse_arguments(argv), argv)
    environment = execute.call_args.kwargs["environment"]
    assert environment["SIM_VIEWER_PORT"] == "12345" and environment["SIM_VIEWER_HOST"] == "127.0.0.2"
    child = parse_arguments(json.loads(environment["SIM_VIEWER_HOST_LAUNCH"])["extraArgs"])
    assert child.port == 12345 and child.host == "127.0.0.2"


def test_missing_electron_fails_without_starting_a_host(capsys: pytest.CaptureFixture[str]) -> None:
    """Verify missing electron fails without starting a host.

    Args:
        capsys: Test input for capsys.
    """
    with patch(
        "isaacsim.application.client.launch_desktop",
        side_effect=RuntimeError("The required isaacsim-application-runtime package is missing."),
    ):
        assert launch_desktop(parse_arguments(["--serve"]), ["--serve"]) == 2
    assert "isaacsim-application-runtime package is missing" in capsys.readouterr().err


def test_native_entry_point_never_imports_runtime() -> None:
    # Run in a fresh interpreter so other tests cannot hide an accidental native import.
    """Verify native entry point never imports runtime."""
    code = """
import importlib.util
import sys
from unittest.mock import patch
spec = importlib.util.spec_from_file_location("viewer_entry", sys.argv[1])
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)
# The client launcher and the host's launch options; nothing that serves, simulates or renders.
allowed = {"isaacsim", "isaacsim.application", "isaacsim.application.client", "isaacsim.application.host",
           "isaacsim.application.host.impl", "isaacsim.application.host.impl.host_launch"}
assert not any(
    (name.startswith("isaacsim") and name not in allowed and not name.startswith("isaacsim.application.client."))
    or name.startswith(("ovrtx", "ovstage")) for name in sys.modules
)
with patch.object(entry, "launch_desktop", return_value=17) as launch:
    with patch.object(entry.importlib, "import_module", side_effect=AssertionError("Runtime loaded before UI")):
        assert entry.main(["--serve"]) == 17
    launch.assert_called_once()
"""
    subprocess.run([sys.executable, "-c", code, str(HOST)], check=True, cwd=HOST.parent)


@pytest.mark.parametrize("argv", [["--serve", "--ui-backend", "web"], ["--self-test"]])
def test_web_and_self_test_keep_runtime_entry(argv: list[str]) -> None:
    """Verify web and self test keep runtime entry.

    Args:
        argv: Test input for argv.
    """
    spec = importlib.util.spec_from_file_location("viewer_entry", HOST)
    entry = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(entry)
    with patch.object(entry, "launch_desktop") as launch, patch.object(entry.importlib, "import_module") as runtime:
        entry.main(argv)
    launch.assert_not_called()
    runtime.assert_called_once_with("sim_viewer.runtime_entry")
    module = runtime.return_value
    if "--self-test" in argv:
        module.run_self_test.assert_called_once()
    else:
        module.serve.assert_called_once()
