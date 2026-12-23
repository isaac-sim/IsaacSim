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

"""Exercise the tutorial contract and launcher without building native libraries."""

import argparse
import contextlib
import json
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import pytest

from source.libraries.testing.examples import run_tutorials as runner
from tools.isaacsim_libraries.docs import page_code, validate_rendered_docs

_DRIVE = "mobile-robot-drive"
_IMU = """[isaacsim.examples.physics_sensors.imu_sensor] Free fall at t = 0.433 s:
[isaacsim.examples.physics_sensors.imu_sensor]   sensor angular velocity      [ 0.000,  0.000,  2.936] rad/s
[isaacsim.examples.physics_sensors.imu_sensor]   sensor specific force        [ 0.000,  0.000,  0.000] m/s^2
[isaacsim.examples.physics_sensors.imu_sensor] At rest at t = 3.017 s:
[isaacsim.examples.physics_sensors.imu_sensor]   sensor angular velocity      [ 0.000,  0.000,  0.000] rad/s
[isaacsim.examples.physics_sensors.imu_sensor]   sensor specific force        [-0.000,  0.000,  9.810] m/s^2"""


def test_registered_commands():
    for tutorial, ids in runner._TUTORIALS.items():
        for route, actions in (("source", ("build", "run")), ("installed", ("run",))):
            steps = runner._steps(runner._ROOT, tutorial, route)
            assert [(step.example, step.action) for step in steps] == [
                (key, action) for key in ids for action in actions
            ]


def test_source_drive_commands(tmp_path, monkeypatch):
    commands = []
    turns = iter(("0.272", "-0.273"))

    def run(command, workspace, timeout):
        commands.append(command)
        if command[1] == "build":
            return ""
        return f"Tutorial runtime: {tmp_path}/local.py\nRobot displacement along Y: {next(turns)} m."

    monkeypatch.setattr(runner, "_lock_runtime", lambda resources, timeout: None)
    monkeypatch.setattr(runner, "_checkout", lambda root: tmp_path)
    monkeypatch.setattr(runner, "_run", run)
    args = argparse.Namespace(cli=None, timeout=30)
    with contextlib.ExitStack() as resources:
        runner._workflow(_DRIVE, args, runner._JUnitReport(None, "tutorials"), tmp_path, resources)

    launcher = str(runner._ROOT / "isaacsim-cli.sh")
    options = ["--source-root", str(tmp_path / "checkout"), "--build-root", str(tmp_path / "workspace/build")]
    build = [launcher, "build", *options, runner._DRIVE]
    drive = [launcher, "run", *options, runner._DRIVE, "--", "--headless"]
    assert commands == [build, drive, build, drive]


@pytest.fixture
def guide(tmp_path):
    registry = tmp_path / page_code.REGISTRY
    registry.parent.mkdir(parents=True)
    registry.write_bytes((runner._ROOT / page_code.REGISTRY).read_bytes())
    page = tmp_path / f"docs/isaacsim_libraries/tutorials/{_DRIVE}.rst"
    page.parent.mkdir(parents=True)
    page.write_text(
        """.. code-block:: bash
   :name: tutorial-motion-generation-differential-drive-source

   ./isaacsim-cli.sh build motion_generation.differential_drive
   ./isaacsim-cli.sh run motion_generation.differential_drive
""",
        encoding="utf-8",
    )
    return page


def test_shifted_guide(tmp_path, guide):
    before = runner._steps(tmp_path, _DRIVE, "source")
    guide.write_text("Prose.\n\n" + guide.read_text(encoding="utf-8"), encoding="utf-8")
    after = runner._steps(tmp_path, _DRIVE, "source")
    assert after[1].origin.endswith(":7")
    assert after[1][1:] == before[1][1:]
    assert page_code.parse_page(guide)[0]._fields == ("page", "line", "kind", "language", "text", "error", "text_line")


@pytest.mark.parametrize(
    ("before", "after"),
    [
        (":name:", ":caption:"),
        (":name:", ":dedent: 5\n   :name:"),
        ("   ./isaacsim-cli.sh", "  \u00a0./isaacsim-cli.sh"),
        (":name:", ":name: other\n   :name:"),
        ("bash", "console"),
        ("build", "run"),
        ("./isaacsim-cli.sh", "/bin/bash"),
        ("motion_generation.differential_drive", "../../other.py"),
        ("differential_drive", "differential_drive; echo success"),
        ("differential_drive", "differential_drive -- --headless"),
        ("differential_drive", "$(touch evil)"),
        ("differential_drive", "differential_drive\x00"),
        ("differential_drive", "differential_drive\v"),
        ("   ./isaacsim-cli.sh", "  \x1f./isaacsim-cli.sh"),
        ("differential_drive", "differential_drive\u2028"),
        ("differential_drive", "differential_drive\n   ./isaacsim-cli.sh run unrelated"),
    ],
)
def test_reject_unreviewed_commands(tmp_path, guide, before, after):
    guide.write_text(after.join(guide.read_text(encoding="utf-8").rsplit(before, 1)), encoding="utf-8")
    with pytest.raises(ValueError, match="mobile-robot-drive.rst"):
        runner._steps(tmp_path, _DRIVE, "source")


def test_steps_follow_page_order(tmp_path, guide):
    text = guide.read_text(encoding="utf-8")
    page = guide.with_name("falling-cube-workflow.rst")
    page.write_text(
        "\n".join(
            text.replace("motion-generation-differential-drive", slug).replace(runner._DRIVE, example)
            for slug, example in [
                ("falling-cube-simulate-cube", runner._SIMULATE),
                ("falling-cube-author-cube", runner._AUTHOR),
            ]
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="in order"):
        runner._steps(tmp_path, "falling-cube-workflow", "source")


@pytest.fixture
def wheels(tmp_path):
    directory = tmp_path / "wheels"
    directory.mkdir()
    with zipfile.ZipFile(directory / "sample-1.0-py3-none-any.whl", "w") as wheel:
        wheel.writestr(
            "sample-1.0.dist-info/METADATA",
            "Metadata-Version: 2.1\nName: sample\nVersion: 1.0\nRequires-Dist: local>=1.0\n",
        )
        wheel.writestr("sample/vendor/bundled-1.0.dist-info/METADATA", "Name: bundled\nVersion: 1.0\n")
    return directory


@pytest.mark.parametrize("fixture", ["source", "direct", "invalid", "lzma"])
def test_wheelhouse_only(wheels, fixture):
    runner._check_wheels(wheels)
    path = wheels / "other-1.0-py3-none-any.whl"
    if fixture == "source":
        (wheels / "source.tar.gz").touch()
    elif fixture == "direct":
        with zipfile.ZipFile(path, "w") as wheel:
            wheel.writestr(
                "other-1.0.dist-info/METADATA",
                "Metadata-Version: 2.1\nName: other\nVersion: 1.0\nRequires-Dist: pkg @ https://example.invalid/package.whl\n",
            )
    elif fixture == "lzma":
        member = "other-1.0.dist-info/METADATA"
        with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_LZMA) as wheel:
            wheel.writestr(member, "Name: other\nVersion: 1.0\n")
        data = bytearray(path.read_bytes())
        # The LZMA filter properties follow the four-byte compression header.
        data[data.index(member.encode()) + len(member) + 4] = 255
        path.write_bytes(data)
    else:
        path.write_bytes(b"corrupt")
    with pytest.raises(
        ValueError, match={"source": "only wheel", "direct": "Direct dependency"}.get(fixture, "Invalid wheel")
    ):
        runner._check_wheels(wheels)


@pytest.mark.skipif(sys.platform != "linux", reason="Linux build locking")
def test_lock_timeout_is_reported(tmp_path):
    report = tmp_path / "report.xml"
    code = (
        "import sys; from pathlib import Path; "
        "from source.libraries.testing.examples import run_tutorials as runner; "
        "runner._ROOT = Path(sys.argv.pop(1)); sys.exit(runner.main())"
    )
    with runner._developer_environment_lock(tmp_path / runner._BUILD, exclusive=True):
        result = subprocess.run(
            [
                sys.executable,
                "-c",
                code,
                str(tmp_path),
                "--tutorial",
                _DRIVE,
                "--timeout",
                "1",
                "--junit-output",
                str(report),
            ],
            cwd=runner._ROOT,
            capture_output=True,
            timeout=10,
            text=True,
            check=False,
        )
    assert result.returncode == 1
    assert "Timed out after 1s waiting for the developer environment lock" in result.stderr
    case = ET.parse(report).find("testcase")
    assert case.get("name") == "source preparation" and case.find("failure") is not None


def test_invalid_release(tmp_path):
    release = tmp_path / "release.json"
    release.write_text('{"version":null}', encoding="utf-8")
    with pytest.raises(ValueError, match="catalog with a version"):
        runner._installed(tmp_path, tmp_path, argparse.Namespace(release=release))


@pytest.mark.parametrize("artifact", [[], {"inputs": None}, {"inputs": [None]}])
def test_invalid_build_state(tmp_path, monkeypatch, artifact):
    monkeypatch.setattr(runner, "_ROOT", tmp_path)
    monkeypatch.setattr(runner, "_check_pixi", lambda: None)
    build = tmp_path / runner._BUILD
    build.mkdir(parents=True)
    (build / "CMakeCache.txt").touch()
    (build / "artifact-state.json").write_text(json.dumps(artifact), encoding="utf-8")
    with pytest.raises(ValueError, match="Invalid Release build inputs"):
        runner._checkout(tmp_path / "snapshot")


@pytest.mark.skipif(sys.platform != "linux", reason="Linux checkout")
def test_prepared_checkout(tmp_path, monkeypatch):
    source = tmp_path / "original"
    build = source / runner._BUILD
    runtime = build / "developer-environment"
    (runtime / "python").mkdir(parents=True)
    (source / "source/libraries").mkdir(parents=True)
    (source / "source/cli").mkdir()
    (build / "CMakeCache.txt").touch()
    (build / "artifact-state.json").write_text('{"inputs":{}}', encoding="utf-8")
    monkeypatch.setattr(runner, "_ROOT", source)
    monkeypatch.setattr(runner, "_check_pixi", lambda: None)

    def validate(root, config):
        cache = root / runner._BUILD / ".source-validation-cache.json"
        cache.write_text("private", encoding="utf-8")
        assert not (build / cache.name).exists()
        return {}, object()

    monkeypatch.setattr(runner, "_check_developer_build", validate)
    snapshot = tmp_path / "copy"
    assert runner._checkout(snapshot) == runtime
    assert (snapshot / runner._BUILD / "developer-environment/python").resolve() == runtime / "python"
    real = runtime.rename(build / "redirected")
    runtime.symlink_to(real)
    with pytest.raises(ValueError, match="missing or redirected"):
        runner._checkout(tmp_path / "redirected-copy")


@pytest.mark.skipif(sys.platform != "linux", reason="Linux Pixi bootstrap")
def test_require_pinned_pixi(tmp_path, monkeypatch):
    bootstrap = runner.pixi_bootstrap
    platform = bootstrap._detect_platform()
    metadata = Path("source/cli/core") / bootstrap.BOOTSTRAP_METADATA
    release = bootstrap._load_release(runner._ROOT / metadata, platform)
    (tmp_path / metadata).parent.mkdir(parents=True)
    (tmp_path / metadata).write_bytes((runner._ROOT / metadata).read_bytes())
    monkeypatch.setattr(runner, "_ROOT", tmp_path)
    python = tmp_path / ".pixi/envs/examples-runner/bin/python"
    python.parent.mkdir(parents=True)
    python.symlink_to(sys.executable)
    binary = tmp_path / bootstrap.CACHE_DIRECTORY / release.version / platform / "pixi"
    binary.parent.mkdir(parents=True)
    binary.touch(mode=0o700)
    with pytest.raises(RuntimeError, match="pinned Pixi"):
        runner._check_pixi()


@pytest.mark.skipif(sys.platform != "linux", reason="Linux symlinks")
def test_no_redirected_edit(tmp_path):
    file = tmp_path / "source/examples/series/motion_generation/differential_drive/main.py"
    file.parent.mkdir(parents=True)
    original = tmp_path / "original"
    original.write_text("YAW_RATE = 1.0", encoding="utf-8")
    file.symlink_to(original)
    with pytest.raises(ValueError, match="regular tutorial script"):
        runner._reverse_turn(tmp_path)
    assert original.read_text(encoding="utf-8") == "YAW_RATE = 1.0"


def test_duplicate_block(tmp_path, guide):
    guide.write_text(guide.read_text(encoding="utf-8") * 2, encoding="utf-8")
    with pytest.raises(ValueError, match="duplicate code block name"):
        runner._steps(tmp_path, _DRIVE, "source")
    assert len(page_code.parse_page(guide)) == 2


@pytest.mark.parametrize(
    ("example", "valid", "wrong"),
    [
        (runner._AUTHOR, "Authored /World/Cube at (0.0, 0.0, 2.0).", "Authored /World/Cube at (0.0, 0.0, 0.0)."),
        (runner._SIMULATE, "Cube height: 2.000 -> 0.500.", "Cube height: 2.000 -> 2.000."),
        (
            runner._NEWTON,
            "Newton model device: cpu\nPublished cube height after 2.0 s: 0.495.",
            "Newton model device: cuda:0\nPublished cube height after 2.0 s: 0.495.",
        ),
        (runner._DRIVE, "Robot displacement along Y: 0.272 m.", "Robot displacement along Y: -0.272 m."),
        (runner._DRIVE, "Robot displacement along Y: 0.272 m.", "Robot displacement along Y: " + "1" * 400 + ".0 m."),
        (runner._IMU, _IMU, _IMU.replace("3.017", "0.200")),
        (runner._IMU, _IMU, _IMU.replace("m/s^2", "m/s")),
        (runner._IMU, _IMU, _IMU.replace("2.936", "nan")),
        (runner._IMU, _IMU, _IMU.replace("9.810", "0.000")),
    ],
)
def test_outcomes(example, valid, wrong):
    runner._verify(example, valid)
    for output in (wrong, "Passed", valid + "\n" + valid):
        with pytest.raises(ValueError):
            runner._verify(example, output)


@pytest.mark.skipif(sys.platform != "linux", reason="Linux example runner")
@pytest.mark.parametrize("mode", ["pass", "wrong", "mixed", "version", "timeout", "interrupt", "exit", "grace"])
def test_installed_workflow(tmp_path, monkeypatch, mode, wheels):
    cli = tmp_path / "isaacsim-cli"
    release = tmp_path / "release.json"
    original = '{"version":"7.0","index_url":"file:///local","extra_index_urls":["https://example.invalid"]}'
    release.write_text(original, encoding="utf-8")
    report = tmp_path / "report.xml"
    cli.write_text(
        f"#!{sys.executable}\nmode={mode!r}\n" + """import json, os, subprocess, sys, time
from pathlib import Path
assert "CI_JOB_TOKEN" not in os.environ
assert os.environ["PIXI_OFFLINE"] == os.environ["PIXI_NO_INSTALL"] == "true"
workspace=Path.cwd()
log=Path(__file__).parent
config=workspace/"workspace.json"
if sys.argv[1] == "init":
    assert sys.argv[2]=="--source-root" and not any(workspace.iterdir())
    from urllib.parse import urlparse,unquote
    catalog = Path(unquote(urlparse(sys.argv[sys.argv.index("--release-url")+1]).path))
    assert catalog.parent == Path(sys.argv[3])
    release = json.loads(catalog.read_text())
    index = Path(unquote(urlparse(release["index_url"]).path))
    assert index.parent == catalog.parent and not any(index.iterdir()) and not release["extra_index_urls"]
    version = "6.0" if mode == "version" else "7.0"
    config.write_text(json.dumps({"version":version,"source":{"kind":"local","path":sys.argv[3]}}))
    (log/"workspace").write_text(str(workspace))
    sys.exit()
assert sys.argv[1:] == ["run","motion_generation.differential_drive","--","--headless"]
root=Path(json.loads(config.read_text())["source"]["path"])
script=root/"source/examples/series/motion_generation/differential_drive/main.py"
reverse="YAW_RATE = -1.0" in script.read_text()
assert reverse == (workspace/"ran").is_file()
(workspace/"ran").touch()
if mode in ("timeout","interrupt","exit","grace"):
    child=subprocess.Popen([sys.executable,"-c","import signal,time; signal.signal(signal.SIGTERM,signal.SIG_IGN);time.sleep(60)"],
        start_new_session=True,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    (log/"worker").write_text(str(child.pid))
    if mode in ("exit","grace"):
        sys.exit(7)
    time.sleep(60)
print("Tutorial runtime:", (log if mode == "mixed" else workspace)/".isaacsim/envs/runtime.py")
print("Robot displacement along Y:", "-0.250" if reverse and mode=="pass" else "0.250","m.")
""",
        encoding="utf-8",
    )
    cli.chmod(0o700)
    monkeypatch.setenv("CI_JOB_TOKEN", "unused")
    args = [
        sys.executable,
        "-m",
        "source.libraries.testing.examples.run_tutorials",
        "--tutorial",
        _DRIVE,
        "--cli",
        str(cli),
        "--release",
        str(release),
        "--wheels",
        str(wheels),
        "--junit-output",
        str(report),
        "--timeout",
        "1" if mode == "timeout" else "30",
    ]
    worker = tmp_path / "worker"
    with subprocess.Popen(
        args, cwd=runner._ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
    ) as process:
        if mode in ("interrupt", "grace"):
            deadline = time.monotonic() + 10
            while process.poll() is None and not worker.exists() and time.monotonic() < deadline:
                time.sleep(0.01)
            if mode == "grace":
                # Wait until the launcher has exited and the runner owns the detached process.
                while time.monotonic() < deadline:
                    status = Path("/proc", worker.read_text(), "status").read_text()
                    if f"PPid:\t{process.pid}\n" in status:
                        break
                    time.sleep(0.01)
                else:
                    pytest.fail("No adopted worker")
            process.terminate()
        output = process.communicate(timeout=25)[0]
    assert process.returncode == {"pass": 0, "interrupt": 130, "grace": 130}.get(mode, 1), output
    assert release.read_text(encoding="utf-8") == original
    assert not Path((tmp_path / "workspace").read_text()).exists()
    if mode in ("timeout", "interrupt", "exit", "grace"):
        assert not Path("/proc", worker.read_text()).exists()
    suite = ET.parse(report).getroot()
    assert suite.get("tests") == {"pass": "4", "wrong": "4", "version": "1"}.get(mode, "2")
    if mode == "version":
        assert "do not match release 7.0" in output
    assert suite.get("failures") == ("0" if mode == "pass" else "1")
    if mode == "mixed":
        assert "Expected one local context" in output
    if mode == "wrong":
        assert "Expected a right turn" in output


def test_release_must_be_a_file(tmp_path):
    with pytest.raises(ValueError, match="regular release catalog"):
        runner._installed(tmp_path, tmp_path, argparse.Namespace(release=tmp_path))


@pytest.mark.parametrize(
    "change",
    [
        "none",
        "absent",
        "hidden",
        "ancestor",
        "argument",
        "break",
        "edited",
        "nbsp",
        "missing",
        "redirected",
        "broken-link",
        "cycle",
        "split",
        "joined",
        "extra",
        "style",
        "invisible",
    ],
)
def test_rendered_commands(tmp_path, guide, change, monkeypatch):
    registry = tmp_path / page_code.REGISTRY
    registry.write_text(
        f'tutorials = ["{guide.relative_to(tmp_path).as_posix()}"]\n[program.demo]\n'
        'page = "docs/isaacsim_libraries/demo.rst"\nblocks = ["example"]\n',
        encoding="utf-8",
    )
    html = tmp_path / "tutorials" / f"{_DRIVE}.html"
    html.parent.mkdir()
    ((name, block),) = page_code.named_code_blocks(tmp_path, guide.relative_to(tmp_path).as_posix()).items()
    text = block.text.replace("run", "<span>run</span>")
    if change == "edited":
        text = text.replace("differential_drive", "other_drive")
    if change == "nbsp":
        text = "&nbsp;" + text
    fragment = f'<div id="{name}"><div><pre>{text}\n</pre></div></div>'
    if change == "hidden":
        fragment = fragment.replace("<pre>", "<pre hidden>")
    if change == "ancestor":
        fragment = f"<section hidden>{fragment}</section>"
    if change == "argument":
        fragment = fragment.replace("differential_drive", "<span hidden>differential_drive</span>")
    if change == "break":
        fragment = fragment.replace("differential_drive", "differential_<br>drive")
    if change == "style":
        fragment = fragment.replace("differential_drive", '<span style="display: none">differential_drive</span>')
    if change == "invisible":
        fragment = f'<section style="visibility:hidden">{fragment}</section>'
    if change == "extra":
        fragment = fragment.replace("<pre>", "<pre>different commands</pre><pre>")
    if change == "joined":
        fragment = fragment.replace("\n", '<br style="display:none">', 1)
    if change == "split":
        fragment = fragment.replace("differential_drive", "differential_</pre><pre>drive")
    if change in ("redirected", "cycle"):
        if sys.platform == "win32":
            pytest.skip("Requires symlinks")
        target = tmp_path / "target.txt"
        target.write_text(fragment, encoding="utf-8")
        html.symlink_to(target if change == "redirected" else html)
    elif change != "missing":
        html.write_text("" if change == "absent" else fragment, encoding="utf-8")
    (tmp_path / "index.html").write_text('<a href="missing.html">' if change == "broken-link" else "")
    monkeypatch.setattr(
        validate_rendered_docs, "__file__", str(tmp_path / "tools/isaacsim_libraries/docs/validate_rendered_docs.py")
    )
    monkeypatch.setattr(sys, "argv", ["validate_rendered_docs", "--tutorials", str(tmp_path)])
    assert validate_rendered_docs._main() == int(change != "none")
