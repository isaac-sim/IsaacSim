# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise numeric identities and scoped ownership in isolated Linux containers."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import tempfile
import time
import unittest
import uuid
from pathlib import Path

DOCKER_ROOT = Path(__file__).resolve().parents[1]
ENTRYPOINT = "/usr/local/bin/isaac-sim-entrypoint"
STATE_DIRS = (
    "/isaac-sim/.cache",
    "/isaac-sim/.config",
    "/isaac-sim/.ros",
    "/isaac-sim/.nv/ComputeCache",
    "/isaac-sim/kit/cache",
    "/isaac-sim/.nvidia-omniverse",
    "/isaac-sim/.nvidia-omniverse/config",
    "/isaac-sim/.nvidia-omniverse/logs",
    "/isaac-sim/.local/share/ov/data",
    "/isaac-sim/.local/share/ov/pkg",
    "/isaac-sim/Documents",
    "/var/cache/hub",
)


@unittest.skipUnless(os.environ.get("ISAACSIM_DOCKER_UID_TESTS") == "1", "Opt-in Docker UID integration tests")
class RuntimeUserTests(unittest.TestCase):
    """Use actual user/group databases, privilege dropping, and bind mounts."""

    image: str

    @classmethod
    def setUpClass(cls) -> None:
        """Build a small fixture from an already cached base, without network access."""
        super().setUpClass()
        base = os.environ.get("ISAACSIM_DOCKER_UID_BASE", "nvcr.io/nvidia/base/ubuntu:resolute-20261024.1")
        result = subprocess.run(["docker", "image", "inspect", base], capture_output=True, text=True)
        if result.returncode:
            raise unittest.SkipTest("The selected Docker UID test base must already be cached")
        cls.image = f"isaac-sim-uid-tests:{uuid.uuid4().hex}"
        with tempfile.TemporaryDirectory(prefix="isaac-sim-uid-build-") as temporary:
            root = Path(temporary)
            shutil.copyfile(DOCKER_ROOT / "data/entrypoint.sh", root / "entrypoint.sh")
            (root / "Dockerfile").write_text(
                f"FROM {base}\n"
                "RUN groupadd --gid 1234 isaac-sim && "
                "useradd --uid 1234 --gid 1234 -M -d /isaac-sim isaac-sim && "
                "groupadd --gid 26000 foreign && "
                "useradd --uid 25000 --gid 26000 -M -d /home/foreign foreign\n"
                f"RUN mkdir -p {' '.join(STATE_DIRS)} /opt/untouched && "
                "echo installation > /isaac-sim/kit/installation && "
                "echo unrelated > /isaac-sim/kit/unrelated && "
                "echo outside > /opt/untouched/file && "
                f"for directory in {' '.join(STATE_DIRS)}; do echo previous > \"$directory/preexisting.txt\"; done && "
                "chown -R root:1234 /isaac-sim /var/cache/hub && "
                "chmod -R g=u /isaac-sim && chmod -R g-w,o-w /isaac-sim && "
                f"chown -R 1234:1234 {' '.join(STATE_DIRS)} && "
                "chmod 750 /isaac-sim && chmod 440 /isaac-sim/kit/installation && "
                "chown 4242:4242 /opt/untouched/file\n"
                "COPY --chmod=755 entrypoint.sh /usr/local/bin/isaac-sim-entrypoint\n"
                "COPY --chmod=755 probe.sh /usr/local/bin/probe\n"
                "COPY --chown=1234:1234 --chmod=755 startup-hook.sh /isaac-sim/.cache/startup-hook.sh\n"
                "RUN printf '#!/bin/bash\\nexec /usr/local/bin/probe headless \"$@\"\\n' "
                "> /isaac-sim/runheadless.sh && "
                "printf '#!/bin/bash\\nexec /usr/local/bin/probe gui \"$@\"\\n' "
                "> /isaac-sim/runapp.sh && chmod 755 /isaac-sim/run*.sh\n"
                "USER isaac-sim\nWORKDIR /isaac-sim\n"
                'SHELL ["/bin/bash", "-c"]\n'
                'ENTRYPOINT ["/usr/local/bin/isaac-sim-entrypoint"]\n'
                "HEALTHCHECK --interval=1s --timeout=3s --start-period=0s --retries=3 "
                + next(
                    line.strip()
                    for line in (DOCKER_ROOT / "Dockerfile").read_text().splitlines()
                    if line.strip().startswith("CMD ")
                )
                + "\n"
            )
            (root / "probe.sh").write_text(
                "#!/bin/bash\nset -e\n"
                "printf 'launcher=%s\\n' \"$1\"\nshift\n"
                'printf \'uid=%s\\ngid=%s\\ngroups=%s\\n\' "$(id -u)" "$(id -g)" "$(id -G)"\n'
                'printf \'home=%s\\nuser=%s\\nlogname=%s\\n\' "$HOME" "$USER" "$LOGNAME"\n'
                "grep -E '^(CapEff|NoNewPrivs):' /proc/self/status\n"
                "printf 'installation=%s\\n' \"$(stat -c %u:%g:%a /isaac-sim/kit/installation)\"\n"
                "printf 'unrelated=%s\\n' \"$(stat -c %u:%g /isaac-sim/kit/unrelated)\"\n"
                "printf 'outside=%s\\n' \"$(stat -c %u:%g /opt/untouched/file)\"\n"
                "cat /isaac-sim/kit/installation\n"
                "printf 'arg=<%s>\\n' \"$@\"\n"
                f"for directory in {' '.join(STATE_DIRS)}; do\n"
                '  if [ -f "$directory/preexisting.txt" ]; then\n'
                "    printf 'updated\\n' >> \"$directory/preexisting.txt\"\n"
                '    [ "$(stat -c %u:%g "$directory/preexisting.txt")" = "$(id -u):$(id -g)" ]\n'
                "  fi\n"
                "  printf 'persisted\\n' >> \"$directory/probe.txt\"\ndone\n"
            )
            (root / "startup-hook.sh").write_text(
                "#!/bin/bash\n/usr/bin/id -u >> /isaac-sim/.cache/startup-hook-uids\n"
            )
            result = subprocess.run(
                ["docker", "build", "--network=none", "--pull=false", "-t", cls.image, str(root)],
                capture_output=True,
                text=True,
                timeout=120,
            )
            if result.returncode:
                raise RuntimeError(result.stderr)
        cls.addClassCleanup(subprocess.run, ["docker", "image", "rm", cls.image], capture_output=True, check=True)

    def _run(
        self, *args: str, options: tuple[str, ...] = (), mapping: tuple[str, str] | None = None
    ) -> subprocess.CompletedProcess[str]:
        command = ["docker", "run", "--rm", "--network=none", *options]
        if mapping is not None:
            command.extend(["--env", f"LOCAL_UID={mapping[0]}", "--env", f"LOCAL_GID={mapping[1]}"])
        return subprocess.run([*command, self.image, *args], capture_output=True, text=True, timeout=30)

    def _assert_identity(self, result: subprocess.CompletedProcess[str], uid: int, gid: int) -> None:
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(f"uid={uid}\n", result.stdout)
        self.assertIn(f"gid={gid}\n", result.stdout)
        installation = next(
            line.split("=", 1)[1] for line in result.stdout.splitlines() if line.startswith("installation=")
        )
        owner, group, mode = (
            int(value, 8) if index == 2 else int(value) for index, value in enumerate(installation.split(":"))
        )
        self.assertEqual((owner, group), (0, 1234))
        self.assertEqual(mode & 0o022, 0)
        self.assertIn("unrelated=0:1234\n", result.stdout)
        self.assertIn("outside=4242:4242\n", result.stdout)

    def test_default_user_and_flag_forwarding(self) -> None:
        """Keep the non-root default and headless argument behavior."""
        result = self._run("--/app/window/title=Title with spaces")
        self._assert_identity(result, 1234, 1234)
        self.assertIn("launcher=headless\n", result.stdout)
        self.assertIn("arg=<--/app/window/title=Title with spaces>\n", result.stdout)

    def test_new_identity_gui_groups_and_capabilities(self) -> None:
        """Drop to new IDs, retain the installation/device groups, and clear privilege."""
        result = self._run(
            "/isaac-sim/runapp.sh",
            "argument with spaces",
            options=("--user", "0:0", "--group-add", "34444"),
            mapping=("25001", "25002"),
        )
        self._assert_identity(result, 25001, 25002)
        self.assertIn("launcher=gui\n", result.stdout)
        self.assertIn("arg=<argument with spaces>\n", result.stdout)
        groups = next(line for line in result.stdout.splitlines() if line.startswith("groups=")).split("=", 1)[1]
        self.assertEqual(set(groups.split()), {"25002", "1234", "34444"})
        self.assertIn("CapEff:\t0000000000000000", result.stdout)
        self.assertIn("NoNewPrivs:\t1", result.stdout)
        self.assertIn("home=/isaac-sim\nuser=isaac-sim-uid-25001\nlogname=isaac-sim-uid-25001\n", result.stdout)

    def test_existing_uid_and_gid_are_reused(self) -> None:
        """An existing account's home and login groups do not control runtime state."""
        result = self._run(options=("--user", "0:0"), mapping=("25000", "26000"))
        self._assert_identity(result, 25000, 26000)
        self.assertIn("home=/isaac-sim\nuser=foreign\nlogname=foreign\n", result.stdout)

    def test_root_without_mapping_still_launches_nonroot(self) -> None:
        """A root bootstrap without explicit IDs falls back to the image user."""
        self._assert_identity(self._run(options=("--user", "0:0")), 1234, 1234)

    def test_user_configuration_and_behavior_cache_lifecycle(self) -> None:
        """Create tool state and recreate the behavior cache under both identity modes."""
        script = (
            "set -eu\n"
            "/usr/local/bin/probe profile\n"
            'mkdir -p "$HOME/.config/matplotlib" "$HOME/.ros/log" "$HOME/.nvidia-omniverse/pycache"\n'
            'printf script > "$HOME/.nvidia-omniverse/pycache/probe.py"\n'
            'rm "$HOME/.nvidia-omniverse/pycache/probe.py"\n'
            'rmdir "$HOME/.nvidia-omniverse/pycache"\n'
            'mkdir "$HOME/.nvidia-omniverse/pycache"\n'
            "[ ! -w /isaac-sim/kit/installation ]\n"
            "printf 'profile-lifecycle=ok\\n'\n"
        )
        for mapping in (None, ("25001", "25002")):
            with self.subTest(mapping=mapping):
                options = () if mapping is None else ("--user", "0:0")
                result = self._run("/bin/bash", "-c", script, options=options, mapping=mapping)
                self._assert_identity(result, *(map(int, mapping) if mapping else (1234, 1234)))
                self.assertIn("profile-lifecycle=ok", result.stdout)

    def test_imported_function_cannot_bypass_root_identity_drop(self) -> None:
        """An environment function cannot impersonate the bootstrap identity check."""
        result = self._run(
            "/usr/bin/id",
            "-u",
            options=("--user", "0:0", "--env", "BASH_FUNC_id%%=() { /usr/bin/printf '1234\\n'; }"),
            mapping=("1234", "1234"),
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.strip(), "1234")

    def test_cache_bash_env_is_not_run_by_privileged_bootstrap(self) -> None:
        """Cache-backed application startup code is not executed before dropping UID."""
        result = self._run(
            "/usr/bin/find",
            "/isaac-sim/.cache",
            "-name",
            "startup-hook-uids",
            "-exec",
            "/usr/bin/cat",
            "{}",
            ";",
            options=("--user", "0:0", "--env", "BASH_ENV=/isaac-sim/.cache/startup-hook.sh"),
            mapping=("25001", "25002"),
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, "")

    def test_application_bash_env_runs_after_drop_without_wrapper_options(self) -> None:
        """The command retains its hooks without inheriting bootstrap privileged mode."""
        result = self._run(
            "/bin/bash",
            "-c",
            "[[ ! -o privileged ]] && ! shopt -q extglob && cat /isaac-sim/.cache/startup-hook-uids",
            options=(
                "--user",
                "0:0",
                "--env",
                "BASH_ENV=/isaac-sim/.cache/startup-hook.sh",
                "--env",
                "SHELLOPTS=xtrace",
                "--env",
                "BASHOPTS=extglob",
            ),
            mapping=("25001", "25002"),
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.strip(), "25001")
        self.assertNotIn("+ runtime_path=", result.stderr)

    def test_default_application_bash_retains_its_startup_hook(self) -> None:
        """Default non-root command startup still reads its own Bash environment."""
        result = self._run(
            "/bin/bash",
            "-c",
            "cat /isaac-sim/.cache/startup-hook-uids",
            options=("--env", "BASH_ENV=/isaac-sim/.cache/startup-hook.sh"),
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.strip(), "1234")

    def test_invalid_or_incomplete_ids_fail_before_launch(self) -> None:
        """Reject root, malformed, out-of-range, and partial numeric identities."""
        for mapping in (
            ("0", "1000"),
            ("1000", "0"),
            ("-1", "1000"),
            ("1000; id", "1000"),
            ("4294967295", "1000"),
            ("1000", ""),
            ("", "1000"),
        ):
            with self.subTest(mapping=mapping):
                result = self._run(options=("--user", "0:0"), mapping=mapping)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertNotIn("launcher=", result.stdout)

    def test_nonroot_cannot_request_different_ids(self) -> None:
        """Fail clearly instead of launching under an unintended identity."""
        result = self._run(mapping=("25001", "25002"))
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn("--user 0:0", result.stderr)
        self.assertNotIn("launcher=", result.stdout)

    def test_matching_nonroot_identity_sets_runtime_environment(self) -> None:
        """Matching non-root IDs use the account identity without root setup."""
        result = self._run(mapping=("1234", "1234"))
        self._assert_identity(result, 1234, 1234)
        self.assertIn("home=/isaac-sim\nuser=isaac-sim\nlogname=isaac-sim\n", result.stdout)

    def test_host_mount_ownership_and_persistence(self) -> None:
        """GUI and streaming launches retain caller ownership and existing user state."""
        if os.getuid() == 0 or os.getgid() == 0:
            self.skipTest("Bind-mount ownership check needs a non-root host user")
        with tempfile.TemporaryDirectory(prefix="isaac-sim-uid-mounts-") as temporary:
            options = ["--user", "0:0"]
            roots = []
            for index, destination in enumerate(STATE_DIRS):
                source = Path(temporary) / str(index)
                source.mkdir()
                roots.append(source)
                options.extend(["--mount", f"type=bind,src={source},dst={destination}"])
            for launcher in ("/isaac-sim/runapp.sh", "/isaac-sim/runheadless.sh"):
                result = self._run(launcher, options=tuple(options), mapping=(str(os.getuid()), str(os.getgid())))
                self._assert_identity(result, os.getuid(), os.getgid())
            for source in roots:
                output = source / "probe.txt"
                self.assertEqual(output.read_text(), "persisted\npersisted\n")
                self.assertEqual((output.stat().st_uid, output.stat().st_gid), (os.getuid(), os.getgid()))

    def test_symlink_ancestor_is_rejected(self) -> None:
        """Do not follow a redirected state ancestor during root setup."""
        script = f"mv /isaac-sim/.nv /isaac-sim/.nv-original\nln -s /opt/untouched /isaac-sim/.nv\nexec {ENTRYPOINT}"
        result = self._run(
            "-c", script, options=("--user", "0:0", "--entrypoint", "/bin/bash"), mapping=("25001", "25002")
        )
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn("Expected a real directory", result.stderr)
        self.assertNotIn("launcher=", result.stdout)

    def test_symlink_descendant_does_not_change_target(self) -> None:
        """A cache link never transfers ownership of an outside file."""
        script = f"ln -s /opt/untouched/file /isaac-sim/.cache/link\nexec {ENTRYPOINT}"
        result = self._run(
            "-c", script, options=("--user", "0:0", "--entrypoint", "/bin/bash"), mapping=("25001", "25002")
        )
        self._assert_identity(result, 25001, 25002)

    def test_hard_linked_cache_cannot_change_outside_inode(self) -> None:
        """Reject a cache inode whose ownership change would escape the state tree."""
        script = f"ln /opt/untouched/file /isaac-sim/.cache/link\n{ENTRYPOINT}\nresult=$?\nstat -c %u:%g /opt/untouched/file\nexit $result"
        result = self._run(
            "-c", script, options=("--user", "0:0", "--entrypoint", "/bin/bash"), mapping=("25001", "25002")
        )
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn("hard-linked", result.stderr)
        self.assertEqual(result.stdout.strip(), "4242:4242")

    def test_ownership_failure_prevents_launch(self) -> None:
        """Do not continue with a partially prepared runtime identity."""
        result = self._run(options=("--user", "0:0", "--cap-drop", "CHOWN"), mapping=("25001", "25002"))
        self.assertNotEqual(result.returncode, 0)
        self.assertNotIn("launcher=", result.stdout)

    def test_nested_mount_is_rejected_before_ownership_changes(self) -> None:
        """Do not transfer ownership of an unrelated tree nested inside a cache."""
        with tempfile.TemporaryDirectory(prefix="isaac-sim-uid-nested-") as temporary:
            cache = Path(temporary) / "cache"
            nested = Path(temporary) / "nested"
            cache.mkdir()
            nested.mkdir()
            result = self._run(
                options=(
                    "--user",
                    "0:0",
                    "--mount",
                    f"type=bind,src={cache},dst=/isaac-sim/.cache",
                    "--mount",
                    f"type=bind,src={nested},dst=/isaac-sim/.cache/nested",
                ),
                mapping=("25001", "25002"),
            )
            self.assertEqual(result.returncode, 2, result.stderr)
            self.assertIn("nested mounts", result.stderr)
            self.assertEqual((nested.stat().st_uid, nested.stat().st_gid), (os.getuid(), os.getgid()))
            self.assertNotIn("launcher=", result.stdout)

    def test_mount_over_private_ancestor_is_rejected(self) -> None:
        """Keep root setup away from externally writable ancestor directories."""
        with tempfile.TemporaryDirectory(prefix="isaac-sim-uid-private-") as temporary:
            for destination in ("/tmp", "/isaac-sim/.nv"):
                with self.subTest(destination=destination):
                    result = self._run(
                        options=("--user", "0:0", "--mount", f"type=bind,src={temporary},dst={destination}"),
                        mapping=("25001", "25002"),
                    )
                    self.assertEqual(result.returncode, 2, result.stderr)
                    self.assertIn(f"mount over {destination}", result.stderr)
                    self.assertNotIn("launcher=", result.stdout)

    def test_health_readiness_identity_and_termination(self) -> None:
        """Readiness and TERM forwarding work after PID 1 drops its identity."""
        name = f"isaac-sim-uid-test-{uuid.uuid4().hex}"
        self.addCleanup(subprocess.run, ["docker", "rm", "-f", name], capture_output=True)
        script = (
            "mkdir -p /isaac-sim/.nvidia-omniverse/logs/Kit/test/6.3\n"
            "printf 'Isaac Sim Full Streaming App is loaded.\\n' "
            "> /isaac-sim/.nvidia-omniverse/logs/Kit/test/6.3/kit_test.log\n"
            "trap 'exit 42' TERM\nwhile :; do sleep 0.1; done\n"
        )
        subprocess.run(
            [
                "docker",
                "run",
                "--detach",
                "--name",
                name,
                "--network=none",
                "--user",
                "0:0",
                "--env",
                "LOCAL_UID=25001",
                "--env",
                "LOCAL_GID=25002",
                "--env",
                "BASH_ENV=/isaac-sim/.cache/startup-hook.sh",
                "--env",
                "SHELLOPTS=xtrace",
                self.image,
                "/bin/bash",
                "-c",
                script,
            ],
            capture_output=True,
            text=True,
            check=True,
            timeout=30,
        )
        for _ in range(50):
            result = subprocess.run(
                ["docker", "inspect", "--format", "{{json .State.Health}}", name],
                capture_output=True,
                text=True,
                check=True,
                timeout=10,
            )
            health = json.loads(result.stdout)
            if health["Status"] == "healthy" and len(health["Log"]) >= 2:
                break
            time.sleep(0.1)
        else:
            self.fail("Fixture readiness never became healthy")
        result = subprocess.run(
            [
                "docker",
                "exec",
                name,
                "/bin/bash",
                "-p",
                "-c",
                "id -u; grep '^Uid:' /proc/1/status; stat -c %u:%g "
                "/isaac-sim/.nvidia-omniverse/logs/Kit/test/6.3/kit_test.log; "
                "cat /isaac-sim/.cache/startup-hook-uids",
            ],
            capture_output=True,
            text=True,
            check=True,
            timeout=10,
        )
        lines = result.stdout.splitlines()
        self.assertEqual(lines[0], "0")  # Health checks also use the configured container user.
        self.assertEqual(lines[1].split()[1:], ["25001"] * 4)
        self.assertEqual(lines[2], "25001:25002")
        self.assertEqual(lines[3:], ["25001"])
        subprocess.run(["docker", "kill", "--signal=TERM", name], capture_output=True, check=True, timeout=10)
        result = subprocess.run(["docker", "wait", name], capture_output=True, text=True, check=True, timeout=10)
        self.assertEqual(result.stdout.strip(), "42")

    def test_custom_command_exit_status(self) -> None:
        """An explicit command runs after setup and retains its failure status."""
        result = self._run("/bin/bash", "-c", "exit 37", options=("--user", "0:0"), mapping=("25001", "25002"))
        self.assertEqual(result.returncode, 37, result.stderr)


if __name__ == "__main__":
    unittest.main()
