# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test worker limits against runner allocations and visible Linux CPU quotas."""

from __future__ import annotations

import importlib.util
import os
import runpy
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

_MODULE_PATH = Path(__file__).resolve().parents[2] / "build_resources.py"
_SPEC = importlib.util.spec_from_file_location("isaacsim_build_resources_tests", _MODULE_PATH)
if _SPEC is None or _SPEC.loader is None:
    raise RuntimeError(f"Cannot load build resources from {_MODULE_PATH}")
resources = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(resources)


class CpuAllocationTests(unittest.TestCase):
    """Bound workers independently of the machine running these tests."""

    def setUp(self) -> None:
        """Use a synthetic procfs and deterministic host allocation."""
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.memberships = self.root / "cgroup"
        self.mounts = self.root / "mountinfo"
        for patch in (
            mock.patch.dict(os.environ, {}, clear=True),
            mock.patch.object(resources.sys, "platform", "linux"),
            mock.patch.object(resources.os, "cpu_count", return_value=64),
            mock.patch.object(resources.os, "sched_getaffinity", return_value=set(range(64)), create=True),
            mock.patch.object(resources, "_CGROUP_MEMBERSHIP_FILE", self.memberships),
            mock.patch.object(resources, "_CGROUP_MOUNTINFO_FILE", self.mounts),
        ):
            patch.start()
            self.addCleanup(patch.stop)

    def _mount(self, version: int, membership: str, *, mount_root: str = "/", name: str = "mounted cgroup") -> Path:
        """Create a realistic mountinfo entry pointing to temporary quota files."""
        mount = self.root / name
        mount.mkdir(exist_ok=True)
        escaped_mount = str(mount).replace("\\", "\\134").replace(" ", "\\040")
        filesystem = "cgroup2 cgroup rw" if version == 2 else "cgroup cgroup rw,cpu,cpuacct"
        self.mounts.write_text(f"24 20 0:22 {mount_root} {escaped_mount} rw,nosuid - {filesystem}\n")
        self.memberships.write_text(f"0::{membership}\n" if version == 2 else f"5:cpu,cpuacct:{membership}\n")
        return mount

    def _write(self, path: Path, content: str) -> None:
        """Write one synthetic kernel quota file."""
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)

    def test_affinity_caps_host_count(self) -> None:
        """Use the process's two allowed CPUs on a 64-thread host."""
        resources.os.sched_getaffinity.return_value = {7, 13}
        self.assertEqual(resources.available_cpu_count(), 2)

    def test_ci_request_caps_burst_limit_and_legacy_setting(self) -> None:
        """Use the guaranteed CPU request rather than the larger runner burst allowance."""
        with mock.patch.dict(
            os.environ, {"IPP_RUNNER_CPU_REQUEST": "2", "IPP_RUNNER_CPU_LIMIT": "4", "OMNI_REPO_BUILD_JOBS": "4"}
        ):
            self.assertEqual(resources.available_cpu_count(), 2)
            self.assertEqual(resources.resolve_jobs(20), 2)

    def test_all_allocation_sources_can_reduce_the_budget(self) -> None:
        """Respect both smaller requests and smaller process affinity masks."""
        resources.os.sched_getaffinity.return_value = set(range(4))
        for request, expected in (("2", 2), ("8", 4)):
            with self.subTest(request=request), mock.patch.dict(os.environ, {"IPP_RUNNER_CPU_REQUEST": request}):
                self.assertEqual(resources.available_cpu_count(), expected)
        with mock.patch.dict(os.environ, {"OMNI_REPO_BUILD_JOBS": "3"}):
            self.assertEqual(resources.available_cpu_count(), 3)

    def test_ci_quantities_accept_fractional_cores_and_millicores(self) -> None:
        """Round CPU capacity down without preventing work on fractional allocations."""
        for value, expected in (("500m", 1), ("2500m", 2), ("2.9", 2), (".5", 1), ("12", 12)):
            with self.subTest(value=value), mock.patch.dict(os.environ, {"IPP_RUNNER_CPU_REQUEST": value}):
                self.assertEqual(resources.available_cpu_count(), expected)

    def test_invalid_present_ci_quantities_fail_instead_of_using_host_count(self) -> None:
        """Reject malformed allocations even when another valid cap is available."""
        for name in resources._CPU_ENVIRONMENT_VARIABLES:
            for value in ("", "0", "0m", "-1", "NaN", "Infinity", "two", "2Gi"):
                with self.subTest(name=name, value=value), mock.patch.dict(os.environ, {name: value}):
                    with self.assertRaisesRegex(ValueError, name):
                        resources.available_cpu_count()

    def test_windows_uses_runner_budget_without_linux_interfaces(self) -> None:
        """Fall back to host and CI counts when affinity and cgroups are unavailable."""
        with (
            mock.patch.object(resources.sys, "platform", "win32"),
            mock.patch.object(resources.os, "sched_getaffinity", None),
            mock.patch.dict(os.environ, {"OMNI_REPO_BUILD_JOBS": "4"}),
            mock.patch.object(resources, "_read_text", side_effect=AssertionError("Linux interface accessed")),
        ):
            self.assertEqual(resources.available_cpu_count(), 4)

    def test_unknown_cpu_count_falls_back_to_affinity_then_one_worker(self) -> None:
        """Do not discard a useful affinity count when the host query is unavailable."""
        resources.os.cpu_count.return_value = None
        resources.os.sched_getaffinity.return_value = {1, 2}
        self.assertEqual(resources.available_cpu_count(), 2)
        resources.os.sched_getaffinity.side_effect = OSError("Unavailable")
        self.assertEqual(resources.available_cpu_count(), 1)

    def test_resolve_jobs_applies_default_limit_only_without_explicit_count(self) -> None:
        """Allow explicit parallelism above a packaging default but below the CPU allocation."""
        with mock.patch.dict(os.environ, {"IPP_RUNNER_CPU_REQUEST": "12"}):
            self.assertEqual(resources.resolve_jobs(), 12)
            self.assertEqual(resources.resolve_jobs(default_limit=4), 4)
            self.assertEqual(resources.resolve_jobs(8, default_limit=4), 8)
            self.assertEqual(resources.resolve_jobs(32), 12)
            self.assertEqual(resources.resolve_jobs(1), 1)

    def test_datachannel_recipe_uses_backend_budget_capped_by_allocation(self) -> None:
        """Compile source dependencies within both the backend budget and the CI allocation."""
        recipe = _MODULE_PATH.parents[2] / "deps/recipes/libdatachannel/build.py"
        cases = (
            (None, {"IPP_RUNNER_CPU_REQUEST": "16"}, 16),
            ("32", {"IPP_RUNNER_CPU_REQUEST": "16"}, 16),
            ("8", {"IPP_RUNNER_CPU_REQUEST": "16"}, 8),
            ("32", {"IPP_RUNNER_CPU_REQUEST": "16", "IPP_RUNNER_CPU_LIMIT": "2"}, 2),
            ("32", {"IPP_RUNNER_CPU_REQUEST": "1500m"}, 1),
            ("8", {"IPP_RUNNER_CPU_REQUEST": "", "IPP_RUNNER_CPU_LIMIT": "", "OMNI_REPO_BUILD_JOBS": ""}, 8),
        )
        for backend_jobs, allocation, expected in cases:
            environment = {"PREFIX": str(self.root / "host"), **allocation}
            if backend_jobs is not None:
                environment["CPU_COUNT"] = backend_jobs
            compiler_module = mock.Mock(ensure_windows_msvc_environment=mock.Mock())
            with (
                self.subTest(backend_jobs=backend_jobs, allocation=allocation),
                mock.patch.dict(os.environ, environment, clear=True),
                mock.patch.dict(
                    sys.modules,
                    {"source.libraries.build_resources": resources, "source.libraries.tools.build": compiler_module},
                ),
                mock.patch.object(sys, "path", sys.path.copy()),
                mock.patch("subprocess.run") as run,
            ):
                runpy.run_path(str(recipe))
                self.assertEqual(
                    run.call_args_list[1].args[0], ["cmake", "--build", "build", "--parallel", str(expected)]
                )

    def test_resolve_jobs_rejects_invalid_worker_counts(self) -> None:
        """Reject zero, negative, fractional and noninteger worker limits."""
        for keyword in ("requested", "default_limit"):
            for value in (0, -2, 1.5, True, "2"):
                with self.subTest(keyword=keyword, value=value):
                    with self.assertRaisesRegex(ValueError, keyword):
                        resources.resolve_jobs(**{keyword: value})

    def test_v2_reads_current_and_ancestor_limits(self) -> None:
        """A throttled parent constrains a child whose own cpu.max is unlimited."""
        mount = self._mount(2, "/runner/job")
        self._write(mount / "cpu.max", "800000 100000\n")
        self._write(mount / "runner/cpu.max", "250000 100000\n")
        self._write(mount / "runner/job/cpu.max", "max 100000\n")
        self.assertEqual(resources.available_cpu_count(), 2)
        self._write(mount / "runner/job/cpu.max", "50000 100000\n")
        self.assertEqual(resources.available_cpu_count(), 1)

    def test_v2_maps_nonroot_mount_and_does_not_read_outside_it(self) -> None:
        """Map a delegated hierarchy to its visible mount without inspecting unrelated parents."""
        mount = self._mount(2, "/delegated/job", mount_root="/delegated")
        self._write(mount / "cpu.max", "300000 100000\n")
        self._write(mount / "job/cpu.max", "max 100000\n")
        self._write(mount.parent / "cpu.max", "100000 100000\n")
        self.assertEqual(resources.available_cpu_count(), 3)

    def test_v2_namespace_root_is_a_visible_quota(self) -> None:
        """Read a container quota when its namespaced membership is simply slash."""
        mount = self._mount(2, "/")
        self._write(mount / "cpu.max", "200000 100000\n")
        self.assertEqual(resources.available_cpu_count(), 2)

    def test_v1_reads_combined_cpu_mount_and_inherited_quota(self) -> None:
        """Find cpu in a combined controller mount and apply the parent's quota."""
        mount = self._mount(1, "/runner/job")
        self._write(mount / "cpu.cfs_quota_us", "-1\n")
        self._write(mount / "cpu.cfs_period_us", "100000\n")
        self._write(mount / "runner/cpu.cfs_quota_us", "350000\n")
        self._write(mount / "runner/cpu.cfs_period_us", "100000\n")
        self._write(mount / "runner/job/cpu.cfs_quota_us", "-1\n")
        self._write(mount / "runner/job/cpu.cfs_period_us", "100000\n")
        self.assertEqual(resources.available_cpu_count(), 3)

    def test_unrelated_mount_does_not_limit_the_process(self) -> None:
        """Ignore a cgroup bind mount that does not contain this process's membership."""
        mount = self._mount(2, "/runner/job", mount_root="/unrelated")
        self._write(mount / "cpu.max", "100000 100000\n")
        self.assertEqual(resources.available_cpu_count(), 64)

    def test_missing_or_malformed_kernel_metadata_is_ignored(self) -> None:
        """Remain usable without readable procfs or an enabled CPU controller."""
        self.assertEqual(resources.available_cpu_count(), 64)
        self.memberships.write_text("unsupported\n")
        self.mounts.write_text("unsupported\n")
        self.assertEqual(resources.available_cpu_count(), 64)
        mount = self._mount(2, "/job")
        for content in ("max 100000", "bad", "0 100000", "1000 0", "-1 100000"):
            with self.subTest(content=content):
                self._write(mount / "job/cpu.max", content)
                self.assertEqual(resources.available_cpu_count(), 64)


if __name__ == "__main__":
    unittest.main()
