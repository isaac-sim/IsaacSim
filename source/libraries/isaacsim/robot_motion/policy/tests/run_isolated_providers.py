# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Install and test optional providers independently in the prepared library test environment.

Each provider gets its own virtual environment over the base environment and its own subprocess.
The base environment must contain the built libraries and their normal dependencies, but no providers.
On a host with a CUDA device, further environments hold the CUDA build of ONNX Runtime and, on Linux x86_64,
of Torch.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import importlib.metadata
import importlib.util
import os
import platform
import subprocess
import sys
import sysconfig
import tempfile
import threading
import tomllib
import venv
from pathlib import Path
from typing import Any

_SCRIPT_PATH = Path(__file__).resolve()

RUNTIMES = {"base": None, "warp-nn": "policy", "torch": "policy-torch", "onnxruntime": "policy-onnx"}
# Environments that hold the CUDA build of a provider; `select_cuda_runtimes` decides which of them run.
CUDA_RUNTIMES = {"onnxruntime-cuda": "policy-onnx-cuda", "torch-cuda": "policy-torch"}
MODULES = {
    "torch": "torch",
    "torch-cuda": "torch",
    "onnxruntime": "onnxruntime",
    "onnxruntime-cuda": "onnxruntime",
    "warp-nn": "warp_nn",
}
# CUDA libraries that the ONNX Runtime CUDA provider loads. Its wheel installs none of them, and the wheel's
# `cuda` extra omits cuBLAS.
ORT_CUDA_LIBRARIES = ("nvidia-cublas==13.0.2.14", "nvidia-cuda-runtime==13.0.88", "nvidia-curand==10.4.0.35")


def check_isolation(runtime: str) -> None:
    """Require exactly the selected inference package to be discoverable and unselected ones unimported.

    Args:
        runtime: Selected environment name, or base for no inference provider.

    Raises:
        RuntimeError: A required provider is missing, an unselected provider is
            discoverable, or an unselected executor was imported.
    """
    selected = MODULES.get(runtime)
    for module in dict.fromkeys(MODULES.values()):
        available = importlib.util.find_spec(module) is not None
        if available != (module == selected):
            raise RuntimeError(f"{runtime}: unexpected provider availability: {module}={available}.")
        if module != selected and sys.modules.get(module) is not None:
            raise RuntimeError(f"{runtime}: imported unselected executor {module}.")


def has_cuda_device() -> bool:
    """Report whether this environment has the device that the tests named ``cuda`` require.

    Returns:
        Whether Warp finds a CUDA device. Those tests skip on the same condition.
    """
    import warp as wp

    return wp.is_cuda_available()


def select_cuda_runtimes() -> tuple[dict[str, str], dict[str, str]]:
    """Select the CUDA environments whose tests can execute on this host.

    A skipped test fails its environment, so an environment that cannot execute its tests does not run.

    Returns:
        The extra of each environment to run, and the reason for each environment that does not run.
    """
    if not has_cuda_device():
        return {}, dict.fromkeys(CUDA_RUNTIMES, "Warp finds no CUDA device.")
    reasons = {}
    if not (sys.platform == "linux" and platform.machine() == "x86_64"):
        # The default Windows wheel is a CPU build, and on Linux ARM64 `pip check` rejects the
        # nvidia-cusparselt-cu13 wheel that the CUDA build requires.
        reasons["torch-cuda"] = "policy-torch installs a CUDA build that passes pip check only on Linux x86_64."
    return {runtime: extra for runtime, extra in CUDA_RUNTIMES.items() if runtime not in reasons}, reasons


def run_tests(
    runtime: str,
    junit: Path | None,
    *,
    h1_rollout: Path | None = None,
    h1_benchmark_rollout: Path | None = None,
) -> int:
    """Run the selected provider's library contracts.

    Args:
        runtime: Environment whose numerical contracts should run.
        junit: Optional report destination.
        h1_rollout: Optional path to the materialized H1 example rollout test.
        h1_benchmark_rollout: Optional path to the materialized H1 benchmark rollout, which the ONNX Runtime
            environments run on their own device.

    Returns:
        Pytest exit status, treating skipped cases as failures.
    """
    check_isolation(runtime)
    import pytest

    tests = _SCRIPT_PATH.parent / "python"
    # A skipped test fails the check. The environments that run on every host leave out the tests named
    # `cuda`, which skip on a host without CUDA. Each CUDA environment runs those of its file. Only the library
    # suite, which installs no provider but Warp-NN, runs the ones that name Warp-NN and those of the base file.
    selections = {
        "base": [str(tests / "test_policy.py"), "-k", "not cuda"],
        "torch": [str(tests / "test_model.py"), "-k", "not cuda"],
        "torch-cuda": [str(tests / "test_model.py"), "-k", "cuda"],
        "onnxruntime": [str(tests / "test_onnx_models.py"), "-k", "onnxruntime and not cuda"],
        "onnxruntime-cuda": [str(tests / "test_onnx_models.py"), "-k", "cuda and not warp"],
        "warp-nn": [str(tests / "test_onnx_models.py"), "-k", "warp and not cuda"],
    }

    class RequireExecutedTests:
        """Prevent absent optional packages from producing a green isolation check."""

        def pytest_sessionfinish(self, session: pytest.Session, exitstatus: int) -> None:
            """Fail the provider check if any selected test was skipped.

            Args:
                session: Completed pytest session.
                exitstatus: Original session result.
            """
            reporter = session.config.pluginmanager.get_plugin("terminalreporter")
            if reporter is not None and reporter.stats.get("skipped"):
                session.exitstatus = pytest.ExitCode.TESTS_FAILED

    arguments = selections[runtime]
    arguments += ["-q", "-ra"]
    if junit:
        arguments += ["--junitxml", str(junit)]
    if runtime == "onnxruntime-cuda":
        # The loader does not search NVIDIA wheels. Load the installed CUDA libraries as a deployment does;
        # the tests skip when the provider cannot load them.
        from onnxruntime import preload_dlls

        preload_dlls(cudnn=False, directory="")
    result = int(pytest.main(arguments, plugins=[RequireExecutedTests()]))
    check_isolation(runtime)
    if result != 0:
        return result
    # Warp-NN uses the default manifest entries; ONNX Runtime is installed here instead. No manifest entry
    # runs the benchmark on CUDA, so the CUDA build of ONNX Runtime runs it on PhysX DirectGPU.
    rollouts = {
        "onnxruntime": [(h1_rollout, ["onnxruntime"]), (h1_benchmark_rollout, ["onnxruntime"])],
        "torch": [(h1_rollout, ["torch"])],
        "onnxruntime-cuda": [(h1_benchmark_rollout, ["onnxruntime", "--device", "cuda:0"])],
    }
    for rollout, selection in rollouts.get(runtime, []):
        if rollout is not None:
            # The limit ends the rollout test only. The benchmark's test starts the benchmark in a process of
            # its own and stops it before this limit, so no simulation is left running.
            subprocess.run(
                [sys.executable, str(rollout), "--runtime", *selection],
                cwd=rollout.parent,
                check=True,
                timeout=600,
            )
    return result


def prepare_and_test(
    directory: Path,
    junit: Path | None,
    *,
    h1_rollout: Path | None = None,
    h1_benchmark_rollout: Path | None = None,
) -> None:
    """Resolve the canonical base requirements plus each optional extra and validate each installation.

    Print the CUDA environments that :func:`select_cuda_runtimes` leaves out, with the reason for each.

    Args:
        directory: Parent of the independent provider virtual environments.
        junit: Optional base report path; each provider receives a distinct report.
        h1_rollout: Optional path to the materialized H1 example rollout test.
        h1_benchmark_rollout: Optional path to the materialized H1 benchmark rollout, which the ONNX Runtime
            environments run on their own device.
    """
    project = _SCRIPT_PATH.parents[2] / "pyproject.toml"
    metadata = tomllib.loads(project.read_text(encoding="utf-8"))["project"]
    extras = metadata["optional-dependencies"]
    directory.mkdir(parents=True, exist_ok=True)
    # Match normal library dependencies instead of upgrading NumPy/Warp under
    # built binaries. Torch may supply its own required setuptools version.
    constraints = directory / "constraints.txt"
    versions = {}
    for distribution in importlib.metadata.distributions():
        name = distribution.metadata.get("Name", "").lower().replace("_", "-")
        if name and name != "setuptools" and not name.startswith("isaacsim"):
            versions.setdefault(name, distribution.version)
    constraints.write_text(
        "".join(f"{name}=={version}\n" for name, version in sorted(versions.items())), encoding="utf-8"
    )
    repository = _SCRIPT_PATH.parents[6]
    pytest_pin = tomllib.loads((repository / "pixi.toml").read_text(encoding="utf-8"))["feature"]["test"][
        "pypi-dependencies"
    ]["pytest"]

    stopping = threading.Event()

    def run_step(runtime: str, label: str, command: list[str], **options: Any) -> None:
        # Start no new step once the caller was interrupted, and label each step, since the environments' output
        # interleaves.
        if stopping.is_set():
            raise RuntimeError(f"{runtime}: stopped after an interrupt")
        print(f"[{runtime}] {label}", flush=True)
        subprocess.run(command, **options)

    def prepare_runtime(runtime: str, extra: str | None) -> None:
        environment = os.environ.copy()
        environment["PYTHONNOUSERSITE"] = "1"
        environment["PYTHONDONTWRITEBYTECODE"] = "1"
        environment["PYTEST_DISABLE_PLUGIN_AUTOLOAD"] = "1"
        with tempfile.TemporaryDirectory(prefix=f"{runtime}-", dir=directory) as destination:
            # pip in a virtual environment installs missing packages there and never removes base packages.
            venv.create(destination, system_site_packages=True)
            python = str(Path(destination, "Scripts/python.exe" if os.name == "nt" else "bin/python"))
            requirements = [f"pytest{pytest_pin}", *metadata["dependencies"], *(extras[extra] if extra else [])]
            if runtime == "torch":
                # Select the CPU binary for the CPU-only executor. Download only the provider here;
                # the normal install below still resolves and validates all of its dependencies.
                wheels = Path(destination) / "wheels"
                run_step(
                    runtime,
                    "pip download",
                    [
                        sys.executable,
                        "-m",
                        "pip",
                        "download",
                        "--disable-pip-version-check",
                        "--no-deps",
                        "--only-binary=:all:",
                        "--no-index",
                        "--find-links",
                        "https://download.pytorch.org/whl/cpu/torch/",
                        "--constraint",
                        str(constraints),
                        "--dest",
                        str(wheels),
                        *extras[extra],
                    ],
                    env=environment,
                    check=True,
                )
                requirements.extend(str(wheel) for wheel in sorted(wheels.glob("*.whl")))
            elif runtime == "onnxruntime-cuda":
                requirements.extend(ORT_CUDA_LIBRARIES)
            # PYTHONPATH entries precede site-packages, so the installed SDK and runtime packages it names would
            # otherwise hide what this environment installs, such as the setuptools release Torch requires. Put this
            # environment's site-packages first and keep the inherited entries, without empty ones, in order.
            site_packages = sysconfig.get_path(
                "purelib", scheme="venv", vars={"base": destination, "platbase": destination}
            )
            environment["PYTHONPATH"] = os.pathsep.join(
                [site_packages, *(path for path in os.environ.get("PYTHONPATH", "").split(os.pathsep) if path)]
            )
            run_step(
                runtime,
                "pip install",
                [
                    python,
                    "-m",
                    "pip",
                    "install",
                    "--disable-pip-version-check",
                    "--no-compile",
                    "--constraint",
                    str(constraints),
                    *requirements,
                ],
                env=environment,
                check=True,
            )
            run_step(runtime, "pip check", [python, "-m", "pip", "check"], env=environment, check=True)
            report = junit.with_name(f"{junit.stem}-{runtime}.xml") if junit else None
            run_step(
                runtime,
                "tests",
                [
                    python,
                    str(_SCRIPT_PATH),
                    "--runtime",
                    runtime,
                    *(["--junit-output", str(report)] if report else []),
                    *(["--h1-rollout", str(h1_rollout)] if h1_rollout is not None else []),
                    *(
                        ["--h1-benchmark-rollout", str(h1_benchmark_rollout)]
                        if MODULES.get(runtime) == "onnxruntime" and h1_benchmark_rollout is not None
                        else []
                    ),
                ],
                env=environment,
                check=True,
            )

    cuda_runtimes, reasons = select_cuda_runtimes()
    for runtime, reason in reasons.items():
        print(f"[{runtime}] not run: {reason}", flush=True)
    runtimes = RUNTIMES | cuda_runtimes
    # Prepare and test independent environments concurrently. Once all have finished, raise the first failure
    # in the order of `RUNTIMES` and then `CUDA_RUNTIMES`, and note the others.
    pool = concurrent.futures.ThreadPoolExecutor(max_workers=len(runtimes))
    futures: dict[str, concurrent.futures.Future[None]] = {}
    try:
        for runtime, extra in runtimes.items():
            futures[runtime] = pool.submit(prepare_runtime, runtime, extra)
        # Poll so an interrupt reaches this thread on Windows too.
        while concurrent.futures.wait(futures.values(), timeout=0.5).not_done:
            pass
    except BaseException:
        # Running steps end with their own process group's signal; no environment starts another.
        stopping.set()
        pool.shutdown(wait=False, cancel_futures=True)
        raise
    pool.shutdown()
    failures = [(runtime, error) for runtime, future in futures.items() if (error := future.exception())]
    if failures:
        error = failures[0][1]
        for runtime, other in failures[1:]:
            error.add_note(f"{runtime} also failed: {other}")
        raise error


def main() -> int:
    """Prepare isolated providers for CI, or check one already prepared environment.

    Returns:
        Zero after successful preparation, or the selected test exit status.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dependencies-dir", type=Path)
    mode.add_argument("--runtime", choices=[*RUNTIMES, *CUDA_RUNTIMES])
    parser.add_argument("--junit-output", type=Path)
    parser.add_argument("--h1-rollout", type=Path, help="Path to the materialized H1 rollout test.py.")
    parser.add_argument("--h1-benchmark-rollout", type=Path, help="Path to the materialized H1 benchmark test.py.")
    args = parser.parse_args()
    rollouts = {
        name: path.resolve()
        for name in ("h1_rollout", "h1_benchmark_rollout")
        if (path := getattr(args, name)) is not None
    }
    if args.dependencies_dir:
        prepare_and_test(args.dependencies_dir.resolve(), args.junit_output, **rollouts)
        return 0
    return run_tests(args.runtime, args.junit_output, **rollouts)


if __name__ == "__main__":
    raise SystemExit(main())
