<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Robot policy tests

Build and run the policy contracts:

```bash
./build.sh libraries -r --test \
  --test-regex '^tests-python-isaacsim-robot_motion-policy$' --test-verbose
```

Configuration, descriptor, and integrity tests use local fixtures. CPU tests
cover observations, action mapping, history, faults, reset, and sparse writes.
Live PhysX and Newton tests use small in-memory articulations to check control,
held targets on an unordered joint subset, synchronous joint/link state resets,
and root velocity. The Newton integration uses MuJoCo Warp on CPU rather than native MuJoCo CPU. Direct
setter/reset coherence and live solver-option forwarding also have regressions
in `physics_engines/newton/tests/python/test_articulation_reset_contract.py`,
using the Newton engine's solver matrix without importing policy code.
PhysX additionally covers immediate direct-manager transform
publication. Generated ONNX tests run Warp-NN, which the
Pixi test environment provides through the same pin as the `policy` extra.
Import tests block the inference packages to check that the base library loads
without them.

Library tests cover exported CPU reset and backend-neutral drive configuration.
Live reset checks preserve application placement for fixed-base and floating robots
on both backends, with or without an exported root pose. Explicit root-pose reset
checks cover configured components without defaulting omitted components to the origin.
The locomotion example keeps its asset, robot-specific PhysX preparation, scene,
and argument checks in `tests/test_example_setup.py`, with standing and walking
rollouts in `test.py`.
The examples runner selects `unit` and `h1` (CPU PhysX and Warp-NN).
Library backend contracts remain independent of policy quality. The example bundles the H1 model and metadata.
The native stage loader resolves the original robot USD and its dependencies from the Isaac asset root.

## Optional providers

The normal library suite skips numerical tests for optional providers that are not
installed. The `robot_motion` examples-integration CI group runs
`run_isolated_providers.py` regardless of the example identifiers in that group;
an ungrouped integration run also executes it. The runner uses the
installed SDK/runtime environment, without the default example dependency overlay.
It installs the library's base requirements plus one canonical `pyproject.toml` extra
into each separate temporary virtual environment, checks package availability and `pip check`, and
rejects skipped provider tests and imports of unselected executors. Each environment sees the installed
SDK and runtime packages, but its own site-packages directory comes first on `PYTHONPATH`, so the
packages it installs, such as the `setuptools` release Torch requires, take precedence.
The numerical contracts generate their model fixtures locally.

The script's `--dependencies-dir DIR` mode prepares and tests these environments concurrently.
Once all finish, it raises the first failure in the order of the table and notes the others;
`--runtime NAME` tests an already isolated environment.

| Environment | Installs | Runs | Hosts |
|---|---|---|---|
| `base` | No extra | `test_policy.py -k "not cuda"` | All |
| `warp-nn` | `policy` | `test_onnx_models.py -k "warp and not cuda"` | All |
| `torch` | `policy-torch`, CPU wheel | `test_model.py -k "not cuda"`; H1 example | All |
| `onnxruntime` | `policy-onnx` | `test_onnx_models.py -k "onnxruntime and not cuda"`; H1 example; H1 benchmark on CPU | All |
| `onnxruntime-cuda` | `policy-onnx-cuda`, NVIDIA CUDA libraries | `test_onnx_models.py -k "cuda and not warp"`; H1 benchmark on `cuda:0` | With a CUDA device |
| `torch-cuda` | `policy-torch`, default wheel | `test_model.py -k "cuda"` | Linux x86_64 with a CUDA device |

A skipped test fails its environment. The first four environments run on every host, so they
leave out the tests named `cuda`, which skip on a host without CUDA. The `torch-cuda` environment
runs every test named `cuda` in `test_model.py`. The `onnxruntime-cuda` environment runs those in
`test_onnx_models.py`, except the ones that name Warp-NN. The library suite installs Warp-NN and
no other provider. It runs the tests named `cuda` that name Warp-NN and those in `test_policy.py`
when its host has a CUDA device.

The runner prepares the CUDA environments only when Warp finds a CUDA device in the installed
environment. The tests named `cuda` skip when Warp finds none. For each CUDA
environment that it does not prepare, the runner prints `[NAME] not run:` and the reason.

For the `torch` environment, the runner first downloads the declared release from the official
PyTorch CPU index, then installs that wheel with normal dependency resolution. This matches the
CPU-only executor without installing Torch's CUDA dependencies. The `torch-cuda` environment
installs the same release from the default index. That wheel is a CUDA build that passes
`pip check` only on Linux x86_64: the Windows wheel is a CPU build, and Linux ARM64 has the
packaging issue described below.

The `policy-onnx-cuda` extra does not install the CUDA libraries that the ONNX Runtime CUDA
provider loads. The `onnxruntime-cuda` environment installs pinned NVIDIA wheels of cuBLAS,
cuRAND, and the CUDA runtime, and calls `onnxruntime.preload_dlls()` before its tests, because
the loader does not search NVIDIA wheels.
This is test setup only; it does not change the dependencies declared by the
`policy-torch` and `policy-onnx-cuda` extras.

To run the CUDA ONNX Runtime tests outside the runner, install the
`policy-onnx-cuda` extra in a separate CUDA-enabled environment and select
`-k "cuda and not warp"` in `python/test_onnx_models.py`. Put the CUDA libraries that
the provider needs on the loader path first; the tests skip when the provider cannot load them.

When the H1 example is
materialized, the examples runner also runs its standing and walking test with ONNX Runtime
and Torch in the `onnxruntime` and `torch` environments. Warp-NN runs the same test through the example's
default manifest entry. ONNX Runtime reads the bundled ONNX model; the Torch test uses the
original TorchScript export and verifies the pinned digest before loading it. It reads the export
from the Isaac asset root when that root is a local directory or an HTTP(S) URL, and from the public
asset server otherwise, and retries transient download failures.

If the H1 benchmark is selected, the `onnxruntime` environment also executes its
rollout on CPU, and the `onnxruntime-cuda` environment executes it with `--device cuda:0`,
which uses PhysX DirectGPU and CUDA inference. This keeps ONNX Runtime out of the default H1
benchmark dependencies while retaining ONNX Runtime coverage on both devices. The manifest
of the benchmark runs this rollout on CPU only.

The shared CPU contract covers float32 shapes, contiguous inputs, stable borrowed
outputs, copying retained actions, reset, idempotent close, and use after close.
Torch tests reject persistent/input mutation, random execution, nontrivial reset,
wrong output types/shapes/dtypes, and unverified bytes before deserialization.
CUDA tests check ordering across caller streams for all three providers and reject
ONNX Runtime sessions that would fall back to CPU. CUDA TorchScript tests require
a CUDA-enabled Torch build; the `torch-cuda` environment runs them.

### Known upstream packaging issue: Torch 2.12.0 on Linux ARM64

On Linux ARM64, the default `torch==2.12.0` package requires
`nvidia-cusparselt-cu13==0.8.1`. That dependency's ARM64 wheel has inconsistent
platform tags:

- Wheel filename: `...-manylinux2014_aarch64.whl`.
- Internal `WHEEL` metadata: `Tag: py3-none-manylinux2014_sbsa`.

`pip install` selects the wheel from its filename, so installation succeeds.
With pip 24.2 or newer, `pip check` validates the internal platform tag and rejects
`manylinux2014_sbsa`:

```text
nvidia-cusparselt-cu13 0.8.1 is not supported on this platform
```

The failure occurs during dependency validation, before Torch inference runs.
It does not depend on an example application. This is an upstream wheel-metadata defect,
not a failed inference assertion. The defect is documented in
[PyTorch issue #202632](https://github.com/pytorch/pytorch/issues/202632).
