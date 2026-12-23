---
name: isaac-sim-validator
description: "Select and run validation for standalone Isaac Sim library, example, and packaging changes; includes an offline import and path checker for Python scripts. Use after completing work to confirm the affected checks pass."
license: Apache-2.0
metadata:
  author: Renato Gasoto <info@nvidia.com>
---

# Validate standalone Isaac Sim changes

## Purpose

Map the diff to the checks it affects, run them locally, and report which passed, which failed, and which could
not run on this machine.

## Prerequisites

The repository checkout with its pinned Pixi/CMake environment. Inspect the change: commits since the merge base
with the branch the work is based on, plus staged, unstaged, and untracked files.

## Select and run

Always run the pre-merge check from the
[formatting and lint checks](/docs/isaacsim_libraries/development/policy.rst#run-formatting-and-lint-checks) with
`--base-branch <target-ref>`, where `<target-ref>` is the branch the work is based on, so it covers committed and
uncommitted changes. Add the rows that match the diff.

For production library implementation changes, first perform the
[instrumentation coverage review](../profile-isaac-sim/SKILL.md#review-instrumentation-coverage), including when no
markers appear in the diff. Identify new or changed substantial operations that need a scope, are already covered,
or have a justified omission. Do not accept a format/lint pass as evidence of profiling coverage, and do not add
annotations to test code. Include this review in the delivery summary.

| Diff touches | Check | Command |
|---|---|---|
| Formatter or linter config (`.clang-format`, `.clang-tidy`, `pyproject.toml`, `tools/checks/**`) | Full-tree format and lint | `./format_code.sh --verify`, `./lint_code.sh --ruff --pydoclint`, and the C/C++ commands that reproduce CI in [Run formatting and lint checks](/docs/isaacsim_libraries/development/policy.rst#run-formatting-and-lint-checks), including the `cpp-tests` profile |
| `source/libraries/**` | Version and internal dependency metadata | `./tools/pixi.sh run --locked -e ci -- python source/libraries/tools/update_version.py --check` |
| Library code or bindings | Module tests, per affected module | `./build.sh libraries -r --test-only --test-regex '^tests-(python-)?isaacsim-viewports-authoring$'` |
| Public headers, exports, or package layout | Install-contract tests | `./build.sh libraries -r --test-only --test-regex '^tests-install-contract-isaacsim_viewports$'` |
| Native code consumed without Python | C++-only consumer tests | `./build.sh libraries -r --profile cpp-tests --test` |
| Examples, example manifests, shared example support | Installed, materialized examples | `ISAACSIM_EXAMPLES_TEST_GROUP=<group> ./build.sh libraries -r --profile standard --test-only --test-regex '^tests-examples$' --test-timeout 1800 --test-verbose` |
| Packaging, dependencies, or public imports | Wheel build and clean-install import validation | `./build.sh libraries -r --wheel`, then `./build.sh libraries --validate-wheelhouse _build/isaacsim-libraries-artifacts/release` |
| `source/cli/**` | CLI tests | `./build.sh cli --test` |
| Library READMEs, authored guides, documentation navigation, public API documentation, or docs tooling | Documentation validation | Check source syntax, links, and commands; build and inspect the site when its sources and tooling are available. |

Use [TESTING.md](/TESTING.md) for test selection and the [root README](/README.md) for
build and example commands. For documentation changes, check whether the checkout contains the site sources
and `tools/build_docs.sh`. When present, run the appropriate site build using the build-docs skill, or
`./tools/build_docs.sh` if that skill is unavailable. If those inputs are absent, report what is missing and ask a
maintainer to validate rendering. Report source review separately from full-site rendering.

Example owner groups are `asset`, `simulation`, `robot_motion`, `rendering`, and `other`, assigned by the first `owners` entry in
`isaacsim.toml` (`_select_test_group` in `source/libraries/testing/examples/run_examples_test.py`). Select every group
with a changed example or a consumer of changed shared support. Also run the separate `integration` group for
shared runner or support changes: it checks dependency handling, workspaces, and argument forwarding, and is not
selected by any owner. Leaving `ISAACSIM_EXAMPLES_TEST_GROUP` unset runs all examples and the integration checks.

Run tests in a sandbox first if your agent uses one. Tests that use the GPU (module suites that render or simulate
on the GPU, the examples suite, and C++ consumer tests) need GPU devices a sandbox may not expose; run those outside
it directly with approval. Rerun any other test outside the sandbox only when sandbox restrictions, such as
localhost sockets, block it. Keep the command and dependencies unchanged, and report sandbox-blocked attempts
separately from actual test failures.

For profiling annotations, follow [`profile-isaac-sim`](../profile-isaac-sim/SKILL.md): verify disabled and enabled
behavior, balanced scope lifetimes, unchanged workload results, and overhead at the selected scope granularity.
Check that profiling stays optional: Python imports `ovpc` from `isaacsim.common.profiling` without a required
`ovperf-collector` dependency, and native code uses `ISAACSIM_PROFILE_*` without linking the collector.
Do not call a filtered Python context manager zero-overhead. For startup-disabled `@ovpc.profile`, verify callable
identity in a fresh process and configure enabled cases before imports. For compiled-out C/C++ macros, verify
unevaluated labels and absence of collector symbols/link dependencies with `OVPC_ENABLE_INSTRUMENTATION=0`.

## Avoid false local passes

- `--test-only` does not rebuild C++. Build changed native code first (`./build.sh libraries -r`).
- GPU examples skip successfully on machines without a GPU. Read individual results and skips, not just the
  exit status; a skipped required test is not covered.
- For README and documentation edits, compare documented commands, flags, and defaults with the current
  parser/API. Follow the [module documentation rules](/.cursor/rules/modules_docs.mdc): library
  READMEs contain a title, purpose, links, and any essential runtime setup or recovery steps. Check that duplicated
  setup instructions agree with the built docs. Module guides belong under the owning `docs/` directory. Check
  incoming section links after migrations. Component pages explain behavior, architecture, usage, configuration,
  and tests; remove code-placement rules and feature-implementation checklists while preserving API contracts.
  Source checks alone do not establish that the pages render correctly.
- Lint passes do not show that docstrings are correct. For changed APIs and bindings, follow the verification
  section of the [Python](/docs/isaacsim_libraries/development/coding-standards/python-api-docs.rst) or
  [C++](/docs/isaacsim_libraries/development/coding-standards/cpp-api-docs.rst) API documentation page.
- A changed `>>>` docstring example runs in its library's `tests-python-<module>` CTest when the library has
  `tests/python/test_docstrings.py`; rebuild first, since the test reads the built bindings. Without that file, run the
  example by hand.
- Do not relax dependency pins or test assertions to make a local run pass.
- After further edits or a rebase, rerun the checks whose inputs changed.

## Limitations

Windows, aarch64, and GPU-only behavior need matching hosts. Run those checks when the host supports them;
otherwise report them as not run, with the missing prerequisite.

## Troubleshooting

If a local check fails for setup reasons (missing dependency, environment), fix the environment using the owning
README and rerun; do not count it as covered. For library runtime failures, use `isaac-sim-troubleshooting`.

## Report

When reporting the work as complete, list each selected check as passed, failed, or not run (with the reason).

## Offline script check

Use [check_script.py](scripts/check_script.py) for a lightweight check of Python imports and
literal filesystem paths. This does not replace runtime checks or establish that code is safe to execute.
