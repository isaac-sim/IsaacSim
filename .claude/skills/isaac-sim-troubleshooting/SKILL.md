---
name: isaac-sim-troubleshooting
description: "Investigate an observed crash, import exception, unresolved native symbol, or runtime regression. Reduce the failing reproducer and isolate its root cause from dependency, loader, and diagnostic evidence; use when something is broken rather than for delivery acceptance checks."
license: Apache-2.0
metadata:
  author: Renato Gasoto <info@nvidia.com>
---

# Troubleshoot standalone Isaac Sim libraries

Reproduce with a normal process in the configured build environment or a clean installed
wheel/SDK environment. Read the owning module tests and docs before changing runtime setup.

For import or loader failures, inspect distribution versions, the declared Python and native
dependency closure, platform tags, loader paths, and the package manifest. Check whether the
failure reproduces after moving the installed prefix. Do not mask a missing packaged dependency
with paths into a developer's build tree.

For runtime failures, reduce to the affected public API or standalone example, retain its inputs,
and capture diagnostics through `isaacsim.common.logging.Logger`. Follow `profile-isaac-sim`
for a reproducible performance regression. Start with the build and wheel commands in the
[root README](/README.md), and use [TESTING.md](/TESTING.md) to validate the fix.
For additional build options, run `./build.sh libraries --help` (`.\build.bat libraries --help` on Windows).

To verify an installed native SDK, extract it and its exact dependencies (from the artifact manifest) into a new
prefix, then build and run an independent `find_package` consumer against a public API.
