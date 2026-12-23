<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Isaac Sim examples

These examples and benchmarks use the public Isaac Sim library APIs. Each example includes a README
and an `isaacsim.toml` manifest with its run and test commands.

Use Python 3.12 on Ubuntu 24.04 or 26.04 (x86-64 or aarch64), or Windows 11 x86-64. On Linux, you
must have glibc 2.39 or newer. Individual examples list additional requirements.

In a downloaded CLI workspace, run these commands from the directory that contains `workspace.json`:

```bash
isaacsim-cli list
isaacsim-cli run EXAMPLE_ID
```

Replace `EXAMPLE_ID` with an ID from the list. Use `isaacsim-cli COMMAND --help` for command
options.

In a full source checkout, run `./isaacsim-cli.sh --help` or
`.\isaacsim-cli.bat --help` from the repository root for CLI commands. Use
`./isaacsim-cli.sh run --help` or `.\isaacsim-cli.bat run --help` for run options, including
`--no-build`. See `docs/isaacsim_libraries/development/examples.rst` for source workflows.
Downloaded workspaces use the CLI commands above and do not include the source-checkout launchers.
