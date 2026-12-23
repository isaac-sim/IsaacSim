<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Robot policy test resources

The module root is the resource root for the CTest policy suite.
`tests/run_isolated_providers.py` is the provider integration runner;
`tests/python/` contains its library contracts and descriptor fixtures.
Provider model fixtures are generated locally by those tests. The H1 example owns
its bundled model, metadata, and reference actions, with robot USD resolved by the native stage loader.
Tests locate the runner through `isaacsim_test.resolve_resource_path`, so both
copied and symlinked test staging use the same source resource.
