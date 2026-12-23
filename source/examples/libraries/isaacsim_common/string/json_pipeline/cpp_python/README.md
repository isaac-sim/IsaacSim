<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# C++ with Python JSON pipeline

`main.py` calls a C++ extension built for this example. The extension converts a value to uppercase
with `isaacsim.common.string` and serializes a JSON document with `nlohmann_json`. Python parses the
document with `json` and selects its values with `jsonpointer`.
