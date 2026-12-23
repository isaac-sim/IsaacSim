# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Register the built-in asset transformation rules without Kit."""

import json

from isaacsim.asset.transformer import RuleRegistry

# [start-register]
from isaacsim.asset.transformer.rules import DEFAULT_PROFILE_PATH, register_all_rules

register_all_rules()
# [end-register]

# Every rule that the packaged default profile names now resolves to a registered class.
with open(DEFAULT_PROFILE_PATH, encoding="utf-8") as profile:
    rule_types = {rule["type"] for rule in json.load(profile)["rules"]}
assert rule_types
assert all(RuleRegistry().get(rule_type) is not None for rule_type in rule_types)
