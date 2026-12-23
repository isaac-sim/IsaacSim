# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Reserve a scene command once in a CommandLedger and answer a retry from its receipt."""

# [start-ledger]
from isaacsim.viewports.visualizers import CommandLedger

ledger = CommandLedger(capacity=256)
future, first = ledger.reserve("command-1", '{"action": "move"}')
if first:
    future.set_result({"moved": True})
print(ledger.status("command-1")["state"])  # applied
# [end-ledger]

assert first
assert ledger.status("command-1")["state"] == "applied"
retry, retry_first = ledger.reserve("command-1", '{"action": "move"}')
assert not retry_first and retry.result() == {"moved": True}
try:
    ledger.reserve("command-1", '{"action": "delete"}')
except ValueError:
    pass
else:
    raise AssertionError("A different signature for the same identifier was accepted")
ledger.close()
