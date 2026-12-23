# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run a subsystem benchmark with collector capture and inspect the files it writes."""

import json
import os
import re
import tempfile
from pathlib import Path

workdir = tempfile.TemporaryDirectory()
start_dir = os.getcwd()
os.chdir(workdir.name)

# [start-capture]
import time

from isaacsim.performance.benchmarking import benchmark


@benchmark.subsystem(
    "example.step",
    metrics=("process",),
    warmup_samples=1,
    measured_samples=3,
)
def step():
    """Measure one update region and record one item."""
    with benchmark.measure("update"):
        time.sleep(0.01)
    benchmark.record("items", 1, "count")


result = benchmark.run(
    step,
    capture_collector=True,
    output="result.json",
)
if not result["status"]["valid"]:
    raise RuntimeError(result["status"]["errors"])
collector_artifact = result["environment"]["collector"]["artifact"]
print(collector_artifact)
# [end-capture]

saved = json.loads(Path("result.json").read_text(encoding="utf-8"))
assert [sample["value"] for sample in saved["metrics"]["items"]["samples"]] == [1.0, 1.0, 1.0]
assert saved["metrics"]["items"]["unit"] == "count"
phases = {sample["phase"] for sample in saved["regions"]["update"]["samples"]}
assert phases == {"warmup", "measurement"}, phases
assert re.fullmatch(r"result\.[0-9a-f]+\.collector\.json", collector_artifact), collector_artifact
assert Path(collector_artifact).is_file()
os.chdir(start_dir)
workdir.cleanup()
