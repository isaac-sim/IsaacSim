# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Configure a log file, then log and report through a library's logger."""

import os
import sys
import tempfile
from pathlib import Path

# The example writes logs/ relative to the working directory; keep it out of the caller's directory.
original_directory = os.getcwd()
work = tempfile.TemporaryDirectory()
os.chdir(work.name)
Path("logs").mkdir()

# Capture the process's standard output, which report() writes natively.
sys.stdout.flush()
stdout = os.dup(1)
captured = os.open("stdout.txt", os.O_WRONLY | os.O_CREAT, 0o644)
os.dup2(captured, 1)

# [start-usage]
from isaacsim.common.logging import GlobalLoggingConfig, Logger, LogLevel, configure_global, flush

config = GlobalLoggingConfig()
config.file_path = "logs/isaac-sim-${pid}.log"
config.file_append = True
config.minimum_level = LogLevel.INFO
config.file_level = LogLevel.INFO
configure_global(config)

logger = Logger("isaacsim.simulation")
logger.info("Simulation initialized")
logger.warning("Fallback selected", capture_source=True)

result = 6 * 7
logger.report(f"Calculation result: {result}")

# Use only when the application needs an explicit process-wide drain.
flush()
# [end-usage]

# [start-warning]
logger.warning("Using the fallback backend", capture_source=True)
# [end-warning]
flush()

os.dup2(stdout, 1)
os.close(stdout)
os.close(captured)
assert "[isaacsim.simulation] Calculation result: 42" in Path("stdout.txt").read_text().splitlines()

contents = (Path("logs") / f"isaac-sim-{os.getpid()}.log").read_text(encoding="utf-8")
for message in ("Simulation initialized", "Fallback selected", "Calculation result: 42", "Using the fallback backend"):
    assert f"[isaacsim.simulation] {message}" in contents, contents

# Stop writing to the file so the temporary directory can be removed.
config = GlobalLoggingConfig()
config.file_path = ""
configure_global(config)
os.chdir(original_directory)
work.cleanup()
