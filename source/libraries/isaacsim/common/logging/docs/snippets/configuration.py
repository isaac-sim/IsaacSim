# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Configure process-wide logging to a file, then disable one channel."""

import os
import tempfile
from pathlib import Path

# The example writes logs/ relative to the working directory; keep it out of the caller's directory.
original_directory = os.getcwd()
work = tempfile.TemporaryDirectory()
os.chdir(work.name)
Path("logs").mkdir()

# [start-file]
from isaacsim.common.logging import GlobalLoggingConfig, LogLevel, configure_global

config = GlobalLoggingConfig()
config.file_path = "logs/isaac-sim-${pid}.log"
config.file_append = True
config.minimum_level = LogLevel.INFO
config.file_level = LogLevel.INFO
result = configure_global(config)
# [end-file]

from isaacsim.common.logging import ConfigureResult, Logger, flush

assert result is ConfigureResult.SUCCESS
Logger("isaacsim.sensors.camera").info("Camera enabled")

# [start-channel]
from isaacsim.common.logging import ChannelLoggingConfig, ChannelSettingBehavior

channel = ChannelLoggingConfig()
channel.channel = "isaacsim.sensors.camera"
channel.enabled_behavior = ChannelSettingBehavior.OVERRIDE
channel.enabled = False

config = GlobalLoggingConfig()
config.channels = [channel]
configure_global(config)
# [end-channel]

Logger("isaacsim.sensors.camera").error("Camera disabled")
Logger("isaacsim.simulation").info("Simulation still enabled")
flush()

contents = (Path("logs") / f"isaac-sim-{os.getpid()}.log").read_text(encoding="utf-8")
assert "[isaacsim.sensors.camera] Camera enabled" in contents, contents
assert "Camera disabled" not in contents, contents
assert "[isaacsim.simulation] Simulation still enabled" in contents, contents

# Stop writing to the file so the temporary directory can be removed.
config = GlobalLoggingConfig()
config.file_path = ""
configure_global(config)
os.chdir(original_directory)
work.cleanup()
