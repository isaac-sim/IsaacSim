# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Catch public exception types and inspect a structured status failure."""

import contextlib
import io

output = io.StringIO()

with contextlib.redirect_stdout(output):
    # [start-base]
    from isaacsim.common.exceptions import IsaacSimException, PrimPathError

    try:
        raise PrimPathError("The requested prim is unavailable.")
    except IsaacSimException as error:
        print(str(error))
    # [end-base]

with contextlib.redirect_stdout(output):
    # [start-status]
    from isaacsim.common.exceptions import StatusCode, StatusError

    try:
        raise StatusError("Participant timed out", StatusCode.TIMEOUT, {"participant": "physics"})
    except StatusError as error:
        if error.code == StatusCode.TIMEOUT:
            print(error.details.get("participant"))
    # [end-status]

assert output.getvalue().splitlines() == ["The requested prim is unavailable.", "physics"]
