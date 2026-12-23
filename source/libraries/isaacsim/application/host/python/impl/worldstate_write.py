# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Decode the untimed Update subset of the OV Sim Data write contract."""

from __future__ import annotations

from http import HTTPStatus
from typing import Any

import numpy as np

from .external_client import ExternalWrite
from .transport import ServiceError
from .worldstate_codec import decode, invalid, object_fields, strings, timestamp, unsupported

__all__ = ["decode_writes"]


def decode_writes(body: Any) -> tuple[ExternalWrite, ...]:
    """Validate an entire external request before it enters the participant inbox.

    Args:
        body: JSON object with an ordered ``write`` list of Update operations.

    Returns:
        Owned typed columns to publish in one activation.

    Raises:
        ServiceError: Invalid input, duplicate writes, or an unsupported operation.

    Example:

        .. code-block:: python

            writes = decode_writes({"write": [{"update": {
                "keys": {"packed_string": {"values": ["/World/Cube"]}},
                "attributes": ["visibility"],
                "columns": [{"packed_token": {"values": ["invisible"]}}],
            }}]})
            print(writes)
    """  # noqa: DOC501
    request = object_fields(body, {"write", "simulation_time_ns"}, {"write"})
    if "simulation_time_ns" in request:
        timestamp(request["simulation_time_ns"])
        raise unsupported("External writes omit simulation_time_ns; the participant chooses the activation")
    operations = request["write"]
    if not isinstance(operations, list) or not operations or len(operations) > 4096:
        raise invalid("write must contain between 1 and 4096 operations")
    result = []
    pairs = set()
    for operation in operations:
        op = object_fields(operation, {"update", "delete", "update_simulation_time_ns"})
        if len(op) != 1:
            raise invalid("Each write must contain exactly one operation")
        if "update" not in op:
            raise unsupported(
                "External clients can update existing values; deletion and watermark advances are unavailable"
            )
        update = object_fields(
            op["update"],
            {"keys", "attributes", "columns", "write_mode", "simulation_time_ns"},
            {"keys", "attributes", "columns"},
        )
        if "simulation_time_ns" in update:
            timestamp(update["simulation_time_ns"])
            raise unsupported("External writes omit simulation_time_ns; the participant chooses the activation")
        mode = update.get("write_mode", "UPSERT")
        if mode not in ("UPSERT", "INSERT"):
            raise invalid("Unknown write_mode")
        if mode != "UPSERT":
            raise unsupported("INSERT is not supported")
        keys = update["keys"]
        if not isinstance(keys, dict) or set(keys) != {"packed_string"}:
            raise invalid("keys must be a packed_string column of prim paths")
        paths = strings(object_fields(keys["packed_string"], {"values"}, {"values"})["values"], "keys")
        if not paths or len(paths) > 4096:
            raise invalid("Each Update requires between 1 and 4096 keys")
        from pxr import Sdf

        if any(not Sdf.Path(path).IsAbsolutePath() or not Sdf.Path(path).IsPrimPath() for path in paths):
            raise invalid("keys must contain absolute prim paths")
        attributes = strings(update["attributes"], "attributes")
        columns = update["columns"]
        if not attributes or not isinstance(columns, list) or len(columns) != len(attributes):
            raise invalid("Each attribute requires one column")
        for name, column in zip(attributes, columns, strict=True):
            if name.startswith("usd-"):
                raise invalid("Hierarchy attributes cannot be updated")
            kind, values = decode(column, len(paths))
            if name == "visibility" and (kind != "token" or any(v not in ("inherited", "invisible") for v in values)):
                raise invalid("Visibility must be an inherited or invisible token")
            for path in paths:
                pair = (path, name)
                if pair in pairs:
                    raise ServiceError(
                        HTTPStatus.CONFLICT, "WRITE_CONFLICT", "A batch cannot write the same prim and attribute twice"
                    )
                pairs.add(pair)
            if len(pairs) > 4096:
                raise invalid("A write batch may update at most 4096 prim/attribute pairs")
            result.append(ExternalWrite(tuple(paths), name, values, kind))
    # Assemble disjoint rows of each attribute for validation and efficient native publication.
    columns = {}
    for write in result:
        columns.setdefault(write.attribute, []).append(write)
    merged = []
    for attribute, updates in columns.items():
        first = updates[0]
        if any(item.kind != first.kind for item in updates):
            raise invalid("Updates to the same attribute must use the same packed type")
        if isinstance(first.values, np.ndarray):
            try:
                values = np.concatenate([item.values for item in updates])
            except ValueError as error:
                raise unsupported("Rows of the same attribute must have compatible shapes") from error
        else:
            values = [row for item in updates for row in item.values]
        merged.append(
            ExternalWrite(tuple(path for item in updates for path in item.paths), attribute, values, first.kind)
        )
    return tuple(merged)
