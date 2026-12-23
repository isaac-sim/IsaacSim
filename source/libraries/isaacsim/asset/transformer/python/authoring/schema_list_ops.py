# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Kit-free API-schema opinion editing shared by selective save and batch rules.

The schema-routing and whole-prim rules used by ``AssetTransformerManager.run()``
share these helpers with selective Save. Callers select the destination,
composition mapping, and persistence; the helpers do not flatten other layers.

Removing a destination-owned application clears its token and redundant delete.
Removing a token owned elsewhere retains a delete opinion without editing that
other layer. Reapplication clears local deletes, and explicit lists remain
explicit, including empty lists.

Example:
    Remove a locally applied mass schema and verify that no redundant delete
    opinion remains::

        from isaacsim.asset.transformer.authoring.schema_list_ops import (
            set_schema_list_op,
            update_schema_list_op,
        )
        from pxr import Sdf

        layer = Sdf.Layer.CreateAnonymous()
        prim = Sdf.CreatePrimInLayer(layer, "/Robot")
        prim.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["PhysicsMassAPI"]))
        updated = update_schema_list_op(prim.GetInfo("apiSchemas"), remove=["PhysicsMassAPI"])
        set_schema_list_op(prim, updated)
        assert not prim.HasInfo("apiSchemas")
"""

from __future__ import annotations

from collections.abc import Iterable

from pxr import Sdf

_FIELDS = ("prependedItems", "addedItems", "appendedItems", "deletedItems", "orderedItems")


def update_schema_list_op(
    existing: Sdf.TokenListOp | None,
    *,
    apply: Iterable[str] = (),
    remove: Iterable[str] = (),
    prepend: bool = False,
) -> Sdf.TokenListOp:
    """Return schema edits coalesced with opinions owned by the destination.

    Removing a locally applied token clears that application, including any
    redundant delete. Removing an unowned token retains a delete opinion to
    mask other layers. An explicit list stays explicit, including an empty
    list; adding a missing delete must never discard that composition barrier.
    Applying a token clears its local delete. Unrelated list edits are retained.

    This edits one destination's opinions; it does not flatten a stage or
    remove opinions from other layers. Callers select the authorized layer and
    decide which source opinions to transfer. Inputs are not mutated.

    Args:
        existing: Destination's authored apiSchemas list, if any.
        apply: Tokens to apply after removals.
        remove: Tokens whose destination applications should be removed.
        prepend: Place applied tokens before existing tokens (batch merge order).

    Returns:
        New list operation containing the coalesced edits.
    """
    existing = existing if existing is not None else Sdf.TokenListOp()
    applied = list(dict.fromkeys(str(token) for token in apply))
    removed = {str(token) for token in remove}
    if existing.isExplicit:
        items = [token for token in existing.explicitItems if token not in removed]
        if prepend:
            items = applied + [token for token in items if token not in applied]
        else:
            items += [token for token in applied if token not in items]
        return Sdf.TokenListOp.CreateExplicit(items)

    positive = set(existing.GetAddedOrExplicitItems())
    fields = {name: [token for token in getattr(existing, name) if token not in removed] for name in _FIELDS}
    fields["deletedItems"] += sorted(removed - positive - set(fields["deletedItems"]))
    fields["deletedItems"] = [token for token in fields["deletedItems"] if token not in applied]
    if prepend:
        for name in ("prependedItems", "addedItems", "appendedItems"):
            fields[name] = [token for token in fields[name] if token not in applied]
        fields["prependedItems"] = applied + fields["prependedItems"]
    else:
        remaining = positive - removed
        fields["prependedItems"] += [token for token in applied if token not in remaining]
    result = Sdf.TokenListOp()
    for name, items in fields.items():
        setattr(result, name, items)
    return result


def strip_schema_tokens(existing: Sdf.TokenListOp, tokens: Iterable[str]) -> Sdf.TokenListOp:
    """Clear selected local opinions without authoring new removals.

    Args:
        existing: Authored source schema list.
        tokens: Tokens whose opinions have been transferred elsewhere.

    Returns:
        A copy preserving all unselected opinions and explicit-list semantics.
    """
    selected = set(tokens)
    result = Sdf.TokenListOp()
    fields = ("explicitItems",) if existing.isExplicit else _FIELDS
    for name in fields:
        setattr(result, name, [token for token in getattr(existing, name) if token not in selected])
    return result


def set_schema_list_op(prim: Sdf.PrimSpec, operation: Sdf.TokenListOp) -> None:
    """Write a schema list, clearing only an empty nonexplicit field.

    Args:
        prim: Exact destination prim specification to modify.
        operation: Replacement apiSchemas operation.
    """
    if not operation.isExplicit and not any(getattr(operation, name) for name in _FIELDS):
        prim.ClearInfo("apiSchemas")
    else:
        prim.SetInfo("apiSchemas", operation)
