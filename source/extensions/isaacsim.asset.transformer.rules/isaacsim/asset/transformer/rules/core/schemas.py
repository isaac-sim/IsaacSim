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

"""Schema routing rule for organizing USD applied API schemas into separate layers."""

from __future__ import annotations

import os
import re

from isaacsim.asset.transformer import RuleConfigurationParam, RuleInterface
from isaacsim.asset.transformer.authoring.layer_cleanup import remove_empty_overrides
from isaacsim.asset.transformer.authoring.schema_list_ops import (
    set_schema_list_op,
    strip_schema_tokens,
    update_schema_list_op,
)
from isaacsim.asset.transformer.authoring.schema_matching import (
    get_schema_property_namespace,
    props_from_applied_api_token,
)
from pxr import Sdf, Usd

from .. import utils


def move_applied_api_schemas(src_spec: Sdf.PrimSpec, dst_spec: Sdf.PrimSpec, schema_tokens: list[object]) -> None:
    """Move multiple applied API schemas from source spec to destination spec.

    Transfers selected applications and removals to the destination in one change
    block. Removing a destination-owned application clears it; other removals
    retain their delete opinion. Unselected source opinions are preserved.

    Args:
        src_spec: Source prim spec containing the schemas.
        dst_spec: Destination prim spec to receive the schemas.
        schema_tokens: List of API schema tokens to move.

    Example:

    .. code-block:: python

        move_applied_api_schemas(src_spec, dst_spec, schema_tokens)

    """
    if not schema_tokens or src_spec == dst_spec:
        return
    source = src_spec.GetInfo("apiSchemas")
    if not isinstance(source, Sdf.TokenListOp):
        return
    selected = {str(token) for token in schema_tokens}
    applied = [token for token in source.GetAddedOrExplicitItems() if token in selected]
    deleted = [token for token in source.deletedItems if token in selected]
    if not applied and not deleted:
        return
    destination = update_schema_list_op(dst_spec.GetInfo("apiSchemas"), apply=applied, remove=deleted)
    remaining = strip_schema_tokens(source, selected)
    if remaining.isExplicit:
        # Routed applications now live in a different layer. Keep the established
        # batch-routing behavior of allowing them to compose through the source.
        remaining = Sdf.TokenListOp.Create(prependedItems=list(remaining.explicitItems))
    with Sdf.ChangeBlock():
        set_schema_list_op(dst_spec, destination)
        set_schema_list_op(src_spec, remaining)


def move_applied_apis_and_props(
    src_prim: Usd.Prim,
    api_schemas: list[re.Pattern[str]],
    src_layer: Sdf.Layer,
    dst_layer: Sdf.Layer,
    ignore_schemas: list[re.Pattern[str]] | None = None,
) -> None:
    """Move applied API schemas and their properties from source prim to destination layer.

    Works with the resolved composition arc, moving matching API schemas and their
    associated properties from the source layer to the destination layer.

    Args:
        src_prim: Source prim from the composed stage.
        api_schemas: Compiled regex patterns for schemas to match.
        src_layer: Source layer containing the schema opinions.
        dst_layer: Destination layer to receive the schemas.
        ignore_schemas: Compiled regex patterns for schemas to ignore (overrides positive matches).

    Example:

    .. code-block:: python

        patterns = utils.compile_patterns(["Physics.*"])
        move_applied_apis_and_props(prim, patterns, src_layer, dst_layer)

    """
    prim_path = src_prim.GetPath()
    source = src_layer.GetPrimAtPath(prim_path)
    authored = source.GetInfo("apiSchemas") if source else None
    applied = list(src_prim.GetAppliedSchemas())
    active_schemas = set(applied)
    if authored is not None:
        applied = list(dict.fromkeys([*applied, *authored.deletedItems]))
    ignore_schemas = ignore_schemas or []

    # Find schemas matching the patterns (to be moved)
    matched = []
    for t in applied:
        schema_str = str(t)
        if utils.matches_any_pattern(schema_str, api_schemas):
            if not utils.matches_any_pattern(schema_str, ignore_schemas):
                matched.append(t)
    if not matched:
        return

    # Get source prim spec from source layer
    src_spec = src_layer.GetPrimAtPath(prim_path)
    if not src_spec:
        return

    # Ensure destination prim spec exists
    dst_prim_spec = utils.ensure_prim_spec_in_layer(dst_layer, prim_path)

    # Move all matched schema tokens in a single operation
    move_applied_api_schemas(src_spec, dst_prim_spec, matched)

    # Registry ownership takes precedence over namespace fallback. Collect the
    # union first so overlapping schemas cannot copy/remove a property twice.
    registry_properties: set[str] = set()
    fallback_namespaces: list[str] = []
    for schema_token in matched:
        if schema_token not in active_schemas:
            continue
        properties = props_from_applied_api_token(schema_token)
        if properties:
            registry_properties.update(properties)
        else:
            namespace = get_schema_property_namespace(schema_token)
            if namespace:
                fallback_namespaces.append(namespace)

    for prop_name in list(src_spec.properties.keys()):
        if prop_name not in registry_properties and not any(
            prop_name.startswith(namespace) for namespace in fallback_namespaces
        ):
            continue
        prop_path = prim_path.AppendProperty(prop_name)
        Sdf.CopySpec(src_layer, prop_path, dst_layer, prop_path)
        del src_spec.properties[prop_name]


class SchemaRoutingRule(RuleInterface):
    """Route applied API schemas to a separate layer.

    This rule identifies prims with applied API schemas matching specified patterns,
    moves the schema opinions and their associated attributes to a dedicated layer,
    and removes them from the source layer using USD's list editing operations.
    This allows organizing physics schemas, rendering schemas, or other API schemas
    into modular layers that can be selectively loaded.
    """

    def get_configuration_parameters(self) -> list[RuleConfigurationParam]:
        """Return the configuration parameters for this rule.

        Returns:
            List of configuration parameters for schema patterns and output file.

        Example:

        .. code-block:: python

            params = rule.get_configuration_parameters()

        """
        return [
            RuleConfigurationParam(
                name="schemas",
                display_name="Schemas",
                param_type=list,
                description="List of regex patterns for applied API schemas to route (e.g., 'Physics.*')",
                default_value=None,
            ),
            RuleConfigurationParam(
                name="ignore_schemas",
                display_name="Ignore Schemas",
                param_type=list,
                description="List of regex patterns for schemas to ignore, overrides schemas matches",
                default_value=None,
            ),
            RuleConfigurationParam(
                name="create_if_empty",
                display_name="Create If Empty",
                param_type=bool,
                description="Create the destination layer even when no matching schemas are found",
                default_value=False,
            ),
            utils.make_stage_name_param("schemas.usda", "Name of the output USD file for the schemas"),
            utils.make_prim_names_param(),
            utils.make_ignore_prim_names_param(),
        ]

    def process_rule(self) -> str | None:
        """Move applied schema opinions to the destination as overrides only.

        Configuration is provided via ``params`` for schema patterns, name
        filters, and output stage name.

        Returns:
            None (this rule does not change the working stage).

        Example:

        .. code-block:: python

            rule.process_rule()

        """
        params = self.args.get("params", {}) or {}
        schemas = params.get("schemas") or []
        ignore_schemas = params.get("ignore_schemas") or []
        create_if_empty = bool(params.get("create_if_empty", False))

        if not schemas:
            self.log_operation("No schemas specified, skipping")
            return None

        destination_path = self.destination_path
        stage_name = params.get("stage_name") or "schemas.usda"
        prim_names = params.get("prim_names") or [".*"]
        ignore_prim_names = params.get("ignore_prim_names") or []
        destination_label = os.path.join(destination_path, stage_name)

        self.log_operation(f"SchemaRoutingRule start destination={destination_label}")
        self.log_operation(f"Schema patterns: {', '.join(schemas)}")
        if ignore_schemas:
            self.log_operation(f"Ignoring schemas: {', '.join(ignore_schemas)}")
        if prim_names != ["*"]:
            self.log_operation(f"Prim name patterns: {', '.join(prim_names)}")
        if ignore_prim_names:
            self.log_operation(f"Ignoring prim names: {', '.join(ignore_prim_names)}")

        # Resolve output path relative to package root
        schemas_output_path = os.path.join(self.package_root, destination_label)

        # Compile regex patterns
        compiled_schemas = utils.compile_patterns(schemas, self.log_operation)
        compiled_ignore = utils.compile_patterns(ignore_schemas, self.log_operation)
        if not compiled_schemas:
            self.log_operation("No valid schema patterns after compilation, skipping")
            return None

        # First pass: collect all matching prims and schemas to determine if output file is needed
        root_prim = self.source_stage.GetPseudoRoot()
        matching_items = []  # List of (prim, matched_schemas)

        for prim in Usd.PrimRange(root_prim):
            # Check prim name filter
            if not utils.matches_prim_filter(prim.GetName(), prim_names, ignore_prim_names):
                continue

            applied = list(prim.GetAppliedSchemas())
            source = self.source_stage.GetRootLayer().GetPrimAtPath(prim.GetPath())
            authored = source.GetInfo("apiSchemas") if source else None
            if authored is not None:
                applied = list(dict.fromkeys([*applied, *authored.deletedItems]))
            matched = []
            for t in applied:
                schema_str = str(t)
                if utils.matches_any_pattern(schema_str, compiled_schemas):
                    if not utils.matches_any_pattern(schema_str, compiled_ignore):
                        matched.append(t)
            if matched:
                matching_items.append((prim, matched))

        if not matching_items and not create_if_empty:
            self.log_operation("No matching schemas found, skipping output file creation")
            return None
        if not matching_items:
            self.log_operation("No matching schemas found, creating empty destination layer")

        # Open or create the schemas layer after matching, unless the configuration
        # explicitly requests an empty layer for downstream composition.
        schemas_layer = utils.find_or_create_layer(schemas_output_path, self.source_stage)
        if not schemas_layer:
            self.log_operation(f"Failed to create schemas layer: {schemas_output_path}")
            return None
        self.log_operation(f"Using schemas layer: {schemas_output_path}")

        # Process collected prims
        prims_processed = 0
        schemas_moved = 0

        for prim, matched in matching_items:
            move_applied_apis_and_props(
                prim, compiled_schemas, self.source_stage.GetRootLayer(), schemas_layer, compiled_ignore
            )
            prims_processed += 1
            schemas_moved += len(matched)
            self.log_operation(
                f"Moved {len(matched)} schema(s) from {prim.GetPath()}: {', '.join(str(s) for s in matched)}"
            )

        # Set default prim from the composed stage (more reliable than the
        # root layer when re-transforming an already-transformed asset).
        default_prim = self.source_stage.GetDefaultPrim()
        if default_prim and default_prim.IsValid():
            schemas_layer.defaultPrim = default_prim.GetName()
            if not matching_items:
                utils.ensure_prim_spec_in_layer(
                    schemas_layer,
                    default_prim.GetPath(),
                    specifier=Sdf.SpecifierDef,
                )

        # Save the schemas layer
        remove_empty_overrides(schemas_layer)
        remove_empty_overrides(self.source_stage.GetRootLayer())
        schemas_layer.Save()
        self.log_operation(f"Processed {prims_processed} prim(s), moved {schemas_moved} schema instance(s)")

        self.add_affected_stage(destination_label)
        self.log_operation("SchemaRoutingRule completed")

        return None
