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
from isaacsim.asset.transformer.authoring.schema_matching import (
    get_schema_property_namespace,
    props_from_applied_api_token,
)
from isaacsim.common.profiling import ovpc
from pxr import Sdf, Usd

from .. import utils


def move_applied_api_schemas(src_spec: Sdf.PrimSpec, dst_spec: Sdf.PrimSpec, schema_tokens: list[object]) -> None:
    """Move multiple applied API schemas from source spec to destination spec.

    Removes the schemas from the source prim spec and adds them to the destination
    prim spec in a single operation. Removes from all lists in source and adds to
    prepended in destination. Preserves any other schemas that remain in the source.

    Args:
        src_spec: Source prim spec containing the schemas.
        dst_spec: Destination prim spec to receive the schemas.
        schema_tokens: List of API schema tokens to move.

    Example:

    .. code-block:: python

        move_applied_api_schemas(src_spec, dst_spec, schema_tokens)

    """
    if not schema_tokens:
        return

    schemas_to_move = {str(t) for t in schema_tokens}

    # Get apiSchemas TokenListOp from source
    src_api_schemas = src_spec.GetInfo("apiSchemas")
    if not isinstance(src_api_schemas, Sdf.TokenListOp):
        return

    # Collect all items from source (convert to strings for consistent comparison)
    src_explicit = [str(t) for t in src_api_schemas.explicitItems]
    src_prepended = [str(t) for t in src_api_schemas.prependedItems]
    src_appended = [str(t) for t in src_api_schemas.appendedItems]

    # Find which schemas are actually present in source
    all_src_items = set(src_explicit + src_prepended + src_appended)
    matched_in_src = schemas_to_move & all_src_items
    if not matched_in_src:
        return

    # Get apiSchemas TokenListOp from destination (convert to strings)
    dst_api_schemas = dst_spec.GetInfo("apiSchemas")
    dst_explicit = (
        [str(t) for t in dst_api_schemas.explicitItems] if isinstance(dst_api_schemas, Sdf.TokenListOp) else []
    )
    dst_prepended = (
        [str(t) for t in dst_api_schemas.prependedItems] if isinstance(dst_api_schemas, Sdf.TokenListOp) else []
    )
    dst_appended = (
        [str(t) for t in dst_api_schemas.appendedItems] if isinstance(dst_api_schemas, Sdf.TokenListOp) else []
    )

    # Filter out schemas to move from source lists
    new_src_explicit = [s for s in src_explicit if s not in schemas_to_move]
    new_src_prepended = [s for s in src_prepended if s not in schemas_to_move]
    new_src_appended = [s for s in src_appended if s not in schemas_to_move]

    # Add matched schemas to destination (preserve order from source)
    schemas_to_add = [s for s in (src_explicit + src_prepended + src_appended) if s in matched_in_src]
    for schema_str in schemas_to_add:
        if schema_str not in dst_prepended:
            dst_prepended.append(schema_str)
    # Write destination using prepend
    dst_schemas = dst_prepended + dst_explicit + dst_appended
    if dst_schemas:
        new_dst = Sdf.TokenListOp.Create(prependedItems=dst_schemas)
        dst_spec.SetInfo("apiSchemas", new_dst)

    # Write back source using prepend
    remaining_schemas = new_src_explicit + new_src_prepended + new_src_appended
    if remaining_schemas:
        new_src = Sdf.TokenListOp.Create(prependedItems=remaining_schemas)
        src_spec.SetInfo("apiSchemas", new_src)
    else:
        src_spec.ClearInfo("apiSchemas")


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
    applied = src_prim.GetAppliedSchemas()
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
    # union first so overlapping schemas cannot copy or remove a property twice.
    registry_properties: set[str] = set()
    fallback_namespaces: list[str] = []
    for schema_token in matched:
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

    @ovpc.profile(
        name="SchemaRoutingRule.process_rule",
        category="isaacsim.asset.transformer",
        modes=ovpc.InstrumentationMode.NVTX,
    )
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

            applied = prim.GetAppliedSchemas()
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
        schemas_layer.Save()
        self.log_operation(f"Processed {prims_processed} prim(s), moved {schemas_moved} schema instance(s)")

        self.add_affected_stage(destination_label)
        self.log_operation("SchemaRoutingRule completed")

        return None
