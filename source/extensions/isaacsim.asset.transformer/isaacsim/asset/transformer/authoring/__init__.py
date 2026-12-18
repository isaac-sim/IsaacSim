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

"""Portable USD inspection for multi-physics asset authoring.

The inspection and display classification behavior was adapted from NVIDIA's
``isaacsim.util.layer_stack`` prototype (commit 85894da8e1fca0cef92bd575b54b73455cf7fe2c,
Apache-2.0). UI models, Kit context, permissions, and mutations are intentionally
outside this package. Callers supply the stage and paths explicitly.
"""

# This subpackage belongs to the existing transformer leaf module, whose
# PRESERVE_PACKAGE_LAYOUT contract keeps its legacy public imports stable.
from isaacsim.asset.transformer.authoring.edit_transaction import (
    ClearOpinionPlan,
    EditConflictError,
    EditPlan,
    EditUndo,
    commit_clear_property_opinion,
    commit_property_edit,
    get_property_edit_list_mode,
    plan_clear_property_opinion,
    plan_property_edit,
    read_property_edit_value,
)
from isaacsim.asset.transformer.authoring.inspection import (
    CompositionSite,
    PrimInspection,
    PropertyInspection,
    PropertyOpinion,
    inspect_prim,
    inspect_property,
    map_occurrence_to_layer,
)
from isaacsim.asset.transformer.authoring.value_codec import (
    ValueEditError,
    format_edit_value,
    parse_path_list_text,
    parse_value_text,
)

__all__ = [
    "CompositionSite",
    "PrimInspection",
    "PropertyInspection",
    "PropertyOpinion",
    "inspect_prim",
    "inspect_property",
    "map_occurrence_to_layer",
    "ValueEditError",
    "format_edit_value",
    "parse_path_list_text",
    "parse_value_text",
    "ClearOpinionPlan",
    "EditConflictError",
    "EditPlan",
    "EditUndo",
    "commit_clear_property_opinion",
    "commit_property_edit",
    "plan_clear_property_opinion",
    "plan_property_edit",
    "read_property_edit_value",
    "get_property_edit_list_mode",
]

from isaacsim.asset.transformer.authoring.destination_discovery import DestinationSite, discover_destination_sites
from isaacsim.asset.transformer.authoring.feature_layer import (
    FeatureLayerPlan,
    FeatureLayerResult,
    commit_feature_layer,
    plan_feature_layer,
)
from isaacsim.asset.transformer.authoring.opinion_transfer import (
    OpinionTransferPlan,
    TransferUndo,
    commit_opinion_transfer,
    plan_opinion_transfer,
)
from isaacsim.asset.transformer.authoring.routing import RouteDecision, route_property
from isaacsim.asset.transformer.authoring.save_preview import SaveFieldPreview, preview_targeted_save_plan
from isaacsim.asset.transformer.authoring.structure import AssetStructure, AssetStructureDetector, Eligibility
from isaacsim.asset.transformer.authoring.targeted_save import (
    AuthoredDelta,
    AuthoringBaseline,
    LocalPersistenceBackend,
    PersistenceBackend,
    SaveConflictError,
    SavePlan,
    SaveRecovery,
    SaveResult,
    ValidatedSave,
    advance_baseline_for_persisted_layers,
    collect_authored_deltas,
    collect_authored_deltas_iter,
    commit_targeted_save,
    iter_targeted_save_plans,
    plan_targeted_save,
    retry_targeted_save,
    validate_targeted_save,
)
from isaacsim.asset.transformer.authoring.variant_preview import VariantPreview, persist_variant_selection

__all__ += [
    "AssetStructure",
    "AssetStructureDetector",
    "Eligibility",
    "RouteDecision",
    "route_property",
    "SaveFieldPreview",
    "preview_targeted_save_plan",
    "AuthoringBaseline",
    "LocalPersistenceBackend",
    "PersistenceBackend",
    "AuthoredDelta",
    "SaveConflictError",
    "SavePlan",
    "SaveRecovery",
    "SaveResult",
    "ValidatedSave",
    "advance_baseline_for_persisted_layers",
    "collect_authored_deltas",
    "collect_authored_deltas_iter",
    "commit_targeted_save",
    "iter_targeted_save_plans",
    "plan_targeted_save",
    "retry_targeted_save",
    "validate_targeted_save",
    "OpinionTransferPlan",
    "TransferUndo",
    "commit_opinion_transfer",
    "plan_opinion_transfer",
    "VariantPreview",
    "persist_variant_selection",
    "FeatureLayerPlan",
    "FeatureLayerResult",
    "commit_feature_layer",
    "plan_feature_layer",
]

__all__ += ["DestinationSite", "discover_destination_sites"]
