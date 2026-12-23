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

"""Guided, explicit creation of a switchable feature payload layer."""

from __future__ import annotations

import hashlib
import os
import stat
import tempfile
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from isaacsim.asset.transformer.authoring.edit_transaction import (
    EditConflictError,
    _context_digest,
    _digest,
    _get_layer,
)
from isaacsim.asset.transformer.authoring.inspection import _valid_prim
from isaacsim.asset.transformer.authoring.structure import (
    AssetStructureDetector,
    Eligibility,
)
from isaacsim.asset.transformer.authoring.targeted_save import _encode_layer_image
from pxr import Sdf, Usd

__all__ = [
    "FeatureLayerPlan",
    "FeatureLayerResult",
    "commit_feature_layer",
    "plan_feature_layer",
]


@dataclass(frozen=True, slots=True)
class FeatureLayerPlan:
    """Read-only preview of a new feature and package variant payload."""

    composed_prim_path: str
    package_layer_identifier: str
    package_spec_prim_path: str
    feature_path: str
    feature_default_prim_path: str
    variant_set_name: str
    variant_name: str
    payload_asset_path: str
    temporary_support_layers: tuple[str, ...]
    package_digest: str
    package_file_digest: str
    context_digest: str


@dataclass(frozen=True, slots=True)
class FeatureLayerResult:
    """Persisted feature and package paths; package before-image supports review."""

    feature_path: str
    package_path: str
    package_before_text: str
    package_after_text: str
    package_file_digest: str


def _require_clean_package(layer: Sdf.Layer) -> Path:
    if layer.anonymous or not layer.realPath or layer.dirty:
        raise EditConflictError("Feature package must be a clean, file-backed layer")
    path = Path(layer.realPath).resolve()
    if not path.is_file():
        raise EditConflictError("Feature package file is unavailable")
    if path.suffix.lower() not in {".usd", ".usda", ".usdc"}:
        raise EditConflictError("Feature package must use a supported USD file extension")
    return path


def _file_digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _check_persistence_permissions(
    package: Sdf.Layer,
    output: Path,
    can_save: Callable[[Sdf.Layer], bool] | None,
    can_create: Callable[[Path], bool] | None,
) -> None:
    package_file = Path(package.realPath)
    package_mode = package_file.stat().st_mode
    if (
        not package.permissionToSave
        or not package_mode & 0o222
        or not os.access(package_file, os.W_OK)
        or not os.access(package_file.parent, os.W_OK)
        or (can_save is not None and not can_save(package))
    ):
        raise EditConflictError("Package save permission denied")
    if can_create is not None and not can_create(output):
        raise EditConflictError("Feature file creation permission denied")


def _write_exclusive(path: Path, content: bytes) -> tuple[int, int]:
    """Create a new file without replacing a race-created destination.

    Args:
        path: Output file to create exclusively.
        content: Complete encoded feature layer.

    Returns:
        Device and inode identifying the newly created file.
    """
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    created = os.fstat(descriptor)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
    except Exception:
        if path.exists():
            current = path.stat()
            if (current.st_dev, current.st_ino) == (created.st_dev, created.st_ino):
                path.unlink()
        raise
    status = path.stat()
    return status.st_dev, status.st_ino


def _replace_package(path: Path, expected_digest: str, content: bytes) -> None:
    """Replace a reviewed local package revision with a complete new image.

    Args:
        path: Package file to replace.
        expected_digest: Digest of the reviewed on-disk bytes.
        content: Complete encoded replacement image.

    Raises:
        EditConflictError: If the package changes before or during replacement.
    """
    if _file_digest(path) != expected_digest:
        raise EditConflictError("Package file changed on disk since preview")
    descriptor, temporary = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
    temp_path = Path(temporary)
    try:
        os.chmod(temp_path, stat.S_IMODE(path.stat().st_mode))
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
        if _file_digest(path) != expected_digest:
            raise EditConflictError("Package file changed during feature persistence")
        os.replace(temp_path, path)
        if os.name == "posix":
            directory_fd = os.open(path.parent, os.O_RDONLY)
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)
    finally:
        temp_path.unlink(missing_ok=True)


def _validate_name(name: str) -> None:
    if not name or not Sdf.Path.IsValidIdentifier(name):
        raise ValueError(f"Expected one valid USD identifier: {name}")


def plan_feature_layer(
    stage: Usd.Stage,
    composed_prim_path: str,
    package_layer_identifier: str,
    feature_path: str,
    variant_name: str,
    *,
    variant_set_name: str = "Features",
    feature_prim_name: str = "Feature",
    temporary_support_layers: tuple[str, ...] = (),
    can_edit: Callable[[Sdf.Layer], bool] | None = None,
    can_save: Callable[[Sdf.Layer], bool] | None = None,
    can_create: Callable[[Path], bool] | None = None,
) -> FeatureLayerPlan:
    """Preview a new payload variant with no temporary support arcs persisted.

    A new feature layer has no authored dependencies, so connecting it cannot
    introduce a composition cycle. Temporary support identifiers are advisory
    inputs for the host workspace and are never authored to either saved file.

    Args:
        stage: Stage containing the asset package.
        composed_prim_path: Selected asset root in composed namespace.
        package_layer_identifier: Exact source package layer identifier.
        feature_path: New file path for the feature layer.
        variant_name: Name of the switchable feature option.
        variant_set_name: Variant set to contain the option.
        feature_prim_name: Default prim name for the new feature.
        temporary_support_layers: Workspace support files excluded from saved arcs.
        can_edit: Optional host edit permission policy.
        can_save: Optional host package persistence policy.
        can_create: Optional host feature file creation policy.

    Returns:
        Read-only feature wiring and persistence preview.

    Raises:
        ValueError: If a variant identifier or the feature path is invalid.
        EditConflictError: If the package, mapping, permissions, or destination cannot support the feature.
    """
    _validate_name(variant_name)
    _validate_name(variant_set_name)
    _validate_name(feature_prim_name)
    prim = _valid_prim(stage, composed_prim_path)
    package = _get_layer(stage, package_layer_identifier)
    package_file = _require_clean_package(package)
    structure = AssetStructureDetector().inspect(stage, composed_prim_path)
    if structure.status != Eligibility.ELIGIBLE or structure.source_layer_identifier != package.identifier:
        raise EditConflictError("Feature connection requires an eligible source asset package")
    if not package.permissionToEdit or (can_edit is not None and not can_edit(package)):
        raise EditConflictError("Package layer is not editable")
    from isaacsim.asset.transformer.authoring.edit_transaction import _one_target

    _, mapped = _one_target(prim, package)
    if str(mapped) != structure.source_default_prim_path:
        raise EditConflictError("Feature connection must target the source default prim")
    if mapped.ContainsPrimVariantSelection():
        raise EditConflictError("Feature connection must be authored outside an existing variant")
    output = Path(feature_path).expanduser().resolve()
    _check_persistence_permissions(package, output, can_save, can_create)
    if output == package_file or output.exists() or not output.parent.is_dir():
        raise EditConflictError("Feature destination is occupied or its parent directory is missing")
    if output.suffix.lower() not in {".usd", ".usda", ".usdc"}:
        raise ValueError("Feature layer path must have a USD extension")
    if output in (Path(item).expanduser().resolve() for item in temporary_support_layers):
        raise EditConflictError("Feature output cannot be a temporary support layer")
    package_spec = package.GetPrimAtPath(mapped)
    if package_spec is not None and variant_set_name in package_spec.variantSets:
        if variant_name in package_spec.variantSets[variant_set_name].variants:
            raise EditConflictError("Feature variant already exists")
    payload_path = (
        output.relative_to(package_file.parent).as_posix()
        if output.is_relative_to(package_file.parent)
        else str(output)
    )
    return FeatureLayerPlan(
        str(prim.GetPath()),
        package.identifier,
        str(mapped),
        str(output),
        f"/{feature_prim_name}",
        variant_set_name,
        variant_name,
        payload_path,
        tuple(temporary_support_layers),
        _digest(package.ExportToString()),
        _file_digest(package_file),
        _context_digest(stage),
    )


def commit_feature_layer(
    stage: Usd.Stage,
    plan: FeatureLayerPlan,
    *,
    can_edit: Callable[[Sdf.Layer], bool] | None = None,
    can_save: Callable[[Sdf.Layer], bool] | None = None,
    can_create: Callable[[Path], bool] | None = None,
) -> FeatureLayerResult:
    """Persist the reviewed feature and its package connection, with rollback.

    The package must have no pending edits. The feature is written first, then
    the package connection. A failed pre-commit write removes only the feature
    created by this call. If the package write may have persisted, the feature
    remains in place for recovery.
    The caller must invoke this method only after an explicit persistence action.

    Args:
        stage: Stage containing the reviewed asset package.
        plan: Frozen feature plan to commit.
        can_edit: Optional host edit permission policy.
        can_save: Optional host package persistence policy.
        can_create: Optional host feature file creation policy.

    Returns:
        Persisted file paths and reviewed package images.

    Raises:
        EditConflictError: If the reviewed plan changes or the feature cannot be created and persisted safely.
    """
    package = _get_layer(stage, plan.package_layer_identifier)
    package_file = _require_clean_package(package)
    before = package.ExportToString()
    if (
        _digest(before) != plan.package_digest
        or _context_digest(stage) != plan.context_digest
        or _file_digest(package_file) != plan.package_file_digest
    ):
        raise EditConflictError("Feature plan changed since preview")
    refreshed = plan_feature_layer(
        stage,
        plan.composed_prim_path,
        package.identifier,
        plan.feature_path,
        plan.variant_name,
        variant_set_name=plan.variant_set_name,
        feature_prim_name=plan.feature_default_prim_path.lstrip("/"),
        temporary_support_layers=plan.temporary_support_layers,
        can_edit=can_edit,
        can_save=can_save,
        can_create=can_create,
    )
    if refreshed != plan:
        raise EditConflictError("Feature mapping changed since preview")
    output = Path(plan.feature_path)
    feature = Sdf.Layer.CreateAnonymous(output.name)
    feature_prim = Sdf.CreatePrimInLayer(feature, plan.feature_default_prim_path)
    if feature_prim is None:
        raise EditConflictError("Could not create feature default prim")
    feature_prim.specifier = Sdf.SpecifierDef
    feature_prim.typeName = "Xform"
    feature.defaultPrim = feature_prim.name
    feature_bytes = _encode_layer_image(
        output,
        feature.ExportToString(),
        format_id="usda" if output.suffix.lower() == ".usda" else "usdc",
    )
    created_identity: tuple[int, int] | None = None
    try:
        created_identity = _write_exclusive(output, feature_bytes)
        with Sdf.ChangeBlock():
            package_prim = package.GetPrimAtPath(plan.package_spec_prim_path)
            if package_prim is None:
                package_prim = Sdf.CreatePrimInLayer(package, plan.package_spec_prim_path)
            if package_prim is None:
                raise EditConflictError("Could not create package feature site")
            variant_set = package_prim.variantSets.get(plan.variant_set_name)
            if variant_set is None:
                variant_set = Sdf.VariantSetSpec(package_prim, plan.variant_set_name)
            if plan.variant_set_name not in package_prim.variantSetNameList.GetAddedOrExplicitItems():
                package_prim.variantSetNameList.Prepend(plan.variant_set_name)
            variant = Sdf.VariantSpec(variant_set, plan.variant_name)
            variant.primSpec.payloadList.Prepend(
                Sdf.Payload(plan.payload_asset_path, Sdf.Path(plan.feature_default_prim_path))
            )
        after = package.ExportToString()
        _replace_package(
            package_file,
            plan.package_file_digest,
            _encode_layer_image(package_file, after),
        )
        if not package.Reload():
            raise EditConflictError("Persisted package could not reload; feature recovery required")
        reopened = Sdf.Layer.OpenAsAnonymous(str(output))
        if reopened is None or reopened.defaultPrim != feature.defaultPrim:
            raise EditConflictError("Saved feature did not reopen; feature recovery required")
    except Exception as error:
        # A package write may have reached disk before an error (for example,
        # during directory sync). Retain the feature whenever its reference
        # might be persisted, and expose the file for manual recovery.
        disk_changed = _file_digest(package_file) != plan.package_file_digest
        if not disk_changed:
            package.ImportFromString(before)
            package.Reload()
            if created_identity is not None and output.exists():
                status = output.stat()
                if (
                    status.st_dev,
                    status.st_ino,
                ) == created_identity and output.read_bytes() == feature_bytes:
                    output.unlink()
        else:
            raise EditConflictError(f"Package persistence uncertain; retain feature for recovery: {output}") from error
        raise

    return FeatureLayerResult(
        str(output),
        str(package_file),
        before,
        package.ExportToString(),
        _file_digest(package_file),
    )
