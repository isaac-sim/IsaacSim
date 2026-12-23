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

"""Kit-independent repairs for single-degree-of-freedom mimic joints.

Newton defines q = coef0 + coef1 * q_reference; PhysX defines
q + gearing * q_reference + offset = 0. Angular positions
remain in USD degrees and linear positions in stage units. Finite authored
limits, including locked joints, are preserved; this is not a limit validator.
"""

from __future__ import annotations

import math
from collections.abc import Callable

from pxr import Usd, UsdPhysics

__all__ = ["derive_mimic_limits", "disable_mimic_drives"]


def _schemas(prim: Usd.Prim) -> set[str]:
    """Read composed applied tokens even when optional schemas are unregistered.

    Args:
        prim: Prim whose composed API schema tokens are read.

    Returns:
        Applied API schema tokens, including unregistered tokens from metadata.
    """
    tokens = set(prim.GetAppliedSchemas())
    metadata = prim.GetMetadata("apiSchemas")
    if metadata is not None:
        tokens.update(metadata.GetAppliedItems())
    return tokens


def _instance(prim: Usd.Prim) -> str | None:
    """Find a single supported PhysX mimic API instance.

    Args:
        prim: Prim whose applied mimic API instances are inspected.

    Returns:
        The supported instance name, or None when none, multiple, or unsupported instances are present.
    """
    instances = [token.split(":", 1)[1] for token in _schemas(prim) if token.startswith("PhysxMimicJointAPI:")]
    if len(instances) == 1 and instances[0] in {"rotX", "rotY", "rotZ"}:
        return instances[0]
    return None


def _joint(prim: Usd.Prim) -> UsdPhysics.RevoluteJoint | UsdPhysics.PrismaticJoint | None:
    """Return the supported single-degree-of-freedom joint schema.

    Args:
        prim: Prim to inspect; an invalid prim is accepted.

    Returns:
        A revolute or prismatic joint schema, or None for an invalid or unsupported prim.
    """
    if not prim:
        return None
    if prim.IsA(UsdPhysics.RevoluteJoint):
        return UsdPhysics.RevoluteJoint(prim)
    if prim.IsA(UsdPhysics.PrismaticJoint):
        return UsdPhysics.PrismaticJoint(prim)
    return None


def _bounds(prim: Usd.Prim) -> tuple[float, float] | None:
    """Read static, ordered position bounds on a supported joint.

    Args:
        prim: Joint prim to inspect.

    Returns:
        Lower and upper bounds, including infinities, or None for unsupported or invalid inputs.
    """
    joint = _joint(prim)
    if joint is None:
        return None
    attrs = (joint.GetLowerLimitAttr(), joint.GetUpperLimitAttr())
    values = tuple(attr.Get() for attr in attrs)
    if (
        any(attr.GetNumTimeSamples() for attr in attrs)
        or any(isinstance(value, bool) or not isinstance(value, (int, float)) or math.isnan(value) for value in values)
        or values[0] > values[1]
    ):
        return None
    return values


def _has_mimic(prim: Usd.Prim) -> bool:
    """Detect Newton or PhysX mimic applications, including malformed PhysX instances.

    Args:
        prim: Prim whose composed schemas are inspected.

    Returns:
        Whether the prim has a mimic API application.
    """
    return any(token == "NewtonMimicAPI" or token.startswith("PhysxMimicJointAPI:") for token in _schemas(prim))


def _newton_enabled(prim: Usd.Prim) -> bool | None:
    """Read the static enabled flags controlling a Newton mimic constraint.

    Args:
        prim: Newton follower whose enabled values are read.

    Returns:
        Whether the constraint is active, or None for blocked, animated, or malformed flags.
    """
    enabled = True
    for name in ("newton:mimicEnabled", "physics:jointEnabled"):
        attr = prim.GetAttribute(name)
        if attr and (attr.GetNumTimeSamples() or attr.GetResolveInfo().ValueIsBlocked()):
            return None
        value = attr.Get() if attr else None
        value = True if value is None else value
        if not isinstance(value, bool):
            return None
        enabled = enabled and value
    return enabled


def _read_coupling(prim: Usd.Prim, report: Callable[[str], None] | None = None) -> tuple[Usd.Prim, float, float] | None:
    """Read a supported affine coupling in USD joint position units.

    Newton takes precedence over PhysX when both APIs are present. Disabled
    Newton constraints do not fall back to PhysX. Nonlinear MuJoCo equalities
    are outside this affine repair's scope.

    Args:
        prim: Supported follower joint prim.
        report: Optional callback for unsupported coupling diagnostics.

    Returns:
        Leader prim, multiplier and offset, or None for an inactive or unsupported coupling.
    """
    tokens = _schemas(prim)
    newton = "NewtonMimicAPI" in tokens
    if newton:
        if _newton_enabled(prim) is not True:
            return None
        relation = "newton:mimicJoint"
        fields = (("newton:mimicCoef1", 1.0), ("newton:mimicCoef0", 0.0))
        if "MjcEqualityJointAPI" in tokens:
            fields += tuple((f"mjc:coef{index}", 0.0) for index in (2, 3, 4))
    else:
        instance = _instance(prim)
        if instance is None:
            return None
        prefix = f"physxMimicJoint:{instance}:"
        relation = prefix + "referenceJoint"
        fields = ((prefix + "gearing", 1.0), (prefix + "offset", 0.0))
    values = []
    for name, fallback in fields:
        attr = prim.GetAttribute(name)
        if attr and (attr.GetNumTimeSamples() or attr.GetResolveInfo().ValueIsBlocked()):
            return None
        value = attr.Get() if attr else None
        value = fallback if value is None else value
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            return None
        values.append(value)
    multiplier, offset = values[:2]
    if any(values[2:]) or (not newton and multiplier == 0):
        return None
    rel = prim.GetRelationship(relation)
    targets = rel.GetTargets() if rel else []
    reference = prim.GetStage().GetPrimAtPath(targets[0]) if len(targets) == 1 else Usd.Prim()
    if _joint(reference) is None or prim.GetTypeName() != reference.GetTypeName():
        if report:
            report(f"Mimic limits: unsupported reference joint type at {prim.GetPath()}")
        return None
    return reference, multiplier if newton else -multiplier, offset if newton else -offset


def derive_mimic_limits(
    stage: Usd.Stage, report: Callable[[str], None] | None = None, *, prim_paths: set[str] | None = None
) -> int:
    """Fill absent or unbounded Newton or PhysX follower limits from reference limits.

    Resolve supported dependencies before writing, independent of traversal order.
    Newton followers require an independent leader; chains involving Newton are
    skipped. PhysX-only chains remain supported. Cycles, unsupported or mixed
    joint types, animated inputs, nonfinite coefficients, and invalid intervals are skipped. Every finite authored bound is preserved. Return
    the number of changed joints and optionally report unsupported inputs.

    Args:
        stage: Working stage; changes go to its current edit target.
        report: Optional operation-report callback.
        prim_paths: Optional allowlist of follower paths to author; reference reads remain unrestricted.

    Returns:
        Number of follower joints with newly derived bounds.

    Example:

        .. code-block:: python

            from isaacsim.asset.transformer.mimic_joints import derive_mimic_limits
            from pxr import Usd

            stage = Usd.Stage.CreateInMemory()
            assert derive_mimic_limits(stage) == 0
    """
    emit = report or (lambda message: None)
    resolved: dict[str, tuple[float, float] | None] = {}
    visiting: set[str] = set()
    updates: dict[str, tuple[float, float]] = {}

    def resolve(prim: Usd.Prim) -> tuple[float, float] | None:
        """Resolve a joint's supported bounds without authoring intermediate results.

        Args:
            prim: Joint prim whose current or derivable limits are resolved.

        Returns:
            The resolved lower and upper bounds, or None when they cannot be resolved safely.
        """
        if not prim:
            return None
        path = str(prim.GetPath())
        if path in resolved:
            return resolved[path]
        if path in visiting:
            emit(f"Mimic limits: cyclic reference at {path}")
            return None
        values = _bounds(prim)
        if values is None:
            emit(f"Mimic limits: invalid or animated bounds at {path}")
            resolved[path] = None
            return None
        if all(math.isfinite(value) for value in values):
            resolved[path] = values
            return values
        coupling = _read_coupling(prim, emit)
        if coupling is None or not _has_valid_coupling(prim, require_physx_limits=False):
            emit(f"Mimic limits: inactive or unsupported coupling at {path}")
            resolved[path] = None
            return None
        reference_prim, multiplier, offset = coupling
        visiting.add(path)
        reference = resolve(reference_prim) if multiplier != 0 else (0.0, 0.0)
        visiting.remove(path)
        if reference is None:
            emit(f"Mimic limits: unresolved reference at {path}")
            resolved[path] = None
            return None
        derived = sorted(multiplier * value + offset for value in reference)
        result = tuple(old if math.isfinite(old) else new for old, new in zip(values, derived, strict=True))
        if not all(math.isfinite(value) for value in result) or result[0] > result[1]:
            emit(f"Mimic limits: incompatible derived bounds at {path}")
            resolved[path] = None
            return None
        updates[path] = result
        resolved[path] = result
        return result

    for prim in stage.Traverse():
        if _has_mimic(prim):
            resolve(prim)
    count = 0
    for path, values in updates.items():
        if prim_paths is not None and path not in prim_paths:
            continue
        count += 1
        joint = _joint(stage.GetPrimAtPath(path))
        for attr, value in zip((joint.GetLowerLimitAttr(), joint.GetUpperLimitAttr()), values, strict=True):
            if attr.Get() != value:
                attr.Set(value)
        emit(f"Mimic limits: derived bounds on {path}")
    return count


def _has_valid_coupling(prim: Usd.Prim, seen: set[str] | None = None, *, require_physx_limits: bool = True) -> bool:
    """Check supported coupling dependencies without authoring joint properties.

    Args:
        prim: Joint prim at the current position in the reference chain.
        seen: Previously visited paths; the supplied set is extended during traversal.
        require_physx_limits: Whether legacy PhysX followers must already have finite limits.

    Returns:
        Whether all inputs are supported and the reference graph is acyclic. Newton followers must have independent
        leaders, while disabled Newton joints are treated as independent leaders.
    """
    values = _bounds(prim)
    if values is None:
        return False
    seen = set() if seen is None else seen
    path = str(prim.GetPath())
    if path in seen:
        return False
    seen.add(path)
    newton = "NewtonMimicAPI" in _schemas(prim)
    if newton and _newton_enabled(prim) is False:
        return True
    if not _has_mimic(prim):
        return True
    coupling = _read_coupling(prim)
    if coupling is None:
        return False
    reference, _, _ = coupling
    reference_newton = "NewtonMimicAPI" in _schemas(reference)
    reference_active = _has_mimic(reference) and not (reference_newton and _newton_enabled(reference) is False)
    # Newton's builder rejects both directions of active mimic chains. Keep
    # the existing PhysX-only chain behavior for PhysX asset repair.
    if (newton and (len(seen) > 1 or reference_active)) or (reference_newton and reference_active):
        return False
    if not newton and require_physx_limits and not all(math.isfinite(value) for value in values):
        return False
    return _has_valid_coupling(reference, seen, require_physx_limits=require_physx_limits)


def disable_mimic_drives(
    stage: Usd.Stage, report: Callable[[str], None] | None = None, *, prim_paths: set[str] | None = None
) -> int:
    """Zero existing stiffness/damping defaults and samples on revolute mimics.

    Preserve drive APIs, targets, force limits, and non-mimic joints. Do not
    create a drive on a joint without one. Prismatic drives are preserved:
    legacy PhysX linear mimic constraints require separate runtime verification.
    Require a resolved reference joint. Legacy PhysX followers must have finite,
    ordered, static limits before their drives can be disabled.

    Args:
        stage: Working stage; changes go to its current edit target.
        report: Optional operation-report callback.
        prim_paths: Optional allowlist of follower paths to author; reference reads remain unrestricted.

    Returns:
        Number of follower joints whose angular drive gains changed.

    Example:

        .. code-block:: python

            from isaacsim.asset.transformer.mimic_joints import disable_mimic_drives
            from pxr import Usd

            stage = Usd.Stage.CreateInMemory()
            assert disable_mimic_drives(stage) == 0
    """
    count = 0
    for prim in stage.Traverse():
        if prim_paths is not None and str(prim.GetPath()) not in prim_paths:
            continue
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        if _read_coupling(prim) is None or not _has_valid_coupling(prim):
            continue
        instance = "angular"
        if not prim.HasAPI(UsdPhysics.DriveAPI, instance):
            continue
        drive = UsdPhysics.DriveAPI(prim, instance)
        changed = False
        for attr in (drive.GetStiffnessAttr(), drive.GetDampingAttr()):
            times = [Usd.TimeCode.Default(), *(Usd.TimeCode(value) for value in attr.GetTimeSamples())]
            values = [(time, attr.Get(time)) for time in times]
            for time, value in values:
                if value is not None and value != 0:
                    attr.Set(0, time)
                    changed = True
        if changed:
            count += 1
            if report:
                report(f"Mimic drives: zeroed stiffness and damping on {prim.GetPath()}")
    return count
