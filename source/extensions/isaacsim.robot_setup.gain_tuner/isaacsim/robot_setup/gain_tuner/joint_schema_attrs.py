# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Advanced joint parameters on shared Newton and per-axis PhysX schemas.

Single-axis PhysX and Newton edits use ``NewtonJointAPI``. PhysX D6 tuning
uses ``PhysxJointAxisAPI`` on rotational axes only. Legacy ``physxJoint:*``
opinions remain visible for diagnosis and Newton resolver fallbacks, but are
never created by edits. Legacy friction is a load-dependent coefficient, not
an effort, and cannot be converted by copying its numeric value.

Newton solver fallback order remains Newton/MuJoCo/legacy PhysX for MuJoCo,
and Newton/legacy PhysX for XPBD and VBD. Legacy friction is not a Newton
fallback; MuJoCo has no velocity-limit fallback. Only authored opinions take
part. An authored infinite velocity limit wins over lower-priority opinions.

Shared velocity limits use degrees per second for angular DOFs. Passive
``newton:damping`` is distinct from DriveAPI damping and is not edited here.
The single D6 friction field represents equal static and dynamic efforts;
unequal efforts are preserved and require separate editing in Properties.

This module uses USD only, with no Kit or UI imports.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import pxr
from pxr import Sdf, Usd, UsdPhysics

# USD access can fail with these when a prim or attribute is missing, invalid, a
# duck-typed fake (unit tests substitute plain objects), or holds an unexpected
# value type. Caught at the defensive USD boundaries below so that any
# *unexpected* error type still propagates.
_USD_ACCESS_ERRORS = (AttributeError, TypeError, ValueError, pxr.Tf.ErrorException)

NEWTON_JOINT_API = "NewtonJointAPI"
"""Applied-schema name of the codeless Newton joint API."""

PHYSX_JOINT_AXIS_API = "PhysxJointAxisAPI"
"""Multiple-apply schema for rotational D6 parameters."""

PHYSX_ROTATIONAL_AXES = ("rotX", "rotY", "rotZ")

SCHEMA_PHYSX_AXIS = "physx_axis"

PHYSX_JOINT_API = "PhysxJointAPI"
"""Applied-schema name of the PhysX joint API."""

SCHEMA_NEWTON = "newton"
"""Resolver token for the engine-neutral ``newton:*`` joint schema."""

SCHEMA_MJC = "mjc"
"""Resolver token for the MuJoCo ``mjc:*`` joint schema."""

SCHEMA_PHYSX = "physx"
"""Resolver token for the ``physxJoint:*`` joint schema."""

BACKEND_NEWTON = "NewtonAPI"
"""Active-backend label for the Newton backend."""

BACKEND_PHYSX = "PhysX"
"""Active-backend label for the PhysX backend."""

SUPPORTED_BACKENDS: tuple[str, ...] = (BACKEND_PHYSX, BACKEND_NEWTON)
"""The backends whose joint schema this module knows how to read and write.

The simulation manager can report engines beyond these two (``remotesim``), and a
failed engine query reports nothing at all.  Neither has a known joint schema, so
:func:`backend_write_schema` refuses them rather than guessing ``physxJoint:*``:
an edit written to a schema the running engine does not read is exactly the silent
no-op this module exists to prevent."""

BACKEND_DISPLAY_LABELS = {
    BACKEND_NEWTON: "Newton",
    BACKEND_PHYSX: "PhysX",
}
"""User-facing name per backend label.

:data:`BACKEND_NEWTON` is the simulation manager's internal token, not a name to
put in front of a user; ASCII only, since ``omni.ui`` renders non-ASCII as ``?``."""

SOLVER_MUJOCO = "mujoco"
"""Newton MuJoCo solver token."""

SOLVER_XPBD = "xpbd"
"""Newton XPBD solver token."""

SOLVER_VBD = "vbd"
"""Newton VBD solver token."""

NEWTON_SOLVER_TYPES: tuple[str, ...] = (SOLVER_MUJOCO, SOLVER_XPBD, SOLVER_VBD)
"""Newton solver tokens whose resolver order is known."""

SCHEMA_LABELS = {
    SCHEMA_NEWTON: "newton:*",
    SCHEMA_MJC: "mjc:*",
    SCHEMA_PHYSX: "physxJoint:* (legacy)",
    SCHEMA_PHYSX_AXIS: "physxJointAxis:*",
}
"""Short, ASCII display label per resolver token."""

SCHEMA_JOINT_APIS = {
    SCHEMA_NEWTON: NEWTON_JOINT_API,
    SCHEMA_PHYSX: PHYSX_JOINT_API,
    SCHEMA_PHYSX_AXIS: PHYSX_JOINT_AXIS_API,
}
"""The API schema each writable resolver token is authored through.

``mjc:*`` is absent on purpose: the gain tuner reports MuJoCo opinions but never
writes them."""

# Schema-resolver order per Newton solver, mirroring the resolver lists in
# ``isaacsim.physics.newton.impl.newton_stage``.  A solver absent from this map
# leaves the chain undetermined rather than defaulting to one of the two.
#
# These three are the complete set Isaac Sim's Newton integration can run:
# ``newton_solver_to_solver_object`` and ``newton_solver_to_api_schema`` in
# ``isaacsim.physics.newton.impl.utils`` register exactly ``mujoco`` / ``xpbd`` /
# ``vbd``, and both the live-config and stage solver lookups in
# :mod:`~isaacsim.robot_setup.gain_tuner.gain_sources` are filtered through them.
# Newton itself also defines Featherstone and Semi-Implicit solvers, which take
# ``newton.ModelBuilder.add_usd``'s default ``[SchemaResolverNewton()]`` -- a
# ``newton:*``-only chain -- but Isaac Sim cannot select them, so a stage never
# reports one and no chain is needed for them here.
_NEWTON_SOLVER_CHAINS = {
    SOLVER_MUJOCO: (SCHEMA_NEWTON, SCHEMA_MJC, SCHEMA_PHYSX),
    SOLVER_XPBD: (SCHEMA_NEWTON, SCHEMA_PHYSX),
    SOLVER_VBD: (SCHEMA_NEWTON, SCHEMA_PHYSX),
}

NEWTON_DEFAULT_ARMATURE = 0.0
"""The armature Newton applies to a joint that authors none.

``NewtonConfig.armature`` in ``isaacsim.physics.newton``, copied onto
``newton.ModelBuilder.default_joint_cfg.armature`` in ``NewtonStage`` before the
stage is parsed.  It is zero, so a joint with no authored armature adds no
rotor inertia under Newton, the same as under PhysX.

This value is a copy of one this extension does not own, and a copy can silently
go stale, so ``TestTheNewtonDefaultIsStillNewtons`` pins it against the config it
mirrors."""


@dataclass(frozen=True)
class JointParamSpec:
    """One advanced joint parameter and the schemas that carry it."""

    key: str
    """Stable identifier used as the gain-table column key."""

    label: str
    """User-facing label for the column header and detail-panel field."""

    newton_attr: str
    """``newton:*`` attribute name on ``NewtonJointAPI``."""

    physx_attr: str
    """``physxJoint:*`` attribute name on ``PhysxJointAPI``."""

    mjc_attr: str | None = None
    """``mjc:*`` attribute name, or None when the MuJoCo resolver has no such key.

    None for the velocity limit, which ``SchemaResolverMjc`` does not declare, so
    ``mjc:*`` stays out of the chain even under the MuJoCo solver."""

    newton_reads_physx: bool = True
    """Whether the Newton backend falls back to :attr:`physx_attr`.

    False for joint friction: ``SchemaResolverPhysx`` declares no ``friction``
    key, so ``physxJoint:jointFriction`` is never read under Newton."""

    unauthored_sentinel: float | None = None
    """Resolved value that means "no limit", such as an infinite velocity limit.

    Newton's importer maps this to the engine's own unlimited default *after*
    resolution, so an authored sentinel wins the chain rather than falling
    through to the next schema."""

    newton_default: float = 0.0
    """Value the Newton backend simulates when nothing in its chain is authored.

    Newton resolves through ``HasAuthoredValue``, so the ``newton:*`` schema
    fallback never applies and this is the ``ModelBuilder`` default instead --
    which for armature is :data:`NEWTON_DEFAULT_ARMATURE` (zero)."""

    physx_default: float = 0.0
    """Value PhysX simulates when nothing in its chain is authored.

    The PhysX default: zero for armature and friction,
    ``inf`` for the velocity limit."""

    def engine_default(self, backend: str) -> float | None:
        """Return the value ``backend`` simulates when nothing is authored.

        This is what an unauthored parameter is worth in the running simulation,
        which is the only honest thing to show for a cell nothing has been
        authored into.  Zero is that value for armature and friction under both
        backends, but not for the velocity limit under either.

        Args:
            backend: The active backend label.

        Returns:
            The engine's own default, ``math.inf`` when the engine enforces no
            limit, or None when ``backend`` is not one of
            :data:`SUPPORTED_BACKENDS` and therefore has no known default.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_setup.gain_tuner import joint_param_spec

            >>> joint_param_spec("armature").engine_default("NewtonAPI")
            0.0
        """
        if newton_backend_selected(backend):
            return self.newton_default
        if str(backend) == BACKEND_PHYSX:
            return self.physx_default
        return None

    def attr_for_schema(self, schema: str, drive_axis: str | None = None) -> str | None:
        """Return the attribute name this parameter uses on ``schema``.

        Args:
            schema: One of :data:`SCHEMA_NEWTON`, :data:`SCHEMA_MJC`,
                :data:`SCHEMA_PHYSX`.

        Returns:
            The attribute name, or None when the parameter does not exist on that
            schema.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_setup.gain_tuner import SCHEMA_MJC, joint_param_spec

            >>> joint_param_spec("joint_friction").attr_for_schema(SCHEMA_MJC)
            'mjc:frictionloss'
        """
        if schema == SCHEMA_PHYSX_AXIS:
            attrs = self.axis_attrs(drive_axis)
            return attrs[0] if attrs else None
        if schema == SCHEMA_NEWTON:
            return self.newton_attr
        if schema == SCHEMA_PHYSX:
            return self.physx_attr
        if schema == SCHEMA_MJC:
            return self.mjc_attr
        return None

    def axis_attrs(self, drive_axis: str | None) -> tuple[str, ...]:
        """Return attributes edited together on a supported joint-axis instance."""
        if drive_axis not in (*PHYSX_ROTATIONAL_AXES, "angular", "linear"):
            return ()
        suffixes = {
            "armature": ("armature",),
            "joint_friction": ("staticFrictionEffort", "dynamicFrictionEffort"),
            "max_joint_velocity": ("maxJointVelocity",),
        }.get(self.key, ())
        return tuple(f"physxJointAxis:{drive_axis}:{suffix}" for suffix in suffixes)

    @property
    def schemas(self) -> tuple[str, ...]:
        """Every schema this parameter exists on, in resolver order."""
        return tuple(s for s in (SCHEMA_NEWTON, SCHEMA_MJC, SCHEMA_PHYSX) if self.attr_for_schema(s) is not None)


JOINT_PARAM_SPECS: tuple[JointParamSpec, ...] = (
    JointParamSpec(
        "armature",
        "Armature",
        "newton:armature",
        "physxJoint:armature",
        mjc_attr="mjc:armature",
        newton_default=NEWTON_DEFAULT_ARMATURE,
    ),
    JointParamSpec(
        "joint_friction",
        "Joint Friction",
        "newton:friction",
        "physxJoint:jointFriction",
        mjc_attr="mjc:frictionloss",
        newton_reads_physx=False,
    ),
    JointParamSpec(
        "max_joint_velocity",
        "Max Joint Velocity",
        "newton:velocityLimit",
        "physxJoint:maxJointVelocity",
        unauthored_sentinel=math.inf,
        newton_default=math.inf,
        physx_default=math.inf,
    ),
)
"""The advanced parameters shared by single-axis joints or authored per D6 axis."""


def joint_param_spec(key: str) -> JointParamSpec | None:
    """Return the spec registered under ``key``, or None when unknown.

    Args:
        key: The :attr:`JointParamSpec.key` to look up.

    Returns:
        The matching spec, or None.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_setup.gain_tuner import joint_param_spec

        >>> joint_param_spec("armature").newton_attr
        'newton:armature'
    """
    for spec in JOINT_PARAM_SPECS:
        if spec.key == key:
            return spec
    return None


def newton_backend_selected(backend: str) -> bool:
    """Return whether ``backend`` names the Newton backend.

    Args:
        backend: A backend label such as ``"PhysX"`` or ``"NewtonAPI"``.

    Returns:
        True for :data:`BACKEND_NEWTON`, False otherwise.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_setup.gain_tuner import newton_backend_selected

        >>> newton_backend_selected("NewtonAPI")
        True
    """
    return str(backend) == BACKEND_NEWTON


def backend_supported(backend: str) -> bool:
    """Return whether ``backend`` is a backend whose joint schema is known.

    The simulation manager reports ``remotesim`` alongside ``physx`` and
    ``newton``, and a failed engine query reports nothing at all.  Neither has a
    joint schema this module can read or write, so callers must check this before
    authoring anything and disable the edit when it is False.

    Args:
        backend: The active backend label.

    Returns:
        True for :data:`SUPPORTED_BACKENDS`, False for anything else including
        the empty string.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_setup.gain_tuner import backend_supported

        >>> backend_supported("remotesim")
        False
    """
    return str(backend) in SUPPORTED_BACKENDS


def backend_display_label(backend: str) -> str:
    """Return the user-facing name for ``backend``.

    Args:
        backend: The active backend label.

    Returns:
        The name from :data:`BACKEND_DISPLAY_LABELS`, or ``"the active physics
        engine"`` for a backend with no known name, which reads correctly in a
        sentence where a made-up product name would not.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_setup.gain_tuner import backend_display_label

        >>> backend_display_label("NewtonAPI")
        'Newton'
    """
    return BACKEND_DISPLAY_LABELS.get(str(backend), "the active physics engine")


def backend_reads_usd_while_playing(backend: str) -> bool:
    """Return whether ``backend`` picks up a joint-param edit made mid-run.

    Preserve the existing PhysX live-update policy and Newton replay policy.
    Single-axis armature and velocity writes, including their axis compatibility
    mirror, are covered by TestLiveUsdWriteReachesTheEngine on Kit PhysX 110.4.4.
    Raw shared armature attributes alone are not consumed by that release.
    D6 live updates and standalone OVPhysX 0.7 still require runtime validation.

    Callers authoring one of the advanced joint params while playing should say
    that the value will not take effect until a replay when this is False.  It
    describes only the USD-write path: the tensor views stay live under both
    backends.

    Args:
        backend: The active backend label.

    Returns:
        True under PhysX, False under Newton and under any backend whose
        behaviour is unknown, so an unrecognized engine is warned about rather
        than assumed to be live.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_setup.gain_tuner import backend_reads_usd_while_playing

        >>> backend_reads_usd_while_playing("NewtonAPI")
        False
    """
    return str(backend) == BACKEND_PHYSX


def backend_write_schema(backend: str, drive_axis: str | None = None) -> str | None:
    """Return the shared single-axis or supported PhysX D6 edit schema.

    Args:
        backend: Active engine label.
        drive_axis: D6 axis token; None (or angular/linear) for single-axis joints.

    Returns:
        A schema token, or None for an unsupported engine or D6 axis.
    """
    if drive_axis not in (None, "", "angular", "linear"):
        return SCHEMA_PHYSX_AXIS if str(backend) == BACKEND_PHYSX and drive_axis in PHYSX_ROTATIONAL_AXES else None
    return SCHEMA_NEWTON if backend_supported(backend) else None


def other_backend(backend: str) -> str | None:
    """Return the backend that is not ``backend``.

    Args:
        backend: The active backend label.

    Returns:
        :data:`BACKEND_PHYSX` under Newton, :data:`BACKEND_NEWTON` under PhysX,
        and None for an unsupported backend, which has no opposite to copy to.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_setup.gain_tuner import other_backend

        >>> other_backend("NewtonAPI")
        'PhysX'
    """
    if newton_backend_selected(backend):
        return BACKEND_PHYSX
    if str(backend) == BACKEND_PHYSX:
        return BACKEND_NEWTON
    return None


def resolver_chain(backend: str, solver: str = "", drive_axis: str | None = None) -> tuple[str, ...] | None:
    """Return the schema-resolver order the active backend uses.

    Args:
        backend: The active backend label.
        solver: The running Newton solver token (``"mujoco"``, ``"xpbd"``,
            ``"vbd"``).  Ignored under PhysX.

        drive_axis: Optional D6 axis token; None for a single-axis joint.

    Returns:
        The resolver tokens in priority order, or None when the chain cannot be
        determined -- either the backend is Newton and the solver is unknown (the
        MuJoCo chain differs from the XPBD / VBD one), or the backend is not one
        of :data:`SUPPORTED_BACKENDS` and reads no schema this module knows.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_setup.gain_tuner import resolver_chain

        >>> resolver_chain("NewtonAPI", "mujoco")
        ('newton', 'mjc', 'physx')
        >>> resolver_chain("NewtonAPI", "") is None
        True
    """
    if drive_axis not in (None, "", "angular", "linear"):
        return (SCHEMA_PHYSX_AXIS,) if backend_write_schema(backend, drive_axis) == SCHEMA_PHYSX_AXIS else None
    if newton_backend_selected(backend):
        return _NEWTON_SOLVER_CHAINS.get(str(solver).strip().lower())
    if str(backend) == BACKEND_PHYSX:
        return (SCHEMA_PHYSX, SCHEMA_NEWTON)
    return None


def _filter_chain(spec: JointParamSpec, chain: tuple[str, ...], drive_axis: str | None = None) -> tuple[str, ...]:
    """Drop the schemas of ``chain`` that do not carry ``spec``."""
    order: list[str] = []
    for schema in chain:
        if spec.attr_for_schema(schema, drive_axis) is None:
            continue
        # Legacy friction is a coefficient, never a friction-effort fallback.
        if schema == SCHEMA_PHYSX and not spec.newton_reads_physx:
            continue
        order.append(schema)
    return tuple(order)


def param_resolver_chain(
    spec: JointParamSpec, backend: str, solver: str = "", drive_axis: str | None = None
) -> tuple[str, ...] | None:
    """Return the resolver order for one parameter, dropping schemas that lack it.

    Args:
        spec: The parameter whose chain is wanted.
        backend: The active backend label.
        solver: The running Newton solver token.  Ignored under PhysX.

        drive_axis: Optional D6 axis token; None for a single-axis joint.

    Returns:
        The resolver tokens that actually carry this parameter, in priority order,
        or None when the chain cannot be determined. Joint friction effort
        excludes legacy coefficients; the velocity limit drops :data:`SCHEMA_MJC`.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_setup.gain_tuner import joint_param_spec, param_resolver_chain

        >>> param_resolver_chain(joint_param_spec("joint_friction"), "NewtonAPI", "xpbd")
        ('newton',)
    """
    chain = resolver_chain(backend, solver, drive_axis)
    if chain is None:
        return None
    return _filter_chain(spec, chain, drive_axis)


def candidate_param_chains(
    spec: JointParamSpec, backend: str, solver: str = "", drive_axis: str | None = None
) -> tuple[tuple[str, ...], ...]:
    """Return every resolver order the parameter could be resolved through.

    One entry when the chain is known, and one per possible Newton solver when it
    is not.  Callers use this to separate what is uncertain (which of several
    chains applies) from what is certain regardless (their common prefix, and the
    schemas no candidate reads at all).

    Args:
        spec: The parameter whose chains are wanted.
        backend: The active backend label.
        solver: The running Newton solver token.

        drive_axis: Optional D6 axis token; None for a single-axis joint.

    Returns:
        The candidate resolver orders, deduplicated, in solver-registry order.
        Empty for a backend outside :data:`SUPPORTED_BACKENDS`, which reads no
        candidate chain at all rather than an uncertain one.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_setup.gain_tuner import candidate_param_chains, joint_param_spec

        >>> candidate_param_chains(joint_param_spec("armature"), "NewtonAPI", "")
        (('newton', 'mjc', 'physx'), ('newton', 'physx'))
    """
    known = param_resolver_chain(spec, backend, solver, drive_axis)
    if known is not None:
        return (known,)
    newton_active = newton_backend_selected(backend)
    if not newton_active or drive_axis not in (None, "", "angular", "linear"):
        return ()
    candidates: list[tuple[str, ...]] = []
    for solver_token in NEWTON_SOLVER_TYPES:
        chain = _filter_chain(spec, _NEWTON_SOLVER_CHAINS[solver_token])
        if chain not in candidates:
            candidates.append(chain)
    return tuple(candidates)


def _common_prefix(chains: tuple[tuple[str, ...], ...]) -> tuple[str, ...]:
    """Return the leading schemas every chain in ``chains`` agrees on."""
    if not chains:
        return ()
    prefix: list[str] = []
    for schemas in zip(*chains):
        if len(set(schemas)) != 1:
            break
        prefix.append(schemas[0])
    return tuple(prefix)


@dataclass(frozen=True)
class JointParamResolution:
    """Resolved advanced parameter, including authored legacy data and axis identity.

    Legacy opinions can be reported without treating them as independently
    tuned values for the two engines."""

    spec: JointParamSpec
    """The parameter this resolution describes."""

    backend: str
    """The backend label the chain was built for."""

    solver: str
    """The Newton solver token the chain was built for (empty under PhysX)."""

    chain: tuple[str, ...]
    """Resolver order actually consulted.

    The parameter's full resolver order when the solver is known.  When it is not,
    the leading schemas every possible Newton chain agrees on -- ``newton:*`` is
    first under every solver, so an authored ``newton:*`` value wins no matter
    which solver is running, and only what lies past the prefix is uncertain."""

    candidate_chains: tuple
    """Every resolver order the parameter could be resolved through: one entry when
    the solver is known, one per possible solver when it is not."""

    chain_complete: bool
    """True when :attr:`chain` is the parameter's full resolver order, i.e. the
    running solver is known."""

    authored: dict
    """Map of resolver token -> explicitly authored value (None when unauthored),
    for every schema the parameter exists on."""

    effective_schema: str | None
    """Resolver token that supplied the winning authored value, or None when
    nothing in the consulted chain is authored."""

    effective_value: float | None
    """The value the active backend consumes, or None when nothing in the consulted
    chain is authored or the resolved value is the "no limit" sentinel.
    Distinguish those with :attr:`determined` and :attr:`unlimited`."""

    unlimited: bool
    """True when the chain resolved to the "no limit" sentinel, so the engine
    applies its own unlimited default instead of a limit."""

    drive_axis: str | None = None
    """D6 axis identity, retained through read, display and write operations."""

    unsupported_reason: str = ""
    """Why this parameter cannot be represented or edited for this joint/axis."""

    def attr_name(self, schema: str) -> str | None:
        """Return an attribute name including the D6 instance when applicable."""
        return self.spec.attr_for_schema(schema, self.drive_axis)

    @property
    def determined(self) -> bool:
        """True when the effective value follows from what is known.

        False only when the running solver is unknown *and* the answer depends on
        it: with nothing authored on the schemas every candidate chain agrees on,
        which of the remaining schemas is read is a function of the solver."""
        return not self.unsupported_reason and (self.chain_complete or self.effective_schema is not None)

    @property
    def newton_value(self) -> float | None:
        """The value authored on ``newton:*``, or None when unauthored."""
        return self.authored.get(SCHEMA_NEWTON)

    @property
    def physx_value(self) -> float | None:
        """The value authored on ``physxJoint:*``, or None when unauthored."""
        return self.authored.get(SCHEMA_PHYSX)

    @property
    def mjc_value(self) -> float | None:
        """The value authored on ``mjc:*``, or None when unauthored / absent."""
        return self.authored.get(SCHEMA_MJC)

    @property
    def backend_supported(self) -> bool:
        """True when the backend's joint schema is known, so an edit can land."""
        return backend_supported(self.backend)

    @property
    def engine_default(self) -> float | None:
        """The value the backend simulates with nothing authored.

        ``math.inf`` means the engine enforces no limit; None means the backend is
        unsupported, so its default is unknown."""
        return self.spec.engine_default(self.backend)

    @property
    def backend_label(self) -> str:
        """The active backend's user-facing name, e.g. ``"Newton"``."""
        return backend_display_label(self.backend)

    @property
    def write_schema(self) -> str | None:
        """Resolver token an edit is authored on (never :data:`SCHEMA_MJC`).

        None when the backend is unsupported and no edit can be authored."""
        return None if self.unsupported_reason else backend_write_schema(self.backend, self.drive_axis)

    @property
    def write_attr(self) -> str | None:
        """Attribute name an edit is authored to, or None when there is none."""
        schema = self.write_schema
        return None if schema is None else self.attr_name(schema)

    @property
    def other_schema(self) -> str | None:
        """Resolver token of the backend that is not active, or None."""
        other = other_backend(self.backend)
        return None if other is None else backend_write_schema(other, self.drive_axis)

    @property
    def other_value(self) -> float | None:
        """The other backend's authored value, or None when unauthored."""
        schema = self.other_schema
        return None if schema is None else self.authored.get(schema)

    @property
    def copy_value(self) -> float | None:
        """Return the resolved value, including infinity, for compatibility.

        The cross-backend copy operation itself is retired; this property does
        not authorize converting legacy coefficients to friction efforts."""
        if self.unlimited:
            return math.inf
        return self.effective_value

    @property
    def other_effective_value(self) -> float | None:
        """Return the other engine's shared authored value or known default.

        D6 axes have no equivalent joint-level Newton value."""
        other = other_backend(self.backend)
        if other is None:
            return None
        authored = self.other_value
        return authored if authored is not None else self.spec.engine_default(other)

    @property
    def other_backend_agrees(self) -> bool:
        """True when the other backend already simulates :attr:`copy_value`.

        NaN never agrees with itself, so it is reported as a difference no more than
        :attr:`backends_diverge` does.
        """
        value = self.copy_value
        other = self.other_effective_value
        if value is None or other is None:
            return False
        if math.isnan(value) or math.isnan(other):
            return False
        return value == other

    @property
    def backends_diverge(self) -> bool:
        """Compatibility property: legacy/shared differences are not independent backend tuning."""
        return False

    @property
    def resolved_from_fallback_schema(self) -> bool:
        """True when the value in effect comes from a schema an edit would not write.

        The active backend authors :attr:`write_schema` but resolves through a
        chain, so a joint that authors only the *other* backend's half is
        simulated from it -- Newton reading ``physxJoint:armature`` because
        ``newton:armature`` is unauthored.  Nothing about the number says so, and
        the first edit moves the value onto :attr:`write_schema`, which then wins
        the chain, so this is the case most worth stating.
        """
        schema = self.write_schema
        if schema is None or self.effective_schema is None:
            return False
        return self.effective_schema != schema

    @property
    def unread_schemas(self) -> tuple[str, ...]:
        """Schemas holding an authored value that no candidate chain ever reads.

        Under Newton this is where a PhysX-only friction value shows up: it is
        authored, it is in no chain under any solver, and nothing simulates it.
        Reported only for schemas every candidate rules out, so an unknown solver
        never turns a merely-uncertain value into an ignored one.
        """
        readable = {schema for chain in self.candidate_chains for schema in chain}
        return tuple(s for s, v in self.authored.items() if v is not None and s not in readable)

    @property
    def shadowed_schemas(self) -> tuple[str, ...]:
        """Schemas in the chain whose authored value a higher-priority one wins over."""
        if self.effective_schema is None or self.effective_schema not in self.chain:
            return ()
        winner = self.chain.index(self.effective_schema)
        return tuple(s for i, s in enumerate(self.chain) if i > winner and self.authored.get(s) is not None)

    @property
    def any_authored(self) -> bool:
        """True when at least one schema carries an authored value."""
        return any(v is not None for v in self.authored.values())


def _attr(joint: object, name: str) -> Usd.Attribute | None:
    """Return a valid attribute of ``joint`` by name, or None."""
    if not name:
        return None
    try:
        attr = joint.GetAttribute(name)
    except _USD_ACCESS_ERRORS:
        return None
    return attr if (attr is not None and attr.IsValid()) else None


def _authored_value(attr: Usd.Attribute | None) -> float | None:
    """Return an attribute's explicitly authored float value, or None."""
    if attr is None:
        return None
    try:
        if not attr.HasAuthoredValue():
            return None
        value = attr.Get()
    except _USD_ACCESS_ERRORS:
        return None
    if value is None:
        return None
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _has_authored_value(attr: Usd.Attribute | None) -> bool:
    """Return whether ``attr`` exists and carries an explicitly authored value."""
    if attr is None:
        return False
    try:
        return bool(attr.HasAuthoredValue())
    except _USD_ACCESS_ERRORS:
        return False


def joint_param_attrs(
    joint: object, spec: JointParamSpec, drive_axis: str | None = None
) -> tuple[Usd.Attribute | None, Usd.Attribute | None]:
    """Return shared and PhysX attributes without applying schemas.

    Args:
        joint: Joint prim.
        spec: Advanced parameter descriptor.
        drive_axis: Optional rotational D6 axis; its primary attribute replaces
            the legacy PhysX attribute in the returned pair.

    Returns:
        The shared attribute and per-axis (or legacy) attribute, each possibly None."""
    axis_attr = _attr(joint, spec.attr_for_schema(SCHEMA_PHYSX_AXIS, drive_axis))
    return _attr(joint, spec.newton_attr), axis_attr if axis_attr is not None else _attr(joint, spec.physx_attr)


def authored_joint_param_attrs(
    joint: object, spec: JointParamSpec
) -> tuple[Usd.Attribute | None, Usd.Attribute | None]:
    """Return the ``(newton_attr, physx_attr)`` entries carrying an authored value.

    Applying either API schema makes all of its attributes resolvable at their
    schema fallbacks, so "the attribute exists" says nothing about whether anyone
    set it.  Callers that persist opinions must use this rather than
    :func:`joint_param_attrs`, or they will write fallbacks such as an infinite
    velocity limit into the asset as though the user had chosen them.

    Args:
        joint: The joint prim.
        spec: The parameter to resolve.

    Returns:
        The Newton and PhysX attributes, each None unless it has an explicitly
        authored value.

    Example:

    .. code-block:: python

        >>> from pxr import Usd, UsdPhysics

        >>> stage = Usd.Stage.CreateInMemory()
        >>> joint = UsdPhysics.RevoluteJoint.Define(stage, "/Hinge").GetPrim()
        >>> from pxr import PhysxSchema

        >>> attr = PhysxSchema.PhysxJointAPI.Apply(joint).CreateArmatureAttr(0.75)
        >>> from isaacsim.robot_setup.gain_tuner import authored_joint_param_attrs, joint_param_spec

        >>> newton_attr, physx_attr = authored_joint_param_attrs(joint, joint_param_spec("armature"))
        >>> newton_attr is None, physx_attr.Get()
        (True, 0.75)
    """
    return tuple(  # type: ignore[return-value]
        attr if _has_authored_value(attr) else None for attr in joint_param_attrs(joint, spec)
    )


def authored_joint_param_values(joint: object, spec: JointParamSpec, drive_axis: str | None = None) -> dict:
    """Read authored opinions, including legacy data whose API is unregistered.

    Args:
        joint: Joint prim to inspect without modifying it.
        spec: Advanced parameter descriptor.
        drive_axis: Axis instance token, including angular or linear for single-axis joints.

    Returns:
        Schema tokens mapped to authored values or None when unauthored. Axis
        schema fallbacks are not included as authored values.

    Example:

    .. code-block:: python

        >>> from pxr import Usd, UsdPhysics

        >>> stage = Usd.Stage.CreateInMemory()
        >>> joint = UsdPhysics.RevoluteJoint.Define(stage, "/Hinge").GetPrim()
        >>> from pxr import PhysxSchema

        >>> attr = PhysxSchema.PhysxJointAPI.Apply(joint).CreateArmatureAttr(0.75)
        >>> from isaacsim.robot_setup.gain_tuner import authored_joint_param_values, joint_param_spec

        >>> authored_joint_param_values(joint, joint_param_spec("armature"))["physx"]
        0.75
    """
    schemas = spec.schemas + ((SCHEMA_PHYSX_AXIS,) if spec.axis_attrs(drive_axis) else ())
    return {schema: _authored_value(_attr(joint, spec.attr_for_schema(schema, drive_axis))) for schema in schemas}


def joint_param_axis(joint: object, drive_axis: str | None = None) -> str | None:
    """Return the axis instance used for a single-axis joint or selected D6 DOF.

    Args:
        joint: Joint prim whose type determines a single-axis instance.
        drive_axis: Selected D6 degree of freedom, such as rotX.

    Returns:
        Angular for a revolute joint, linear for a prismatic joint, or the
        supplied drive_axis for other joints. None when no axis is known.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_setup.gain_tuner import joint_param_axis

        >>> joint_param_axis(revolute_joint)  # doctest: +NO_CHECK
        'angular'
    """
    try:
        if joint.IsA(UsdPhysics.RevoluteJoint):
            return "angular"
        if joint.IsA(UsdPhysics.PrismaticJoint):
            return "linear"
    except _USD_ACCESS_ERRORS:
        pass
    return drive_axis


def joint_param_support_reason(joint: object, backend: str, drive_axis: str | None = None) -> str:
    """Explain a joint/axis combination that cannot be tuned with these schemas.

    Args:
        joint: Joint prim to inspect.
        backend: Active backend label, PhysX or NewtonAPI.
        drive_axis: Single-axis instance or selected D6 axis token.

    Returns:
        An explanation for unsupported D6 combinations, or an empty string
        when the joint and axis combination is supported. This does not validate
        backend availability or parameter-specific restrictions.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_setup.gain_tuner import joint_param_support_reason

        >>> joint_param_support_reason(d6_joint, "PhysX", "rotX")  # doctest: +NO_CHECK
        ''
    """
    try:
        multi_axis = joint.GetTypeName() == "PhysicsJoint"
    except _USD_ACCESS_ERRORS:
        multi_axis = False
    if not multi_axis and drive_axis in (None, "", "angular", "linear"):
        return ""
    if str(backend) != BACKEND_PHYSX:
        return "Advanced parameters for D6 joints are supported here only under PhysX."
    if drive_axis not in PHYSX_ROTATIONAL_AXES:
        return "Advanced D6 parameters require a supported rotational axis (rotX, rotY or rotZ)."
    return ""


def _axis_friction_differs(joint: object, axis: str | None) -> bool:
    """Return whether the PhysX axis has distinct static and dynamic efforts."""
    spec = joint_param_spec("joint_friction")
    names = spec.axis_attrs(axis)
    if not names:
        return False
    efforts = tuple(_authored_value(_attr(joint, name)) or 0.0 for name in names)
    return efforts[0] != efforts[1]


def resolve_joint_param(
    joint: object,
    spec: JointParamSpec,
    backend: str,
    solver: str = "",
    drive_axis: str | None = None,
) -> JointParamResolution:
    """Resolve a parameter the way the active backend and solver resolve it.

    Walks :func:`param_resolver_chain` and takes the first *explicitly authored*
    value, matching Newton's ``SchemaResolverManager``.  A resolved
    :attr:`JointParamSpec.unauthored_sentinel` means "no limit" and wins the
    chain, because Newton's importer maps it to the engine's own unlimited
    default rather than continuing down the chain.

    An unknown Newton solver narrows the walk to the schemas every possible chain
    agrees on rather than guessing one: ``newton:*`` leads under every solver, so
    a value authored there is in effect whichever solver is running.  Only when
    nothing is authored that far does the answer depend on the solver, and the
    result is then reported as undetermined.

    Args:
        joint: The joint prim.
        spec: The parameter to resolve.
        backend: The active backend label (``"PhysX"`` / ``"NewtonAPI"``).
        solver: The running Newton solver token.  Ignored under PhysX.

        drive_axis: Optional D6 axis token; None for a single-axis joint.

    Returns:
        A :class:`JointParamResolution` carrying every schema's authored opinion
        and the one in effect.

    Example:

    .. code-block:: python

        >>> from pxr import Usd, UsdPhysics

        >>> stage = Usd.Stage.CreateInMemory()
        >>> joint = UsdPhysics.RevoluteJoint.Define(stage, "/Hinge").GetPrim()
        >>> from pxr import PhysxSchema

        >>> attr = PhysxSchema.PhysxJointAPI.Apply(joint).CreateArmatureAttr(0.75)
        >>> from isaacsim.robot_setup.gain_tuner import joint_param_spec, resolve_joint_param

        >>> spec = joint_param_spec("armature")
        >>> resolution = resolve_joint_param(joint, spec, "PhysX")
        >>> resolution.effective_value
        0.75
    """
    drive_axis = joint_param_axis(joint, drive_axis)
    authored = authored_joint_param_values(joint, spec, drive_axis)
    reason = joint_param_support_reason(joint, backend, drive_axis)
    if not reason and str(backend) == BACKEND_PHYSX and spec.key == "joint_friction":
        if _axis_friction_differs(joint, drive_axis):
            reason = "Static and dynamic friction efforts differ. Edit them separately in Properties."
    candidates = () if reason else candidate_param_chains(spec, backend, solver, drive_axis)
    if drive_axis in ("angular", "linear"):
        axis_value = authored.get(SCHEMA_PHYSX_AXIS)
        shared_value = authored.get(SCHEMA_NEWTON)
        legacy_value = authored.get(SCHEMA_PHYSX)
        if (
            axis_value is not None
            and axis_value == shared_value
            and (
                str(backend) != BACKEND_PHYSX
                or not spec.newton_reads_physx
                or legacy_value is None
                or legacy_value == shared_value
            )
        ):
            # Hide an equal mirror only if doing so cannot expose a different
            # legacy value; the runtime gives authored axis values priority.
            authored.pop(SCHEMA_PHYSX_AXIS)
        elif str(backend) == BACKEND_PHYSX and axis_value is not None and not reason:
            candidates = tuple((SCHEMA_PHYSX_AXIS, *chain) for chain in candidates)
    chain_complete = len(candidates) == 1
    chain = candidates[0] if chain_complete else _common_prefix(candidates)
    effective_schema: str | None = None
    effective_value: float | None = None
    unlimited = False
    for schema in chain:
        value = authored.get(schema)
        if value is None:
            continue
        effective_schema = schema
        if spec.unauthored_sentinel is not None and value == spec.unauthored_sentinel:
            unlimited = True
        else:
            effective_value = value
        break
    return JointParamResolution(
        spec=spec,
        backend=str(backend),
        solver=str(solver),
        chain=chain,
        candidate_chains=candidates,
        chain_complete=chain_complete,
        authored=authored,
        effective_schema=effective_schema,
        effective_value=effective_value,
        unlimited=unlimited,
        drive_axis=drive_axis,
        unsupported_reason=reason,
    )


def resolve_joint_params(
    joint: object, backend: str, solver: str = "", drive_axis: str | None = None
) -> list[JointParamResolution]:
    """Resolve every advanced joint parameter for a joint.

    Args:
        joint: The joint prim.
        backend: The active backend label.
        solver: The running Newton solver token.

        drive_axis: Optional D6 axis token; None for a single-axis joint.

    Returns:
        One :class:`JointParamResolution` per :data:`JOINT_PARAM_SPECS` entry, in
        registry order.

    Example:

    .. code-block:: python

        >>> from pxr import Usd, UsdPhysics

        >>> stage = Usd.Stage.CreateInMemory()
        >>> joint = UsdPhysics.RevoluteJoint.Define(stage, "/Hinge").GetPrim()
        >>> from isaacsim.robot_setup.gain_tuner import resolve_joint_params

        >>> [result.spec.key for result in resolve_joint_params(joint, "PhysX")]
        ['armature', 'joint_friction', 'max_joint_velocity']
    """
    return [resolve_joint_param(joint, spec, backend, solver, drive_axis) for spec in JOINT_PARAM_SPECS]


def diverging_joint_params(joint: object, backend: str, solver: str = "") -> list[JointParamResolution]:
    """Compatibility scan returning no independent backend parameter differences.

    Use resolve_joint_params to inspect preserved legacy and shared opinions."""
    return [r for r in resolve_joint_params(joint, backend, solver) if r.backends_diverge]


def _apply_api(joint: object, schema_name: str, instance: str | None = None) -> bool:
    """Apply a registered single- or multiple-apply API when absent."""
    args = (schema_name, instance) if instance is not None else (schema_name,)
    try:
        if joint.HasAPI(*args):
            return True
        return bool(joint.ApplyAPI(*args))
    except _USD_ACCESS_ERRORS:
        return False


def _create_attr(joint: object, name: str) -> Usd.Attribute | None:
    """Return ``name`` on ``joint``, creating it as a float when missing."""
    attr = _attr(joint, name)
    if attr is not None:
        return attr
    try:
        created = joint.CreateAttribute(name, Sdf.ValueTypeNames.Float)
    except _USD_ACCESS_ERRORS:
        return None
    return created if (created is not None and created.IsValid()) else None


def author_joint_param(
    joint: object,
    spec: JointParamSpec,
    value: float,
    backend: str,
    drive_axis: str | None = None,
) -> Usd.Attribute | None:
    """Author shared single-axis data or a supported rotational D6 parameter.

    Single-axis edits also keep a PhysX axis compatibility mirror, required by
    Kit 110.4 for armature and friction effort. Both static and dynamic effort
    are set by the friction field. Existing
    unequal PhysX efforts are left untouched; Newton edits can still update the
    shared friction value independently.
    Legacy coefficients, unrelated axes and passive damping are never changed.

    Args:
        joint: Joint prim to edit.
        spec: Parameter descriptor.
        value: Value in schema storage units.
        backend: Active engine label.
        drive_axis: D6 axis token, or None for a single-axis joint.

    Returns:
        The primary authored attribute, or None when unsupported or unavailable.
    """
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    resolution = resolve_joint_param(joint, spec, backend, drive_axis=drive_axis)
    schema = resolution.write_schema
    if schema is None:
        return None
    axis = resolution.drive_axis
    names = spec.axis_attrs(axis) if schema == SCHEMA_PHYSX_AXIS else (spec.attr_for_schema(schema),)
    instance = axis if schema == SCHEMA_PHYSX_AXIS else None
    if not _apply_api(joint, SCHEMA_JOINT_APIS[schema], instance):
        return None
    writes = [(name, value) for name in names]
    if schema == SCHEMA_NEWTON and axis in ("angular", "linear"):
        # Kit 110.4 consumes armature/friction effort through the axis API,
        # while newer runtimes consume the shared attributes. Keep both current
        # without authoring deprecated PhysxJointAPI data. Applying the axis API
        # mirrors preserve the authored settings that Kit currently consumes.
        had_axis_api = joint.HasAPI(PHYSX_JOINT_AXIS_API, axis)
        if not _apply_api(joint, PHYSX_JOINT_AXIS_API, axis):
            return None
        if not had_axis_api:
            for other_spec in JOINT_PARAM_SPECS:
                # Kit gives authored legacy armature/velocity priority over
                # shared values. Preserve that priority for untouched settings.
                previous = None
                if other_spec.newton_reads_physx and joint.HasAPI(PHYSX_JOINT_API):
                    previous = _authored_value(_attr(joint, other_spec.physx_attr))
                if previous is None:
                    previous = _authored_value(_attr(joint, other_spec.newton_attr))
                if previous is not None:
                    writes.extend((name, previous) for name in other_spec.axis_attrs(axis))
        # Newton consumes the shared friction value independently. A shared
        # edit must not collapse distinct PhysX static/dynamic efforts.
        if not (spec.key == "joint_friction" and _axis_friction_differs(joint, axis)):
            writes.extend((name, value) for name in spec.axis_attrs(axis))
    attrs = [(_create_attr(joint, name), val) for name, val in dict(writes).items()]
    if not attrs or any(attr is None for attr, _ in attrs):
        return None
    try:
        primary_attr = attrs[0][0]
        # PhysX processes each friction property separately. A ChangeBlock can
        # reorder notices, exposing dynamic > static even for an equal pair.
        # Lower dynamic first on decreases; raise static first on increases.
        friction_names = joint_param_spec("joint_friction").axis_attrs(axis)
        if friction_names:
            static_name, dynamic_name = friction_names
            current_static = _authored_value(_attr(joint, static_name)) or 0.0
            static_target = dict(writes).get(static_name)
            if static_target is not None:
                first = dynamic_name if static_target < current_static else static_name
                attrs.sort(key=lambda item: item[0].GetName() != first)
        for attr, val in attrs:
            if not attr.Set(val):
                return None
    except _USD_ACCESS_ERRORS:
        return None
    return primary_attr


def copy_joint_param_to_backend(
    joint: object, spec: JointParamSpec, value: float, backend: str
) -> Usd.Attribute | None:
    """Compatibility no-op: single-axis parameters are shared by both engines.

    Copying legacy friction coefficients to shared friction efforts is not a
    conversion. D6 parameters require an explicit supported axis and cannot be
    copied onto a single joint-level Newton attribute.
    """
    return None
