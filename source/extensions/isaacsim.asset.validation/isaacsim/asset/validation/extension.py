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

"""Isaac Sim Asset Validation Extension.

Provisions the SimReady foundation validation tiers (via ``config/extension.toml``)
and registers their rules with the in-process Asset Validator registry. It also
registers validators that cannot live in the standalone tier wheels because they
depend on the live Isaac Sim / Kit PhysX runtime.
"""

from __future__ import annotations

import importlib
import sys

import carb
import omni.ext

_VALIDATION_MODULES = (
    "simready.foundation.tier_core.rules_and_reqs",
    "simready.foundation.tier_isaac.rules_and_reqs",
    "isaacsim.asset.validation.collision_validation",
)

#: Reload only the two tier packages whose validators are replayed below.
_EVICTED_MODULE_PREFIXES = ("simready.foundation.tier_core", "simready.foundation.tier_isaac")


def _get_local_registrations() -> list[tuple[type, str, object]]:
    """Collect current local checker objects, categories, and requirement contracts."""
    from simready.foundation.tier_core import requirements

    from .collision_validation import NonAdjacentCollisionMeshesDoNotClash
    from .sensor_rules import RULES_BY_REQUIREMENT_ID

    return [
        (NonAdjacentCollisionMeshesDoNotClash, "BaseArticulation", requirements.BaseArticulationRequirements.BA_002),
        *((rule, rule.CATEGORY, rule.REQUIREMENT) for rule in RULES_BY_REQUIREMENT_ID.values()),
    ]


def _has_prefix(module_name: str, prefixes: tuple[str, ...]) -> bool:
    """Check whether a module name matches any prefix, as itself or as a subpackage.

    Args:
        module_name: Fully qualified module name.
        prefixes: Module prefixes to match against.

    Returns:
        True when the module falls under one of the prefixes.
    """
    return any(module_name == prefix or module_name.startswith(f"{prefix}.") for prefix in prefixes)


def _should_drop(rule: type, local_modules: tuple[str, ...]) -> bool:
    """Identify tier or local registrations restored by this startup.

    Args:
        rule: Registered checker to inspect.
        local_modules: Modules defining the current local checker implementations.

    Returns:
        Whether this startup replaces the registration.
    """
    module_name = getattr(rule, "__module__", "") or ""
    return _has_prefix(module_name, _EVICTED_MODULE_PREFIXES) or module_name in local_modules


def _reset_replayed_registrations() -> None:
    """Clear this extension's registry entries so its registration can be replayed.

    Drops only entries that the replay is certain to register again, leaving
    registrations owned by other extensions untouched. A drop that fails is reported
    and skipped, so it costs one stale entry rather than the rest of the sweep.
    """
    from usd_validation_nvidia import (
        CategoryRuleRegistry,
        RequirementsRegistry,
        unregister_requirements,
        unregister_rule,
    )

    # Sensor checkers are generated in sibling implementation modules rather than
    # the import hub. Include their source modules so stale classes from a full
    # Kit reload are retired, while preserving other extensions' registrations.
    local_modules = tuple({rule.__module__ for rule, _, _ in _get_local_registrations()})

    # Evicted ahead of the sweeps, so that nothing is ever dropped while the module
    # that would restore it is still cached: these modules register purely as an
    # import side effect, and while they sit in `sys.modules` importing them again is
    # a no-op.
    for name in tuple(sys.modules):
        if _has_prefix(name, _EVICTED_MODULE_PREFIXES):
            del sys.modules[name]

    # The registries are cleared independently by `ValidationRulesRegistry.init()`,
    # which empties the category registry but leaves requirement bindings in place,
    # so each is swept here. Several tier modules declare requirements without
    # `override=True`, and a stale binding makes the re-import raise and abandon the
    # rest of that tier.
    for rule in RequirementsRegistry().rules:
        if _should_drop(rule, local_modules):
            try:
                unregister_requirements(rule)
            except Exception as exc:  # pragma: no cover - depends on tier availability
                carb.log_error(
                    f"[isaacsim.asset.validation] Could not drop requirement bindings for {rule.__name__}: {exc}"
                )

    # Re-importing produces new class objects, so leaving an earlier startup's
    # entries in place accumulates a second copy of every rule per enable, which
    # reports every finding twice.
    for rule in CategoryRuleRegistry().rules:
        if _should_drop(rule, local_modules):
            try:
                unregister_rule(rule)
            except Exception as exc:  # pragma: no cover - depends on tier availability
                carb.log_error(f"[isaacsim.asset.validation] Could not drop rule {rule.__name__}: {exc}")

    # `AssetFormatRegistry` is deliberately not swept: a tier module also registers an
    # asset format handler there, and the registry offers no way to enumerate its
    # entries without reaching into private state. A replay therefore leaves the
    # previous handler in place, which resolves the same format.


def _verify_registrations() -> None:
    """Report a registry that did not reach the expected state."""
    # Validation that runs with rules missing reports assets as clean without ever
    # checking them, so a partial registration has to be loud rather than silent.
    from usd_validation_nvidia import CategoryRuleRegistry

    # Check the tier and runtime implementation sources: a module that contributed nothing
    # failed to register, whatever categories it owns. Counting rules per category
    # instead would have to hardcode numbers that every tier update invalidates.
    registered = CategoryRuleRegistry().rules
    for module_name in _VALIDATION_MODULES:
        if not any(_has_prefix(getattr(rule, "__module__", "") or "", (module_name,)) for rule in registered):
            carb.log_error(
                f"[isaacsim.asset.validation] {module_name} registered no validation rules; "
                "the checks it owns will not run."
            )

    from .sensor_rules import RULES_BY_REQUIREMENT_ID

    missing = set(RULES_BY_REQUIREMENT_ID.values()) - set(registered)
    if missing:
        carb.log_error(f"[isaacsim.asset.validation] {len(missing)} sensor validation rules are not registered.")

    rules = CategoryRuleRegistry().get_rules("RobotCore")
    if not rules:
        carb.log_error("[isaacsim.asset.validation] No RobotCore rules registered; tier validation will not run.")
        return

    no_overrides = [rule for rule in rules if rule.__name__ == "NoOverrides"]
    if len(no_overrides) != 1 or not _has_prefix(no_overrides[0].__module__, ("simready.foundation",)):
        found = ", ".join(sorted(rule.__module__ for rule in no_overrides)) or "none"
        carb.log_error(f"[isaacsim.asset.validation] Expected one upstream RobotCore.NoOverrides, found: {found}.")


class IsaacSimAssetValidationExtension(omni.ext.IExt):
    """Isaac Sim Asset Validation Extension.

    Load SimReady foundation tier rules into the shared Asset Validator registry
    and register runtime-dependent validators that require Isaac Sim.
    """

    def on_startup(self, ext_id: str) -> None:
        """Initialize the extension on startup.

        Import the tier rules_and_reqs hubs after Kit adds the extension prebundle to
        ``sys.path``. Their decorators register the rules with the shared
        ``usd_validation_nvidia`` registry used by ``omni.asset_validator.core``.

        Args:
            ext_id: The extension identifier.
        """
        # The tiers register their rules when `usd_validation_nvidia` is imported,
        # which `omni.asset_validator.core` then undoes by clearing the registry in
        # its own `on_startup`; a declared dependency on it puts that clear before
        # this replay. One case stays out of reach: that extension also clears on
        # shutdown and its `init()` is cached, so re-enabling it leaves every rule
        # unregistered without this running again.
        try:
            _reset_replayed_registrations()
        except Exception as exc:  # pragma: no cover - depends on tier availability
            # Reached only when the sweep fails outright, since a single failed drop
            # is contained. Importing anyway: the sweep may already have dropped
            # registrations, and replaying is the only thing that restores them.
            # Returning here would leave the registry emptier than doing nothing.
            carb.log_error(f"[isaacsim.asset.validation] Could not reset validator registrations: {exc}")

        for module_name in _VALIDATION_MODULES:
            try:
                importlib.import_module(module_name)
            except Exception as exc:  # pragma: no cover - depends on tier availability
                carb.log_error(f"[isaacsim.asset.validation] Could not register validators from {module_name}: {exc}")

        # Local modules can already be cached when Asset Validator clears the
        # category registry. Restore their existing checker objects explicitly;
        # generated sensor classes are held in a shared public dictionary and
        # cannot be recovered by looking for module-level class names.
        from usd_validation_nvidia import register_requirements, register_rule

        for rule, category, requirement in _get_local_registrations():
            register_requirements(requirement, override=True)(rule)
            register_rule(category)(rule)

        _verify_registrations()

    def on_shutdown(self) -> None:
        """Clean up resources when the extension is shut down."""
