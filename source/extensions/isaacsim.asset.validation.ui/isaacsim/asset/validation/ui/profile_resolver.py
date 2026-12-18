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

"""Resolve bundled SimReady profiles into registered validation requirements.

Profile, feature, and capability parsing and selector expansion are delegated to
:mod:`simready.foundation.contracts` so the UI resolves profiles exactly as the
SimReady tiers define them. This module only maps resolved contracts onto
registered Asset Validator requirements.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from omni.asset_validator.core import Requirement, RequirementsRegistry
from simready.foundation import contracts, tier_core, tier_isaac

_SIMREADY_NAMESPACE = "com.nvidia.simready."


def _tier_content_paths(directory_name: str) -> tuple[Path, ...]:
    """Get a content directory from each bundled SimReady tier package.

    Container packaging deduplicates identical Python files with symlinks. Reading
    the package locations from ``__path__`` preserves the imported package paths;
    the tier descriptors resolve their symlinked ``_tier.py`` files and can both
    incorrectly point at the core tier.

    Args:
        directory_name: Content directory name within each tier package.

    Returns:
        Content paths for the core and Isaac tiers.
    """
    return tuple(Path(package.__path__[0]) / directory_name for package in (tier_core, tier_isaac))


class ProfileResolutionError(RuntimeError):
    """Error raised when a bundled profile cannot be resolved."""


@dataclass(frozen=True)
class FeatureDefinition:
    """SimReady feature or capability contract selected by a profile.

    Args:
        feature_id: Canonical contract identifier, such as ``FET004_Multibody.PhysX.0-4-0``.
        version: Contract version segment.
        display_name: User-facing contract name.
        requirements: Requirement codes declared by the contract.
    """

    feature_id: str
    version: str
    display_name: str
    requirements: tuple[str, ...]


@dataclass(frozen=True)
class ProfileDefinition:
    """Versioned SimReady profile definition.

    Args:
        profile_id: Stable profile identifier.
        version: Profile version.
    """

    profile_id: str
    version: str


@dataclass(frozen=True)
class ResolvedFeature:
    """Contract with its resolved requirement objects.

    Args:
        definition: Source contract definition.
        optional: Whether users may exclude this contract.
        requirements: Registered requirements implemented by the contract.
        missing_requirements: Requirement codes absent from the registry.
    """

    definition: FeatureDefinition
    optional: bool
    requirements: tuple[Requirement, ...]
    missing_requirements: tuple[str, ...]


@dataclass(frozen=True)
class ResolvedProfile:
    """Profile expanded into contracts and registered requirements.

    Args:
        definition: Source profile definition.
        features: Dependency-expanded features followed by capabilities.
    """

    definition: ProfileDefinition
    features: tuple[ResolvedFeature, ...]

    @property
    def requirements(self) -> tuple[Requirement, ...]:
        """Get unique requirements across all resolved contracts.

        Returns:
            Requirements in contract order.
        """
        resolved: dict[tuple[str, str | None], Requirement] = {}
        for feature in self.features:
            for requirement in feature.requirements:
                resolved.setdefault((requirement.code, requirement.version), requirement)
        return tuple(resolved.values())


def _parse_version(value: str) -> tuple[int, ...]:
    """Convert a semantic version into a sortable integer tuple.

    Args:
        value: Dotted semantic version string.

    Returns:
        Integer tuple usable as a sort key.
    """
    try:
        return tuple(int(part) for part in value.split("."))
    except ValueError:
        return (0,)


def _contract_definition(
    contract: contracts.FeatureDefinition | contracts.CapabilityDefinition,
) -> FeatureDefinition:
    """Convert a SimReady feature or capability contract into its UI definition.

    Args:
        contract: Loaded SimReady contract.

    Returns:
        UI-facing contract definition.
    """
    if isinstance(contract, contracts.FeatureDefinition):
        requirements = contract.all_requirements
    else:
        requirements = contract.requirements
    contract_id = str(contract.id)
    return FeatureDefinition(
        feature_id=contract_id,
        version=contract.id.version,
        display_name=str(contract.metadata.get("display_name", contract_id)),
        requirements=requirements,
    )


class ProfileResolver:
    """Discover and resolve profiles shipped by the SimReady tier wheels.

    Profile versions whose required selectors need contracts from a tier that is not
    installed, such as Newton runtime features, are not offered.

    Args:
        profile_paths: Profile directories to search. Defaults to bundled tier paths.
        feature_paths: Feature directories to search. Defaults to bundled tier paths.
        capability_paths: Capability directories to search. Defaults to bundled tier paths.

    Raises:
        ProfileResolutionError: If the bundled contracts are invalid.
    """

    def __init__(
        self,
        profile_paths: tuple[Path, ...] | None = None,
        feature_paths: tuple[Path, ...] | None = None,
        capability_paths: tuple[Path, ...] | None = None,
    ) -> None:
        try:
            profiles = contracts.load_profile_definitions(profile_paths or _tier_content_paths("profiles"))
            self._features = contracts.load_feature_definitions(feature_paths or _tier_content_paths("features"))
            self._capabilities = contracts.load_capability_definitions(
                capability_paths or _tier_content_paths("capabilities")
            )
        except contracts.ContractError as exc:
            raise ProfileResolutionError(f"Invalid SimReady contracts: {exc}") from exc
        self._profiles: dict[tuple[str, str], contracts.ResolvedProfile] = {}
        self._unavailable: dict[tuple[str, str], str] = {}
        for key, definition in profiles.items():
            try:
                self._profiles[key] = contracts.resolve_profile(definition, self._features, self._capabilities)
            except contracts.ContractError as exc:
                self._unavailable[key] = str(exc)

    @property
    def profile_ids(self) -> tuple[str, ...]:
        """Get all available profile identifiers.

        Returns:
            Alphabetically sorted profile identifiers.
        """
        return tuple(sorted({profile_id for profile_id, _ in self._profiles}))

    def versions(self, profile_id: str) -> tuple[str, ...]:
        """Get available versions for a profile.

        Args:
            profile_id: Profile identifier.

        Returns:
            Versions sorted from newest to oldest.
        """
        versions = [version for candidate_id, version in self._profiles if candidate_id == profile_id]
        return tuple(sorted(versions, key=_parse_version, reverse=True))

    def latest_version(self, profile_id: str) -> str:
        """Get the latest available profile version.

        Args:
            profile_id: Profile identifier.

        Returns:
            Latest profile version.

        Raises:
            ProfileResolutionError: If the profile is unavailable.
        """
        versions = self.versions(profile_id)
        if not versions:
            raise ProfileResolutionError(f"Unknown SimReady profile: {profile_id}")
        return versions[0]

    def resolve(self, profile_id: str, version: str | None = None) -> ResolvedProfile:
        """Resolve a profile and all transitive feature and capability dependencies.

        Args:
            profile_id: Profile identifier.
            version: Profile version, or None to use the latest version.

        Returns:
            Dependency-expanded profile with registered requirements.

        Raises:
            ProfileResolutionError: If the profile, a selector, or a dependency cannot be resolved.
        """
        selected_version = version or self.latest_version(profile_id)
        key = (profile_id, selected_version)
        if key in self._unavailable:
            raise ProfileResolutionError(
                f"Cannot resolve SimReady profile {profile_id}@{selected_version}: {self._unavailable[key]}"
            )
        resolved = self._profiles.get(key)
        if resolved is None:
            raise ProfileResolutionError(f"Unknown SimReady profile: {profile_id}@{selected_version}")

        registry = RequirementsRegistry()
        resolved_features: list[ResolvedFeature] = []
        for items, catalog in ((resolved.features, self._features), (resolved.capabilities, self._capabilities)):
            for item in items:
                contract = _contract_definition(catalog[item.id])
                requirements: list[Requirement] = []
                missing: list[str] = []
                for code in contract.requirements:
                    requirement = registry.find_requirement(code) or registry.find_requirement(
                        f"{_SIMREADY_NAMESPACE}{code}"
                    )
                    if requirement is None:
                        missing.append(code)
                    else:
                        requirements.append(requirement)
                resolved_features.append(
                    ResolvedFeature(
                        definition=contract,
                        optional=item.optional,
                        requirements=tuple(requirements),
                        missing_requirements=tuple(missing),
                    )
                )
        return ResolvedProfile(
            definition=ProfileDefinition(profile_id, selected_version), features=tuple(resolved_features)
        )
