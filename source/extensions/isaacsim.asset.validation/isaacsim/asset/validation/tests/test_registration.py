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

"""Tests for Asset Validator rule registration."""

from collections import Counter
from unittest import mock

import omni.kit.test
from omni.asset_validator.core import ValidationRulesRegistry
from pxr import Sdf, Usd
from usd_validation_nvidia import CategoryRuleRegistry


def _replay() -> None:
    """Run the registration the extension performs on startup."""
    from isaacsim.asset.validation import extension

    extension.IsaacSimAssetValidationExtension().on_startup("test.registration")


class TestRuleRegistration(omni.kit.test.AsyncTestCase):
    """Verify that the extension exposes all validation rule sources."""

    async def test_simready_tier_rules_are_registered(self) -> None:
        """Verify both tier rule sets appear in the Asset Validator registry."""
        self.assertGreater(len(ValidationRulesRegistry.rules("BaseArticulation")), 0)
        self.assertGreater(len(ValidationRulesRegistry.rules("RobotCore")), 0)

    async def test_isaac_sim_rules_are_registered(self) -> None:
        """Verify runtime and sensor rules appear in the Asset Validator registry."""
        for category in (
            "IsaacSim.Sensor.Shared",
            "IsaacSim.Sensor.Camera",
            "IsaacSim.Sensor.Camera.Depth",
            "IsaacSim.Sensor.Camera.ISP",
            "IsaacSim.Sensor.Camera.Lens",
            "IsaacSim.Sensor.Lidar",
            "IsaacSim.Sensor.Radar",
            "IsaacSim.Sensor.SPG",
        ):
            self.assertGreater(len(ValidationRulesRegistry.rules(category)), 0, category)
        self.assertGreater(len(ValidationRulesRegistry.rules("BaseArticulation")), 1)

    async def test_nooverrides_is_supplied_by_the_tier(self) -> None:
        """Verify the tier supplies exactly one NoOverrides rule."""
        no_overrides = [rule for rule in ValidationRulesRegistry.rules("RobotCore") if rule.__name__ == "NoOverrides"]
        self.assertEqual(len(no_overrides), 1)
        self.assertTrue(no_overrides[0].__module__.startswith("simready.foundation."))

    async def test_replaying_registration_does_not_duplicate_rules(self) -> None:
        """Verify repeated registration does not duplicate validation findings.

        Asserts against the set of repeated rule names rather than the total, because
        some rules are legitimately registered under two categories, and a tier
        placeholder stands down once another rule owns its requirement. Neither is a
        duplicate this extension introduced; a replayed registration that is not
        cleaned up is, and it would raise every affected count by one.
        """

        def repeated() -> dict[str, int]:
            counts = Counter(rule.__name__ for rule in CategoryRuleRegistry().rules)
            return {name: count for name, count in counts.items() if count > 1}

        before = repeated()

        from isaacsim.asset.validation.sensor_rules import RULES_BY_REQUIREMENT_ID

        sensor_rules = set(RULES_BY_REQUIREMENT_ID.values())
        _replay()
        _replay()

        self.assertEqual(before, repeated())
        registered = CategoryRuleRegistry().rules
        self.assertTrue(sensor_rules.issubset(registered))
        self.assertEqual(Counter(registered), Counter(set(registered)))

    async def test_startup_restores_sensor_rules_without_errors(self) -> None:
        """Restore every sensor checker after Asset Validator clears categories."""
        from isaacsim.asset.validation import extension
        from isaacsim.asset.validation.sensor_rules import RULES_BY_REQUIREMENT_ID

        before = tuple(CategoryRuleRegistry().items())
        self.addCleanup(self._restore_categories, before)
        CategoryRuleRegistry().clear()
        with mock.patch.object(extension.carb, "log_error") as errors:
            _replay()
        errors.assert_not_called()
        self.assertTrue(set(RULES_BY_REQUIREMENT_ID.values()).issubset(CategoryRuleRegistry().rules))

    @staticmethod
    def _restore_categories(categories: tuple) -> None:
        """Restore category registrations after a destructive startup simulation."""
        registry = CategoryRuleRegistry()
        registry.clear()
        for category, rules in categories:
            for rule in rules:
                registry.add(category, rule)
        # Align replayed tier class objects with their requirement bindings.
        _replay()

    async def test_replay_removes_stale_generated_sensor_rules(self) -> None:
        """Remove sensor class objects left behind by a full extension reload."""
        import usd_validation_nvidia
        from isaacsim.asset.validation.sensor_rules import RULES_BY_REQUIREMENT_ID

        checker = next(iter(RULES_BY_REQUIREMENT_ID.values()))
        stale = type(checker.__name__, (checker,), {"__module__": checker.__module__})
        category = CategoryRuleRegistry().get_category(checker)
        usd_validation_nvidia.register_requirements(checker.REQUIREMENT, override=True)(stale)
        usd_validation_nvidia.register_rule(category)(stale)
        self.addCleanup(usd_validation_nvidia.unregister_rule, stale)
        self.addCleanup(usd_validation_nvidia.unregister_requirements, stale)
        _replay()
        self.assertNotIn(stale, CategoryRuleRegistry().rules)
        self.assertIn(checker, CategoryRuleRegistry().rules)

    async def test_replay_preserves_rules_owned_by_other_extensions(self) -> None:
        """Preserve UI and independently installed tier registrations during replay."""
        import usd_validation_nvidia

        for module_name in ("isaacsim.asset.validation.ui.rules", "simready.foundation.tier_newton.rules"):
            checker = type("ExternalChecker", (usd_validation_nvidia.BaseRuleChecker,), {"__module__": module_name})
            usd_validation_nvidia.register_rule("ExternalTests")(checker)
            self.addCleanup(usd_validation_nvidia.unregister_rule, checker)
            _replay()
            self.assertIn(checker, CategoryRuleRegistry().get_rules("ExternalTests"))

    async def test_nooverrides_accepts_defs_and_rejects_overrides(self) -> None:
        """Exercise the published tier rule on converted definitions and real overrides."""
        _replay()
        rule = next(rule for rule in CategoryRuleRegistry().get_rules("RobotCore") if rule.__name__ == "NoOverrides")
        stage = Usd.Stage.CreateInMemory()
        joint = stage.DefinePrim("/Robot/Physics/left_wheel", "PhysicsRevoluteJoint")
        joint.CreateAttribute("physics:axis", Sdf.ValueTypeNames.Token).Set("Y")
        actuator = stage.DefinePrim("/Robot/Physics/left_wheel_actuator", "MjcActuator")
        actuator.CreateAttribute("mjc:gear", Sdf.ValueTypeNames.Double).Set(1)
        from usd_validation_nvidia import ValidationEngine

        engine = ValidationEngine(init_rules=False)
        engine.enable_rule(rule)
        self.assertEqual(list(engine.validate(stage).issues), [])
        weak = Sdf.Layer.CreateAnonymous("base.usda")
        weak.ImportFromString('#usda 1.0\ndef Xform "Robot" {\n double testValue = 1\n}\n')
        stage.GetRootLayer().subLayerPaths.append(weak.identifier)
        with Usd.EditContext(stage, stage.GetRootLayer()):
            stage.OverridePrim("/Robot").GetAttribute("testValue").Set(2)
        issues = list(engine.validate(stage).issues)
        self.assertEqual(len(issues), 1)
        self.assertIn("testValue", issues[0].message)

    def _assert_a_failed_drop_keeps_every_rule(self, unregister_name: str) -> None:
        """Fail the first drop the named function is asked to make, and check nothing is lost.

        Args:
            unregister_name: Name of the ``usd_validation_nvidia`` unregister function
                to make fail.
        """
        import usd_validation_nvidia
        from isaacsim.asset.validation import extension

        def registered_names() -> set[str]:
            return {rule.__name__ for rule in CategoryRuleRegistry().rules}

        _replay()
        clean = registered_names()
        clean_total = len(CategoryRuleRegistry().rules)

        # A failed drop leaves the entry behind for the replay to duplicate, so the
        # registry needs a clean pass afterwards to get back to one copy of each rule.
        self.addCleanup(_replay)

        swept: list[type] = []
        real_unregister = getattr(usd_validation_nvidia, unregister_name)

        def failing_unregister(rule: type) -> None:
            swept.append(rule)
            if len(swept) == 1:
                raise RuntimeError("injected: upstream unregister failed")
            real_unregister(rule)

        # `log_error` is mocked because the deliberate failure would otherwise match
        # the harness stdout fail patterns; the call is asserted instead.
        with mock.patch.object(usd_validation_nvidia, unregister_name, failing_unregister):
            with mock.patch.object(extension.carb, "log_error") as reported:
                _replay()

        self.assertTrue(swept, "no entry was swept, so the injected failure proved nothing")
        self.assertTrue(reported.called)
        self.assertEqual(clean - registered_names(), set(), f"lost rules after {unregister_name} failed")
        # One failed drop costs one duplicate. Abandoning the sweep at the failure
        # would instead leave every entry after it behind for the replay to double.
        self.assertLessEqual(len(CategoryRuleRegistry().rules) - clean_total, 1)

    async def test_a_failed_rule_drop_does_not_lose_rules(self) -> None:
        """Preserve every rule when one category unregistration fails.

        The sweep drops entries that only a re-import restores, so a failure part way
        through must still leave every module able to re-register. Measured against a
        clean replay rather than the starting state, because replaying at all retires
        a tier placeholder that stands down once another rule owns its requirement.
        """
        self._assert_a_failed_drop_keeps_every_rule("unregister_rule")

    async def test_a_failed_requirement_drop_does_not_lose_rules(self) -> None:
        """Preserve every rule when one requirement unregistration fails.

        Covered separately from a failed rule drop because the surviving binding is
        the more dangerous of the two: a module that re-declares that requirement
        without ``override=True`` raises, which would cost the rest of its tier.
        """
        self._assert_a_failed_drop_keeps_every_rule("unregister_requirements")

    async def test_a_module_that_registers_nothing_is_reported(self) -> None:
        """Report an implementation module that contributes no rules.

        Validation that runs with rules missing reports assets as clean without ever
        checking them, so the only safe outcome is a loud one.
        """
        from isaacsim.asset.validation import extension

        with mock.patch.object(extension, "_VALIDATION_MODULES", ("a.module.that.registered.nothing",)):
            with mock.patch.object(extension.carb, "log_error") as reported:
                extension._verify_registrations()

        self.assertTrue(reported.called)
        self.assertIn("registered no validation rules", " ".join(str(c) for c in reported.call_args_list))
