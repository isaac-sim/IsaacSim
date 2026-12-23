# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Sim-free ``derive_binding`` tests over representative descriptor fixtures."""

from __future__ import annotations

import unittest
from pathlib import Path

import pytest
import yaml

_FIXTURE_DIR = Path(__file__).resolve().parent / "fixtures" / "io_descriptors"


def _load(path: Path) -> dict:
    """Parse one descriptor fixture with the plain safe loader.

    Args:
        path: Path.

    Returns:
        The resulting dict.
    """
    return yaml.safe_load(path.read_text())


def _fixture(name: str) -> dict:
    return _load(_FIXTURE_DIR / name)


@pytest.mark.parametrize("location", ["extras", "overloads", None])
def test_observation_modifiers_rejected(location: str | None) -> None:
    """Reject modifiers at the current exporter location and legacy locations.

    Args:
        location: Descriptor field containing the modifier declaration.
    """
    from isaacsim.robot_motion.policy import derive_binding

    descriptor = _fixture("valid_minimal.yaml")
    record = descriptor["observations"]["policy"][0]
    target = record if location is None else record.setdefault(location, {})
    target["modifiers"] = [{"func": "package:scale", "params": {"value": 2.0}}]
    with pytest.raises(ValueError, match="modifiers"):
        derive_binding(descriptor)


@pytest.mark.parametrize("minimum,maximum", [(2, 2), (0, 2), (-1, 0), (0, 0.5)])
def test_observation_delay_rejected(minimum: object, maximum: object) -> None:
    """Never deploy an observation with an unimplemented or malformed delay.

    Args:
        minimum: Exported minimum lag.
        maximum: Exported maximum lag.
    """
    from isaacsim.robot_motion.policy import derive_binding

    descriptor = _fixture("valid_minimal.yaml")
    descriptor["observations"]["policy"][0]["overloads"].update(
        delay_min_lag=minimum, delay_max_lag=maximum, delay_hold_prob=1.0
    )
    with pytest.raises(ValueError, match="delay"):
        derive_binding(descriptor)


@pytest.mark.parametrize("hold", [0.0, 0.5, 1.0])
def test_zero_delay_export_defaults_accepted(hold: float) -> None:
    """The hold probability has no effect when both lags are zero.

    Args:
        hold: Valid exported delay-hold probability.
    """
    from isaacsim.robot_motion.policy import derive_binding

    descriptor = _fixture("valid_minimal.yaml")
    expected = derive_binding(descriptor)
    descriptor["observations"]["policy"][0]["overloads"].update(delay_min_lag=0, delay_max_lag=0, delay_hold_prob=hold)
    assert derive_binding(descriptor) == expected


@pytest.mark.parametrize(
    "location,field,value,term_field",
    [
        # Joint-pattern mappings, top-level and nested.
        ("action", "scale", {"joint_a": 0.5, "joint_b": 0.25}, "scale"),
        ("action", "scale", [{".*": 0.5}, 1.0], "scale"),
        ("action", "offset", {".*": 0.0}, "offsets"),
        ("action", "clip", {".*": [-1.0, 1.0]}, "clip"),
        ("action", "clip", [{".*": -1.0}, 1.0], "clip"),
        ("overloads", "scale", {".*": 2.0}, "scale"),
        ("overloads", "clip", {".*": [-1.0, 1.0]}, "clip"),
        ("record", "joint_pos_offsets", {"joint_a": 0.0, "joint_b": 0.5}, "offsets"),
        # Per-feature values of the wrong width.
        ("action", "scale", [0.5, 0.5, 0.5], "scale"),
        ("action", "offset", [0.0] * 7, "offsets"),
        ("action", "clip", [[-1.0, 1.0]], "clip"),
        ("action", "clip", [-1.0, 1.0, 2.0], "clip"),
        ("record", "joint_pos_offsets", [0.0], "offsets"),
        # Non-numeric scalars that numeric conversion would otherwise accept or obscure.
        ("action", "scale", "0.5", "scale"),
        ("action", "offset", "0.5", "offsets"),
        ("overloads", "scale", True, "scale"),
    ],
)
def test_malformed_term_constants_rejected(location: str, field: str, value: object, term_field: str) -> None:
    """Every constant a descriptor supplies is validated where the term is derived.

    Args:
        location: Descriptor part holding the constant: the action record, or the
            joint_pos_rel observation record or its overloads.
        field: Descriptor field name.
        value: Malformed constant.
        term_field: Term field reported in the error.
    """
    from isaacsim.robot_motion.policy import derive_binding

    descriptor = _fixture("valid_minimal.yaml")
    if location == "action":
        record = descriptor["actions"][0]
    else:
        record = descriptor["observations"]["policy"][0]
        if location == "overloads":
            record = record["overloads"]
    record[field] = value
    path = "JointPositionAction" if location == "action" else "joint_pos_rel"
    with pytest.raises(ValueError, match=f"{path}.*{term_field}"):
        derive_binding(descriptor)


def test_directly_constructed_terms_validate_constants() -> None:
    """Terms built without a descriptor obey the same constant contract."""
    from isaacsim.robot_motion.policy import Term

    with pytest.raises(ValueError, match="scale"):
        Term("joint_position", 2, ("a", "b"), scale={"a": 1.0})
    with pytest.raises(ValueError, match="offsets"):
        Term("joint_position", 2, ("a", "b"), offsets=(0.0,))
    term = Term("joint_position", 2, ("a", "b"), offsets=[0, 0.5], scale=[1, 2], clip=[[-1, 1], [-2, 2]])
    assert term.offsets == (0.0, 0.5)


class TestDescriptorDerivedBinding(unittest.TestCase):
    """Descriptor-primary derivation and binding without a simulation."""

    def test_valid_minimal_round_trip(self) -> None:
        """The minimal anchored-YAML fixture derives, keeps overloads, and binds."""
        from isaacsim.robot_motion.policy import bind_policy, derive_binding

        descriptor = _fixture("valid_minimal.yaml")
        descriptor["actions"][0]["scale"] = [0.25, 0.5]
        descriptor["actions"][0]["clip"] = [[-1.0, 1.0], [-2.0, 2.0]]
        binding = derive_binding(descriptor)
        last_action = binding.observation_terms[-1]
        self.assertEqual(last_action.semantic, "last_action")
        self.assertEqual(last_action.scale, 2.0)
        self.assertEqual(last_action.clip, (-100.0, 100.0))
        self.assertEqual(binding.observation_terms[0].offsets, (0.0, 0.5))
        self.assertEqual(binding.action_terms[0].scale, (0.25, 0.5))
        self.assertEqual(binding.action_terms[0].clip, ((-1.0, 1.0), (-2.0, 2.0)))
        self.assertEqual([term.history_length for term in binding.observation_terms], [1, 1])
        bound = bind_policy(binding, robot_joint_space=("joint_a", "joint_b"))
        self.assertEqual(bound.observation_width, 4)

    def test_partial_joint_terms_are_record_local(self) -> None:
        """Observation and action subsets bind from their own records, independent of the sidecar."""
        from isaacsim.robot_motion.policy import bind_policy, derive_binding

        descriptor = _fixture("valid_minimal.yaml")
        descriptor["observations"]["policy"] = descriptor["observations"]["policy"][:1]
        descriptor["actions"][0]["joint_names"] = ["joint_a", "joint_c"]
        descriptor["articulations"]["robot"]["joint_names"] = ["unrelated_sidecar_joint"]
        dof = ("joint_a", "joint_b", "joint_c")
        binding = derive_binding(descriptor)
        observation = binding.observation_terms[0]
        action = binding.action_terms[0]
        self.assertEqual(observation.joint_names, ("joint_a", "joint_b"))
        self.assertEqual(observation.offsets, (0.0, 0.5))
        self.assertEqual(action.joint_names, ("joint_a", "joint_c"))
        bound = bind_policy(binding, robot_joint_space=dof)
        self.assertEqual(bound.observation_width, 2)
        self.assertEqual(bound.action_width, 2)
        self.assertEqual(bound.selections, ((0, 2), (), ()))

    def test_live_joint_resolution(self) -> None:
        """Binding refuses trained joints missing from the live robot joint space."""
        from isaacsim.robot_motion.policy import bind_policy, derive_binding

        binding = derive_binding(_fixture("valid_minimal.yaml"))
        with self.assertRaises(ValueError):
            bind_policy(binding, robot_joint_space=("joint_a", "joint_c"))

    def test_history_overloads_expand_model_input_width(self) -> None:
        """History overloads expand each term while retaining its per-sample width."""
        from isaacsim.robot_motion.policy import bind_policy, derive_binding

        descriptor = _fixture("valid_minimal.yaml")
        for observation in descriptor["observations"]["policy"]:
            observation["overloads"]["history_length"] = 5
        binding = derive_binding(descriptor)
        bound = bind_policy(binding, robot_joint_space=("joint_a", "joint_b"))
        self.assertEqual([term.history_length for term in binding.observation_terms], [5, 5])
        self.assertEqual([term.width for term in binding.observation_terms], [2, 2])
        self.assertEqual(bound.sample_width, 4)
        self.assertEqual(bound.observation_width, 20)

    def test_term_rejects_nonpositive_history_length(self) -> None:
        """Require normalized history lengths on directly authored terms."""
        from isaacsim.robot_motion.policy import Term

        with self.assertRaisesRegex(ValueError, "history length must be a positive integer"):
            Term(semantic="base_lin_vel", width=3, history_length=0)
