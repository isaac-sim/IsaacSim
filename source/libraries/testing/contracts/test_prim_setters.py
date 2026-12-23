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

"""Every shape and light class's setters behave the same in every context that has prim structure.

The setters are found, not listed: each ``set_x`` with a ``get_x`` on a scene prim class, and a test makes sure every
other ``set_x`` is left out on purpose. Each getter must read in the shape and element type the reference context, a
local OpenUSD stage, reads in. Each setter sets a value derived from the current one, the context makes it readable,
and the getter must return what was set, in the shape it had. Each of these is its own test, so a known issue of one
hides no other.
"""

from __future__ import annotations

from typing import Any

import known_issues
import numpy as np
import pytest
import scene
from cases import PRIM_CASES, REFERENCE, ContextCase, getter_of, read_shape_check, read_type_check

# Setters left out on purpose. Some need more than a value, such as an attribute name or a variant set, so a value
# cannot be derived for them from a getter alone; the others have no getter to read their value back.
EXCLUDED = frozenset(
    {
        "set_attribute_values",
        "set_property_metadata",
        "set_relationship_targets",
        "set_variant_selection",
        "set_display_colors",
    }
)

# Every (prim class, setter) pair the scene's classes have.
SETTERS = tuple(
    (prim_class, name)
    for prim_class in scene.PRIM_CLASSES
    for name in sorted(dir(prim_class))
    if name.startswith("set_") and name not in EXCLUDED
)

# For each getter of tokens, another allowed value for each token, as a getter does not say which others are allowed.
_OTHER_TOKEN = {
    "get_axes": {"X": "Y", "Y": "Z", "Z": "X"},
    "get_texture_formats": {"automatic": "latlong", "latlong": "automatic"},
    # An asset path is not resolved when it is set, so it need not name a file.
    "get_texture_files": {"": "contracts.hdr", "contracts.hdr": ""},
}


def as_plain(value: Any) -> Any:
    """Return a value as NumPy arrays and plain Python values, for comparison.

    Args:
        value: A getter's value: an array, a tuple of arrays, or a list.

    Returns:
        The value with each array as a NumPy array.
    """
    if isinstance(value, tuple):
        return tuple(as_plain(item) for item in value)
    if hasattr(value, "numpy"):
        return value.numpy()
    if isinstance(value, list) and all(isinstance(item, str) for item in value):
        return list(value)
    return np.asarray(value)


def is_orientation(getter: str, index: int) -> bool:
    """Return whether a part of a getter's value holds orientations, as quaternions.

    Args:
        getter: The getter's name.
        index: The part's index in the getter's tuple.

    Returns:
        Whether the part is a pose's orientations.
    """
    return getter.endswith("_poses") and index == 1


def derive(value: Any, getter: str) -> Any:
    """Return a value to set, derived from a getter's current value so that every part of it changes.

    Numbers move by a quarter or one, flags flip, a quaternion's components move one place (from the scene's identity,
    a half turn), and tokens take another allowed value.

    Args:
        value: The getter's current value, from :func:`as_plain`.
        getter: The getter's name.

    Returns:
        The value to set.
    """
    if isinstance(value, tuple):
        return tuple(
            np.roll(part, 1, axis=-1) if is_orientation(getter, index) else derive(part, getter)
            for index, part in enumerate(value)
        )
    if isinstance(value, list):
        others = _OTHER_TOKEN.get(getter, {})
        missing = sorted(set(value) - set(others))
        assert not missing, f"Add another value of {missing} for {getter} to _OTHER_TOKEN"
        return [others[token] for token in value]
    if value.dtype == bool:
        return ~value
    if np.issubdtype(value.dtype, np.integer):
        return value + 1
    return value + 0.25


def shape_of(value: Any) -> Any:
    """Return the shape of a value from :func:`as_plain`, for each part of a tuple.

    Args:
        value: The value.

    Returns:
        Its shape.
    """
    if isinstance(value, tuple):
        return tuple(shape_of(item) for item in value)
    if isinstance(value, list):
        return (len(value),)
    return value.shape


def type_of(value: Any) -> Any:
    """Return the element type of a value from :func:`as_plain`, for each part of a tuple.

    Args:
        value: The value.

    Returns:
        Its element type, or ``str`` for tokens.
    """
    if isinstance(value, tuple):
        return tuple(type_of(item) for item in value)
    if isinstance(value, list):
        return str
    return value.dtype


def assert_equal(actual: Any, expected: Any, getter: str) -> None:
    """Assert two values from :func:`as_plain` hold the same numbers or tokens, whatever their shapes.

    Args:
        actual: The value read back.
        expected: The value set.
        getter: The getter's name.
    """
    if isinstance(expected, tuple):
        for index, (actual_part, expected_part) in enumerate(zip(actual, expected, strict=True)):
            if is_orientation(getter, index):
                # A quaternion and its negation are the same orientation.
                actual_part = np.ravel(actual_part)
                expected_part = np.ravel(expected_part)
                assert np.allclose(actual_part, expected_part) or np.allclose(actual_part, -expected_part), (
                    actual_part,
                    expected_part,
                )
            else:
                assert_equal(actual_part, expected_part, getter)
        return
    if isinstance(expected, list):
        assert actual == expected
        return
    assert np.allclose(np.ravel(actual).astype(float), np.ravel(expected).astype(float)), (actual, expected)


def _id(pair: tuple[type, str]) -> str:
    return f"{pair[0].__name__}.{pair[1]}"


def test_every_setter_is_tested() -> None:
    """Verify every setter of a scene class either has a getter, so it is tested, or is left out on purpose."""
    untestable = [_id(pair) for pair in SETTERS if not hasattr(pair[0], getter_of(pair[1]))]
    assert not untestable, f"Add each setter to EXCLUDED, or give it a getter: {untestable}"
    assert {name for _, name in SETTERS} >= {"set_visibilities", "set_local_poses", "set_sizes", "set_intensities"}


def _read(case: ContextCase, pair: tuple[type, str]) -> Any:
    """Read a setter's getter through a case.

    Args:
        case: The context case.
        pair: The prim class and its setter.

    Returns:
        The value, from :func:`as_plain`.
    """
    prim_class, setter = pair
    return as_plain(getattr(prim_class(case.context, scene.prim_path(prim_class)), getter_of(setter))())


def _source(pair: tuple[type, str]) -> str:
    return f"{pair[0].__name__}.{getter_of(pair[1])}"


@pytest.mark.parametrize("case_name", PRIM_CASES)
@pytest.mark.parametrize("pair", SETTERS, ids=[_id(pair) for pair in SETTERS])
def test_getter_has_the_reference_shape(
    case_name: str, pair: tuple[type, str], context_cases: dict[str, ContextCase]
) -> None:
    """Verify a setter's getter reads in the shape the reference's reads in.

    Args:
        case_name: The context case.
        pair: The prim class and its setter.
        context_cases: Every case.
    """
    expected = _read(context_cases[REFERENCE], pair)
    with known_issues.expect(case_name, read_shape_check(_source(pair))):
        assert shape_of(_read(context_cases[case_name], pair)) == shape_of(expected)


@pytest.mark.parametrize("case_name", PRIM_CASES)
@pytest.mark.parametrize("pair", SETTERS, ids=[_id(pair) for pair in SETTERS])
def test_getter_has_the_reference_type(
    case_name: str, pair: tuple[type, str], context_cases: dict[str, ContextCase]
) -> None:
    """Verify a setter's getter reads elements of the type the reference's reads.

    Args:
        case_name: The context case.
        pair: The prim class and its setter.
        context_cases: Every case.
    """
    expected = _read(context_cases[REFERENCE], pair)
    with known_issues.expect(case_name, read_type_check(_source(pair))):
        assert type_of(_read(context_cases[case_name], pair)) == type_of(expected)


@pytest.mark.parametrize("case_name", PRIM_CASES)
@pytest.mark.parametrize("pair", SETTERS, ids=[_id(pair) for pair in SETTERS])
def test_setter_round_trips(case_name: str, pair: tuple[type, str], context_cases: dict[str, ContextCase]) -> None:
    """Verify a setter's value reads back from its getter, in the shape the getter had.

    Args:
        case_name: The context case.
        pair: The prim class and its setter.
        context_cases: Every case.
    """
    prim_class, setter = pair
    case = context_cases[case_name]
    getter = getter_of(setter)
    # A check that fails between a write and its settle, such as a setter whose second write is refused, leaves the
    # first pending; seal it, as a second untimed write of the same attribute before the next step is refused.
    case.settle()
    with known_issues.expect(case_name, _id(pair)):
        prim = prim_class(case.context, scene.prim_path(prim_class))
        before = as_plain(getattr(prim, getter)())
        value = derive(before, getter)
        # A pose is set as its parts, as the getter returns them.
        getattr(prim, setter)(*value) if isinstance(value, tuple) else getattr(prim, setter)(value)
        case.settle()
        after = as_plain(getattr(prim, getter)())
        assert_equal(after, value, getter)
        assert shape_of(after) == shape_of(before)


def test_a_token_without_another_value_names_its_getter() -> None:
    """Verify a token the suite has no other value for fails with the getter to add one for, not a bare KeyError."""
    with pytest.raises(AssertionError, match="get_unknown"):
        derive(["X"], "get_unknown")
