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

"""Tests for the sensor participant factory that need no sensor library.

The tests that hand it real providers are with each sensor library, such as ``isaacsim.sensors.physics.sensor``.
"""

# Isaac Sim's native libraries first: they need Isaac Sim's OpenUSD build loaded before any other.
import isaacsim.usd.ovstage  # noqa: F401
import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.local import make_local_context
from isaacsim.sensors.participant import make_participant


@pytest.mark.parametrize(
    ("has_context", "name", "message"),
    [
        (False, "test", "context"),
        (True, "", "name"),
        (True, "test", "no providers"),
    ],
)
def test_bad_configuration_is_refused_when_the_factory_is_called(has_context, name, message):
    context = make_local_context() if has_context else None
    with pytest.raises(StatusError, match=message) as raised:
        make_participant(context, RationalRate(60, 1), name, {})
    assert raised.value.code == StatusCode.INVALID_ARGUMENT


def test_the_participant_discovers_its_products_and_takes_a_host():
    # The products are discovered on the stage, so the factory takes none; the host selects which ones it serves.
    with pytest.raises(TypeError):
        make_participant(make_local_context(), RationalRate(60, 1), "test", ["/Render/Camera"], {})
    with pytest.raises(TypeError):
        make_participant(make_local_context(), RationalRate(60, 1), "test", {}, 1)  # the host is keyword-only
    with pytest.raises(TypeError):
        make_participant(make_local_context(), RationalRate(60, 1), "test", {}, host=-1)
    with pytest.raises(StatusError, match="no providers"):
        make_participant(make_local_context(), RationalRate(60, 1), "test", {}, host=1)


def test_a_participant_attached_reactively_needs_no_rate():
    # The rate is that of a fixed-rate attachment; None is refused only by providers, here none.
    with pytest.raises(StatusError, match="no providers") as raised:
        make_participant(make_local_context(), None, "test", {})
    assert raised.value.code == StatusCode.INVALID_ARGUMENT


@pytest.mark.parametrize(
    ("limits", "message"),
    [
        ({"deadline": 0.0}, "deadline must be positive"),
        ({"deadline": 1e-10}, "deadline must be positive"),
        ({"first_step_deadline": -1.0}, "first_step_deadline must be positive"),
        ({"wait_limit": float("nan")}, "wait_limit must not be negative"),
        ({"close_wait": -0.5}, "close_wait must not be negative"),
        ({"destructor_window": float("inf")}, "destructor_window must not be negative"),
        ({"deadline": 0.25, "first_step_deadline": 90.0, "wait_limit": 0.0, "max_failed_steps": 0}, "no providers"),
    ],
)
def test_the_limits_take_seconds_and_are_checked_before_the_providers(limits, message):
    with pytest.raises(StatusError, match=message) as raised:
        make_participant(make_local_context(), None, "test", {}, **limits)
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
