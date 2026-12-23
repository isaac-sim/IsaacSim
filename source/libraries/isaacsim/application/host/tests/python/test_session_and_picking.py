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

"""Sessions and capabilities, selection, and pick regions."""

from __future__ import annotations

import pytest
from isaacsim.application.host.impl.picking import normalized_rect, pick_payload, rect_from_point
from isaacsim.application.host.impl.selection import MAX_PATH_LENGTH, Selection, normalize_paths
from isaacsim.application.host.impl.session import Capabilities, NeedUnavailableError, Role, SessionRegistry


def test_roles() -> None:
    """Verify roles."""
    assert not Role.OBSERVER.may_command and not Role.OBSERVER.may_author
    assert Role.OPERATOR.may_command and not Role.OPERATOR.may_author
    assert Role.CONSTRUCTOR.may_command and Role.CONSTRUCTOR.may_author


def test_capabilities_answer_needs() -> None:
    """Verify capabilities answer needs."""
    capabilities = Capabilities(verbs=("play",), encodings=("png",), renderer="full.rtx")
    assert capabilities.supports("viewport") and capabilities.supports("commands")
    assert capabilities.supports("encoding:png") and not capabilities.supports("encoding:jpeg")
    assert not capabilities.supports("history") and not capabilities.supports("teleport")
    wire = capabilities.as_dict()
    assert wire["verbs"] == ["play"] and wire["webrtc"] == [] and wire["subscription_policies"] == ["newest-wins"]


def test_registry_connects_refuses_and_closes() -> None:
    """Verify registry connects refuses and closes."""
    registry = SessionRegistry(lambda: Capabilities(verbs=("play",)))
    session = registry.connect("operator", client_info={"client": "test"})
    assert registry.get(session.session_id) is session and len(registry) == 1
    assert session.as_dict()["role"] == "operator"
    session.require_command_rights()
    with pytest.raises(PermissionError):
        session.require_authoring_rights()
    with pytest.raises(ValueError):
        registry.connect("admin")
    with pytest.raises(NeedUnavailableError, match="viewport"):
        registry.connect("observer", needs=("viewport",))
    assert registry.close(session.session_id) and not registry.close(session.session_id)
    with pytest.raises(KeyError):
        registry.get(session.session_id)


def test_selection_keeps_order_and_drops_duplicates() -> None:
    """Verify selection keeps order and drops duplicates."""
    assert normalize_paths(None) == []
    assert normalize_paths(["/b", "/a", "/b"]) == ["/b", "/a"]
    selection = Selection()
    assert selection.replace(["/x"]) == ["/x"] and selection.paths == ["/x"]


@pytest.mark.parametrize("value", ["/a", ["relative"], ["/" + "a" * MAX_PATH_LENGTH], 7])
def test_selection_refuses_malformed_requests(value: object) -> None:
    """Verify selection refuses malformed requests.

    Args:
        value: Value to validate and apply.
    """
    with pytest.raises(ValueError):
        normalize_paths(value)


def test_a_click_becomes_a_small_centred_region() -> None:
    """Verify a click becomes a small centred region."""
    left, top, right, bottom = rect_from_point(0.5, 0.25, 0.01)
    assert (left, top, right, bottom) == pytest.approx((0.49, 0.24, 0.51, 0.26))


@pytest.mark.parametrize(("x", "y"), [(0.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-3.0, 7.0)])
def test_a_corner_click_slides_instead_of_collapsing(x: float, y: float) -> None:
    """Verify a corner click slides instead of collapsing.

    Args:
        x: Horizontal pointer position normalized to the image width.
        y: Vertical pointer position normalized to the image height.
    """
    left, top, right, bottom = rect_from_point(x, y, 0.01)
    assert 0.0 <= left < right <= 1.0 and 0.0 <= top < bottom <= 1.0
    assert right - left == pytest.approx(0.02) and bottom - top == pytest.approx(0.02)


@pytest.mark.parametrize(
    "body",
    [
        {"x": float("nan"), "y": 0.5},
        {"x": 0.5, "y": 0.5, "tolerance": 0},
        {"left": 0.1, "top": 0.1, "right": 0.1, "bottom": 0.2},
        {"left": -0.1, "top": 0.1, "right": 0.2, "bottom": 0.2},
        {"left": 0.1, "top": 0.1},
    ],
)
def test_malformed_regions_are_refused(body: dict) -> None:
    """Verify malformed regions are refused.

    Args:
        body: Test input for body.
    """
    with pytest.raises(ValueError):
        normalized_rect(body)


def test_explicit_rectangles_pass_through() -> None:
    """Verify explicit rectangles pass through."""
    assert normalized_rect({"left": 0.1, "top": 0.2, "right": 0.3, "bottom": 0.4}) == (0.1, 0.2, 0.3, 0.4)


def test_pick_payload_truncates_to_the_hit_limit() -> None:
    """Verify pick payload truncates to the hit limit."""
    payload = pick_payload(4, ["/a", "/b", "/c"], maximum_hits=2, sim_time_ns=10)
    assert payload == {
        "hits": [{"object_id": "/a", "prim_path": "/a"}, {"object_id": "/b", "prim_path": "/b"}],
        "total_hit_count": 3,
        "truncated": True,
        "pick_id": 4,
        "sim_time_ns": 10,
    }


def test_selection_is_limited_to_the_maximum_unique_path_count(monkeypatch: pytest.MonkeyPatch) -> None:
    """Duplicates do not count toward the selection limit, but too many unique paths are refused."""
    from isaacsim.application.host.impl import selection

    monkeypatch.setattr(selection, "MAX_PATHS", 2)
    assert normalize_paths(["/a", "/b", "/a"]) == ["/a", "/b"]
    with pytest.raises(ValueError, match="limited to 2 prim paths"):
        normalize_paths(["/a", "/b", "/c"])


def test_registry_reports_host_capabilities_without_opening_a_session() -> None:
    """Capabilities are available before connecting, and do not create a session."""
    capabilities = Capabilities(verbs=("play",), renderer="full.rtx")
    registry = SessionRegistry(lambda: capabilities)
    assert registry.capabilities() is capabilities
    assert len(registry) == 0
