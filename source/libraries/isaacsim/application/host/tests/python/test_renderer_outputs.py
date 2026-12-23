# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""World-owned outputs share one cache and lock through retirement and shutdown."""

from concurrent.futures import ThreadPoolExecutor
from unittest.mock import Mock

import pytest
from isaacsim.application.host.impl.world import World
from isaacsim.simulation import RationalRate


def _world() -> World:
    """Build a world over mock participants so only output ownership is exercised.

    Returns:
        World with mocked simulation participants.
    """
    return World(Mock(), Mock(), Mock(), RationalRate(60, 1), "scene.usda", clock=Mock(), simulation_participants=())


def test_output_cache_reuses_identity_and_releases_products() -> None:
    """Share one output per product and variable, and release only the selected product."""
    world = _world()
    assert world.renderer_output("/Color", "/Product") is None
    factory = Mock(side_effect=lambda path, product: Mock())
    world.renderer_output_factory = factory
    with ThreadPoolExecutor(max_workers=4) as threads:
        outputs = list(threads.map(lambda _: world.renderer_output("/Color", "/Product"), range(16)))
    assert all(output is outputs[0] for output in outputs)
    factory.assert_called_once_with("/Color", "/Product")
    other = world.renderer_output("/Color", "/Other")
    world.close_renderer_outputs("/Product")
    outputs[0].close.assert_called_once()
    other.close.assert_not_called()
    assert world.renderer_output("/Color", "/Product") is not outputs[0]
    world.close_renderer_outputs()
    other.close.assert_called_once()


def test_output_cleanup_attempts_every_close_after_failure() -> None:
    """Close every cached output even when one fails, then report the failure."""
    world = _world()
    first, second = Mock(), Mock()
    first.close.side_effect = RuntimeError("failed drain")
    world.renderer_output_factory = lambda path, product: {"/A": first, "/B": second}[product]
    world.renderer_output("/Color", "/A")
    world.renderer_output("/Color", "/B")
    with pytest.raises(ExceptionGroup, match="Renderer output cleanup"):
        world.close_renderer_outputs()
    second.close.assert_called_once()
    replacement = Mock()
    world.renderer_output_factory = lambda path, product: replacement
    assert world.renderer_output("/Color", "/A") is replacement


def test_close_keeps_the_stage_open_when_the_simulation_fails_to_close() -> None:
    """Leave the borrowed stage open when the simulation that uses it could not close."""
    world = _world()
    local_context, simulation = world.local_context, world.simulation
    world.renderer_output_factory = lambda path, product: Mock()
    output = world.renderer_output("/Color", "/Product")
    output.close.side_effect = RuntimeError("failed drain")
    simulation.close.side_effect = RuntimeError("close failed")
    with pytest.raises(RuntimeError, match="close failed") as failure:
        world.close()
    assert any("Renderer output cleanup also failed" in note for note in failure.value.__notes__)
    output.close.assert_called_once()
    local_context.close.assert_not_called()
    assert world.renderer_output_factory is None


def test_close_releases_the_stage_before_reporting_output_failures() -> None:
    """Close the simulation and stage even when a cached output fails, then raise the output failure."""
    world = _world()
    local_context, simulation = world.local_context, world.simulation
    world.renderer_output_factory = lambda path, product: Mock()
    output = world.renderer_output("/Color", "/Product")
    output.close.side_effect = RuntimeError("failed drain")
    with pytest.raises(ExceptionGroup, match="Renderer output cleanup"):
        world.close()
    simulation.close.assert_called_once()
    local_context.close.assert_called_once()
    assert world.simulation is None


def test_probe_lends_cached_outputs_and_closes_temporary_ones() -> None:
    """Inspect outputs without growing the cache, reusing a cached output and closing a temporary one."""
    world = _world()
    with world.renderer_output_probe("/Color", "/Product") as output:
        assert output is None
    world.renderer_output_factory = lambda path, product: Mock()
    with world.renderer_output_probe("/Color", "/Product") as temporary:
        temporary.close.assert_not_called()
    temporary.close.assert_called_once()
    assert world._renderer_outputs == {}  # noqa: SLF001 - the probe must not cache
    cached = world.renderer_output("/Color", "/Product")
    with world.renderer_output_probe("/Color", "/Product") as output:
        assert output is cached
    cached.close.assert_not_called()
