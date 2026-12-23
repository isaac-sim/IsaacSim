# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Provider registration keeps deployment dependencies outside viewport management."""

from __future__ import annotations

from collections.abc import Callable, Iterable, Mapping
from typing import Any

from isaacsim.viewports.presentation.bindings import _bindings
from isaacsim.viewports.presentation.impl.policy import (
    Deployment,
    PresentationOffer,
    PresentationRequest,
    _offer_tuple,
    _offer_tuples,
    _request_tuple,
)


class PresentationRegistry:
    """Native provider registry; only the factory of the selected route runs."""

    def __init__(self) -> None:
        self._native = _bindings.PresentationRegistry()

    @property
    def offers(self) -> tuple[PresentationOffer, ...]:
        """Registered offers in registration order."""
        return tuple(PresentationOffer(*fields) for fields in self._native.offers)

    def register(self, offer: PresentationOffer, factory: Callable[..., Any]) -> None:
        """Register a unique route and the factory that opens its sessions.

        Args:
            offer: Route the provider supports.
            factory: Callable that receives the ``open`` options as keyword arguments and returns a session with a
                ``close()`` method.

        Raises:
            TypeError: ``offer`` is not a ``PresentationOffer`` or ``factory`` is not callable.
            ValueError: An identical offer is already registered.
        """
        if not callable(factory):
            raise TypeError(f"factory must be callable, got {type(factory).__name__}")
        self._native.register(_offer_tuple(offer, "offer"), factory)

    def open(
        self,
        consumer: Iterable[PresentationOffer],
        *,
        deployment: Deployment | str,
        request: PresentationRequest = PresentationRequest(),
        options: Mapping[str, Any] | None = None,
    ) -> tuple[PresentationOffer, Any]:
        """Negotiate a registered route with ``negotiate`` and return a session from its factory.

        Args:
            consumer: Consumer-supported routes.
            deployment: Host-verified relationship to the consumer, as a ``Deployment`` or its value.
            request: Required transport, codec and fidelity.
            options: JSON-compatible options passed to the selected factory as keyword arguments, or None for none.

        Returns:
            The selected offer and the session that its factory returned.

        Raises:
            TypeError: An offer is not a ``PresentationOffer``, ``request`` is not a ``PresentationRequest``,
                ``options`` is not a mapping or holds a value that is not JSON-compatible, or the factory returned an
                object without a callable ``close``.
            ValueError: ``deployment`` is not a ``Deployment`` value, ``options`` holds a non-finite number, or no
                registered offer qualifies.
            RuntimeError: The factory raised.
        """
        if options is not None and not isinstance(options, Mapping):
            raise TypeError(f"options must be a mapping, got {type(options).__name__}")
        fields, session = self._native.open(
            _offer_tuples(consumer, "consumer"),
            Deployment(deployment).value,
            _request_tuple(request),
            dict(options or {}),
        )
        return PresentationOffer(*fields), session
