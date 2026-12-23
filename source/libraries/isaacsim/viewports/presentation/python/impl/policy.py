# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Negotiate presentation from installed providers and endpoint capabilities."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import astuple, dataclass
from enum import Enum

from isaacsim.viewports.presentation.bindings import _bindings


class Deployment(str, Enum):
    """Verified relationship between producer and consumer."""

    IN_PROCESS = "in_process"
    LOCAL = "local"
    REMOTE = "remote"


@dataclass(frozen=True)
class PresentationOffer:
    """One provider-supported route; no codec or transport is implied by renderer choice.

    Args:
        transport: Transport identifier, such as ``"shared_cpu"`` or ``"http"``.
        codec: Codec identifier, or ``"none"`` for unencoded data.
        memory: Memory domain of the delivered image.
        lossless: Whether the route preserves image values exactly.
        alpha: Whether the route preserves alpha.
    """

    transport: str
    codec: str
    memory: str = "cpu"
    lossless: bool = True
    alpha: bool = True


@dataclass(frozen=True)
class PresentationRequest:
    """Consumer policy. Explicit requests fail instead of silently degrading fidelity.

    Args:
        transport: Required transport, or ``"auto"``.
        codec: Required codec, or ``"auto"``.
        lossless: Whether the route must preserve image values exactly.
        alpha: Whether the route must preserve alpha.
    """

    transport: str = "auto"
    codec: str = "auto"
    lossless: bool = False
    alpha: bool = False


def _offer_tuple(offer: PresentationOffer, name: str) -> tuple[str, str, str, bool, bool]:
    """Convert one offer to the native (transport, codec, memory, lossless, alpha) tuple.

    Args:
        offer: Offer to convert.
        name: Argument name used in the error message.

    Returns:
        The offer fields in order.

    Raises:
        TypeError: ``offer`` is not a ``PresentationOffer``.
    """
    if not isinstance(offer, PresentationOffer):
        raise TypeError(f"{name} must be a PresentationOffer, got {type(offer).__name__}")
    return astuple(offer)


def _offer_tuples(offers: Iterable[PresentationOffer], name: str) -> list[tuple[str, str, str, bool, bool]]:
    """Convert offers to the native (transport, codec, memory, lossless, alpha) tuples.

    Args:
        offers: Offers to convert.
        name: Argument name used in the error message.

    Returns:
        One tuple per offer, in order.

    Raises:
        TypeError: An item is not a ``PresentationOffer``; the message names its index.
    """
    return [_offer_tuple(offer, f"{name}[{index}]") for index, offer in enumerate(offers)]


def _request_tuple(request: PresentationRequest) -> tuple[str, str, bool, bool]:
    """Convert a request to the native (transport, codec, lossless, alpha) tuple.

    Args:
        request: Request to convert.

    Returns:
        The request fields in order.

    Raises:
        TypeError: ``request`` is not a ``PresentationRequest``.
    """
    if not isinstance(request, PresentationRequest):
        raise TypeError(f"request must be a PresentationRequest, got {type(request).__name__}")
    return astuple(request)


def negotiate(
    offers: Iterable[PresentationOffer],
    consumer: Iterable[PresentationOffer],
    *,
    deployment: Deployment | str,
    request: PresentationRequest = PresentationRequest(),
) -> PresentationOffer:
    """Choose a mutually supported route without granting access from client-provided locality.

    The caller establishes locality and authorizes the session before negotiation. Providers
    advertise only routes they can actually create, including compatible devices and handles.
    An offer qualifies when the deployment allows its transport, an identical offer is in
    ``consumer``, and it meets every explicit requirement of ``request``. The earliest transport in
    the deployment's preference order wins, then the earliest codec in the order ``none``,
    ``h264``, ``av1``, ``jpeg``, ``png``; the first offer wins a tie.

    Args:
        offers: Routes supported by installed producer providers.
        consumer: Routes the consumer can present.
        deployment: Verified relationship between producer and consumer, as a ``Deployment`` or its value.
        request: Transport, codec, and fidelity requirements.

    Returns:
        The preferred compatible offer from ``offers``.

    Raises:
        TypeError: An offer is not a ``PresentationOffer`` or ``request`` is not a ``PresentationRequest``.
        ValueError: ``deployment`` is not a ``Deployment`` value, or no offer qualifies.
    """
    offers = tuple(offers)
    index = _bindings.negotiate(
        _offer_tuples(offers, "offers"),
        _offer_tuples(consumer, "consumer"),
        Deployment(deployment).value,
        _request_tuple(request),
    )
    return offers[index]
