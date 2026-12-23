# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Register JPEG and PNG image routes and let each request select one for a remote consumer."""

# [start-negotiate]
from isaacsim.viewports.presentation import (
    Deployment,
    FrameEncoder,
    PresentationOffer,
    PresentationRegistry,
    PresentationRequest,
)

jpeg = PresentationOffer("http", "jpeg", lossless=False, alpha=False)
png = PresentationOffer("http", "png")

registry = PresentationRegistry()
registry.register(jpeg, lambda quality=90: FrameEncoder("jpeg", quality=quality))
registry.register(png, lambda: FrameEncoder("png"))

consumer = (jpeg, png)
offer, encoder = registry.open(consumer, deployment=Deployment.REMOTE, options={"quality": 75})
print(offer.codec)  # jpeg
encoder.close()

offer, encoder = registry.open(
    consumer, deployment=Deployment.REMOTE, request=PresentationRequest(lossless=True, alpha=True)
)
print(offer.codec)  # png
encoder.close()
# [end-negotiate]

assert offer == png and encoder.encoding == "png"
assert registry.offers == (jpeg, png)
assert registry.open(consumer, deployment=Deployment.REMOTE)[0] == jpeg
try:
    registry.open((jpeg,), deployment=Deployment.REMOTE, request=PresentationRequest(lossless=True))
except ValueError:
    pass
else:
    raise AssertionError("A lossless request fell back to a lossy route")

# [start-negotiate-offers]
from isaacsim.viewports.presentation import negotiate

shared = PresentationOffer("shared_cpu", "none")
offer = negotiate((png, shared), (png, shared), deployment=Deployment.LOCAL)
print(offer.transport)  # shared_cpu
# [end-negotiate-offers]

assert offer == shared
assert negotiate((png, shared), (png, shared), deployment=Deployment.REMOTE) == png
