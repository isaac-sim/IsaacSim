.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

C++ guide
=========

.. isaacsim-libraries-api-guide-start

Use ``Sensor`` for an implementation that computes samples and ``SensorModel``, the sensor model
for one applied schema, to construct instances from a simulation data context and a
``SensorSpec``. ``Sample`` contains named tensors. The provider owns sampling schedules and serves
these values to consumers.

``Strings.hpp`` converts between standard C++ strings and OVSensors string views, which borrow their
source storage, and names OVSensors statuses for messages.

``SensorModels`` (``Sensor.hpp``) is the list of models that one provider serves, one for each
applied schema.

``SensorProvider.hpp`` is the contract between a sensor library and a sensor participant. A library
creates its provider, a ``SensorProvider`` that pairs the OVSensors bundle with the function that
destroys it, and returns it in a ``SensorProviderHandle``. The handle destroys the provider unless
someone takes it: a participant takes the handle by move and destroys the provider after its
OVSensors instance, so the participant depends on no sensor library. ``get()`` inspects the held
provider, and ``release()`` takes it out for a caller that destroys it itself. The Python bindings
bind the same handle.
