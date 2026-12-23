..
   SPDX-FileCopyrightText: Copyright (c) 2026, NVIDIA CORPORATION. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-usd-ovstage-api-python:

==============================
Python guide and API reference
==============================

.. currentmodule:: isaacsim.usd.ovstage

Native APIs take an OVStage stage as its ``ovstage_instance_t`` pointer, as the C++ ``getStagePtr()`` returns it.
:func:`get_stage_pointer` returns the pointer of a Python ``ovstage.Stage``, whose owner keeps it alive while
native code uses it. :func:`borrow_stage` wraps a stage pointer that another owner created, such as a stage a
simulation host lends to a physics participant, in an ``ovstage.Stage`` that never destroys it. While a simulation
runs over the stage, only its native participants, inside their activations, may write a borrowed stage directly;
any other direct write is not recorded, and its value may report a publication time earlier than its write.

A physics engine registers the population descriptions of the data it reads with :func:`register_population`,
which takes ``ovstage.population.Desc`` objects and keeps its own native copy of them until
:func:`unregister_population`. Stages opened or imported later populate the description;
:func:`apply_population` populates it into a stage imported before, which a simulation does for its physics engine
when it starts. The Newton engine, for example, registers ``ovnewton.population_desc()`` under its simulation
name.

OVStage takes USD schemas only before the first population of a process. Every stage function of this package
registers its bundled schemas before it populates. Code that populates a native ``ovstage.Stage`` of its own, such as
with ``ovstage.population.open_usd_with_desc()``, calls :func:`register_bundled_schemas` first, so that the package's
stages can still use the schemas afterwards.

:func:`make_usd_animation` creates a :class:`UsdAnimation` participant that plays the time-sampled USD animation of
a stage imported from USD. Attach it to a simulation before physics and rendering, at the physics rate, and suspend it
together with physics. Unless :attr:`UsdAnimationConfig.start_time_seconds` is set, it starts at the stage's authored
``startTimeCode`` divided by its ``timeCodesPerSecond``. The participant and its configuration load the package's
native bindings on first use.

:func:`declared_strings` lists the string attribute names that Isaac's schemas declare. Population stores their
values as dictionary ids, and this package's reads present those ids as text.

.. autosummary::

    get_stage_pointer
    borrow_stage
    register_bundled_schemas
    register_population
    unregister_population
    apply_population
    get_applied_populations
    make_usd_animation
    declared_strings
    UsdAnimation
    UsdAnimationConfig

.. autofunction:: get_stage_pointer
.. autofunction:: borrow_stage
.. autofunction:: register_bundled_schemas
.. autofunction:: register_population
.. autofunction:: unregister_population
.. autofunction:: apply_population
.. autofunction:: get_applied_populations
.. autofunction:: make_usd_animation
.. autofunction:: declared_strings
.. autoclass:: UsdAnimation
.. autoclass:: UsdAnimationConfig
    :members:
