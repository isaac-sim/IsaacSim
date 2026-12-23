..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

.. _isaacsim-context-usd:

====================
isaacsim.context.usd
====================

Use ``UsdContext`` from ``isaacsim.context.usd`` to read and edit a USD stage. Choose the
:ref:`OpenUSD <isaacsim-usd-openusd>` or :ref:`OVStage <isaacsim-usd-ovstage>` adapter when
you create the context. Both use the same stage interface
(``isaacsim::common::interfaces::IStage``). C++ operations report failures through ``Result``.
The Python bindings raise ``StatusError`` on failure.

Pass the context to the ``isaacsim.client`` wrappers and functions
(:ref:`stage <isaacsim-client-stage>`, :ref:`prims <isaacsim-client-prims>`,
:ref:`physics <isaacsim-client-prims-physics>`, :ref:`materials <isaacsim-client-prims-materials>`,
and :ref:`utils <isaacsim-client-utils>`). The context exposes both authored and generated
attributes. Generated attributes include the prim type, children, applied schemas, and
transforms. They let clients traverse and edit the stage through the common interfaces.

Use ``attach`` to work with a stage that other code owns. For direct backend calls, use
the stage identifier or native stage pointer.

Simulation stage convention
---------------------------

OVStage requires a Z-up stage with units in meters and kilograms. See the
:ref:`simulation stage convention <isaacsim-libraries-conventions-stages>`. Both ``attach``
and ``create`` from a file or serialized USD check these settings. If the check fails, the
operation reports ``INVALID_ARGUMENT`` (``StatusCode::eInvalidArgument`` in C++) and logs
which metadata to set. The context stays empty. If ``create`` opened the stage, it closes it.

Use OpenUSD to open or attach a stage for inspection or conversion without these checks.

An empty ``create`` authors the convention on both backends. The ``"up-axis"``,
``"meters-per-unit"`` and ``"kilograms-per-unit"`` stage parameters accept only ``"Z"`` and 1.

Reading and writing articulation properties
-------------------------------------------

Use the wrapped prim paths to request an articulation field. For example,
``articulation:dof-limits`` returns an array shaped ``(articulations, DOFs, 2)``.
The last axis holds the lower and upper limits. Revolute limits are in radians. The USD
context locates each articulation root below or at its wrapped prim and resolves joints
and links in breadth-first namespace order. ``articulation:dof-paths`` identifies the joints
corresponding to the columns. Selected articulations must have the same numbers of
DOFs, joints and links.

A full write replaces the field on all selected members. Use the prim wrapper's DOF
or link indices to edit individual members. It sends the corresponding ``:masked`` field
so that the stage authors just the selected properties. For example, setting the upper
limit on one joint preserves the lower limit and leaves other joints' authored opinions
untouched. Friction and drive-envelope properties read as zero on joints without their corresponding API.
Standalone OVStage reports a missing authored drive gain as an absent attribute. A finalized
local context can resolve that gain from its USD schema default.

Armatures and DOF velocity limits follow the precedence that the PhysX parser applies. A
positive ``physxJointAxis:<axis>:armature`` wins over ``newton:armature``, and the legacy
``physxJoint:armature`` is ignored. The first finite value of
``physxJointAxis:<axis>:maxJointVelocity``, ``newton:velocityLimit`` and the legacy
``physxJoint:maxJointVelocity`` sets the limit; without one, the joint is unlimited. A write
authors ``newton:armature`` or ``newton:velocityLimit``, applying ``NewtonJointAPI``, and gives
the same value to a per-axis opinion that would otherwise take precedence. A legacy limit masks
only an unlimited Newton value, so an unlimited write also sets it.

The stage resolves the DOFs of revolute and prismatic joints only. A DOF field of an
articulation containing a spherical or generic (D6) joint fails with ``NOT_SUPPORTED``; read
it from the physics engine while it simulates. Joint and link fields remain available.
``Query().has()`` on an articulation field selects the articulation roots, not their ancestors.

Reading ``rigid-body:masses``, ``rigid-body:inv-masses`` or ``rigid-body:densities`` never
authors the stage: a prim without the attribute reports zero, or ``1e8`` as its inverse mass,
including while a simulation runs over the stage without publishing that body's mass.
``Query().has()`` on these fields selects prims with ``PhysicsRigidBodyAPI`` or
``PhysicsMassAPI``. ``rigid-body:transforms`` and ``articulation:root-transforms`` are float32,
as physics engines report them.

When a simulation owns the OVStage stage, an articulation edit is the run's input of every USD
attribute it maps to, as one input, all or none: setting both limits on a joint, a drive field
of an articulation that mixes revolute and prismatic joints, or an armature or velocity-limit
write that must also rewrite a per-axis opinion, or a legacy limit for an unlimited request. The
run's input takes attribute values only, so no schema is applied for them.

.. _isaacsim-context-usd-writes-during-a-run:

Writes during a run
-------------------

A ``UsdContext`` edits the stage; use a ``LocalContext`` for live physics commands.

PhysX reads the UsdPhysics and PhysX attributes of the stage, such as drive targets and gains, mass
and density, gravity, and limits, when it attaches. An edit of one of them after the run's first
start stays on the stage and takes effect at the next attach, in a new run on the stage. A
transform edit of a dynamic body during a run does not move the body. The live path during a run
is the engine attributes (``articulation:dof-position-targets``, ``rigid-body:masses``, and so on),
written through a ``LocalContext`` or ``RemoteContext`` or through the ``isaacsim.client.prims``
setters, such as ``Articulation.set_dof_position_targets``. A stage-free remote client's stage write
lands on the host's stage and follows the same rule.

The units of the two paths differ. The stage attribute ``drive:angular:physics:targetPosition`` is
in degrees; the engine attribute ``articulation:dof-position-targets`` is in radians. A
``UsdContext`` converts a write of the engine attribute to degrees, but a program that writes the
stage attribute directly, or that writes the engine attribute through a ``LocalContext``, must use
the unit of the attribute it names.

During a run, an untimed ``UsdContext`` write of data that a running physics engine owns but does
not publish back, such as a body's mass or an articulation's drive gains or targets, is input to the
stage. The context reads the new value back after the run's next step. The running engine does not
take it, except where it reads the stage during a run, such as PhysX kinematic targets, and physics
picks it up when it next attaches, in the next run on the stage. A value physics publishes each
step, such as a simulated body's pose, is overwritten by the next step. To change the engine during
the current run, write through a ``LocalContext`` (or a ``RemoteContext``): there an engine write is
a command that physics applies before its next step. On PhysX, a body velocity (``physics:velocity``,
``physics:angularVelocity``) and an articulation's joint state (``articulation:dof-positions``,
``dof-velocities``, ``dof-projected-joint-forces``, ``root-velocities``) are refused with
``PRECONDITION_FAILED`` instead, because physics computes them.

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
