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

.. _isaacsim-sensors-participant-failures:

===============================
Handle sensor and step failures
===============================

A failure can stop one sensor or a whole step. The participant handles these cases at two levels,
so that one broken sensor does not stop the simulation. This page describes what the participant
publishes and when it stops the simulation.

One sensor fails
================

A sensor can fail when, for example, its rigid body has no physics state. The participant then
invalidates the current frame of each RenderVar of the sensor: ``sensor:frame:valid`` becomes false,
``sensor:frame:frameId`` advances, and every tensor field is marked missing. The other sensors keep
publishing. The participant logs the reason once, until the sensor recovers; the stage does not hold
it.

These cases invalidate frames in the same way:

* A sensor that has no valid output yet, for example at its first step, invalidates its frames.
* A frame that fails validation (see :ref:`isaacsim-sensors-outputs`), for example one in which a
  field changes its type, invalidates its RenderVar. The participant logs each distinct reason once
  until the RenderVar publishes a valid frame.
* An output that has no data in a frame invalidates the RenderVars that select it: an output that
  the frame lacks, one whose map fails for a reason of the frame (see
  :ref:`isaacsim-sensors-participant-statuses`), one whose producer failed or has not finished, and
  one whose mapping needs a CUDA wait. A renderer can list an output it has nothing for, such as a
  deferred Wpm lidar between the ends of its scans. The sensor's other outputs, and the other
  sensors, publish. The participant logs each distinct reason of a sensor once, and each failed map
  at verbose level. The step itself succeeded, so this does not count toward ``maxFailedSteps``.

A whole step fails
==================

All sensors of a participant share one OVSensors instance: one step, one clock and one reset. A
provider that fails a step of its own sensors fails only their result groups, as above, and the
other providers' sensors publish. These cases fail the whole step: the participant invalidates the
frames of every sensor, logs the failure once until a step succeeds, and continues.

* The fetch fails (``OP_FAILED``), for example because a provider returns a malformed or failed
  result set.
* The fetch misses the activation's deadline. The step stays pending, and the participant retires it
  later and drops its results. A provider that reads its inputs when a step is fetched computes a
  late step from newer data, so the participant steps nothing while the late step is pending, and
  resets the sensors after it retires it.
* The step needs a reset of the providers again right after one.

An activation that only waits, for a timed-out step or for a reset of the providers, invalidates
the frames of every sensor in the same way, but does not count as a failed step.

A provider requires a reset when it answers ``RESET_REQUIRED`` to a step, a map, a create or a
cleanup call. A reset joins every provider at one time, so every sensor that keeps history restarts
it. The participant waits until no step is pending and no output mapping or sensor waits for its
cleanup to be repeated. It then resets every provider to the start time of the activation and steps
again. A reset that does not finish in time stays pending, and later activations finish it at the
same time; it is then followed by a reset to the activation's own start when that differs. When a
step times out after a reset in the same activation, the next reset runs in an activation of its
own, to that activation's end, and steps nothing, so the step after it has the whole deadline.

An activation that adds or removes sensors and has less of its deadline left than the last
published step took, or than half the deadline, does not step: it writes nothing, so the stage
keeps the sensors' frames, and the next activation steps over both intervals, so the sensors keep
their history. An activation with no sensor to step waits for nothing, so a later wait starts its
own clock, and the providers reset before the next activation that steps a sensor.

These also fail the activation, because the participant cannot publish correctly after them: a
failure to store the writes in the stage, and a result set that does not hold exactly one group for
each sensor. A fixed-rate activation whose time the participant's ``Cadence`` refuses fails too.

.. _isaacsim-sensors-participant-cleanup:

Cleanup and close
=================

When a provider's cleanup fails to release a step, unmap an output or destroy a sensor, the
participant repeats the call with the same handle, as OVSensors requires, up to
``maxCleanupRetries`` times in a row:

* A release is repeated at the next activation.
* An output whose unmap fails keeps its mapping, which the participant unmaps again after the
  activation's maps and at the start of the next ones. Until it succeeds, the providers do not
  reset, but products are still added and removed.
* A sensor whose destroy fails is destroyed again at each activation and by each call of
  ``close()``, and its product is served again only once it is.

``close()`` finishes a pending reset before it destroys the sensors. While the reset is still
running, or fails with a status that leaves it pending, ``close()`` returns an error and can be
called again; a reset that fails terminally (``OP_FAILED``) is logged and teardown continues.
``close()`` also asks to be called again while a cleanup call is repeated or destroying the
OVSensors instance fails. The destructor calls ``close()`` for at most ``destructorWindow``, then
leaks what is left whole: the instance, its providers, and the world state that holds the stage
open, so the stage cannot be closed under it.

Limits
======

The participant keeps the simulation running through short failures. It stops the simulation when a
failure continues. These options of ``SensorParticipantOptions`` set the limits:

.. list-table::
   :header-rows: 1
   :widths: 22 12 66

   * - Option
     - Default
     - Effect
   * - ``deadline``
     - 10 s, at most 3/4 of the activation timeout
     - Deadline of an activation's reset, step, fetch and maps, from its start. A slower step is
       dropped as stale and retired later.
   * - ``firstStepDeadline``
     - 3/4 of the activation timeout
     - The deadline of an activation that steps a sensor for the first time, which also covers
       creating the sensors of that activation. The default is ``deadline`` when that is longer, and
       in a joined process, which does not know its host's timeout.
   * - ``waitLimit``
     - 30 s
     - The activation fails when it has waited longer than this time for a timed-out step or a
       pending reset.
   * - ``maxFailedSteps``
     - 10
     - The activation fails when more than this number of consecutive steps fail.
   * - ``maxResets`` and ``resetWindow``
     - 10 and 100
     - The activation fails when more than ``maxResets`` of the last ``resetWindow`` activations
       needed a reset of the providers: after a timed-out step, or because a step, a map, a create,
       a cleanup call or a reset asked for one. A clock alignment (after a resume, at a time-zero
       activation, or with no sensor) does not count.
   * - ``maxResumeRetries``
     - 10
     - The activation fails when a product's RenderVars could not be resumed more than this number
       of times in a row.
   * - ``maxCleanupRetries``
     - 10
     - How many times in a row a provider's cleanup may fail one handle; one more fails the
       activation, or ``close()``.
   * - ``closeWait``
     - 1 s
     - How long ``close()`` waits for a running step or reset before it asks to be called again.
   * - ``destructorWindow``
     - 30 s
     - How long the destructor retries ``close()`` before it leaks what it could not release.

``initializeNative`` refuses a deadline that is not below the host's activation timeout. In
Python, ``make_participant`` takes the limits as keywords: ``deadline``, ``first_step_deadline``,
``wait_limit``, ``close_wait`` and ``destructor_window`` in seconds, and ``max_failed_steps``,
``max_resets``, ``reset_window``, ``max_cleanup_retries`` and ``max_resume_retries`` as counts.

The simulation's startup timeout controls initialization. Participant deadlines do not
apply. During ``initializeNative``, the participant attaches its OVSensors instance to the
stage and OVRTX compiles shaders. With an empty shader cache, this took about two minutes
for one camera. Increase ``startup_timeout_ns`` above the default of 60 seconds if the
renderer starts with an empty cache.

.. _isaacsim-sensors-participant-statuses:

Outcome of each status
======================

The participant handles the statuses of OVSensors calls as this table gives. Any other status fails
the activation, or makes ``close()`` return an error.

.. list-table::
   :header-rows: 1
   :widths: 24 76

   * - Call
     - Outcome of each status
   * - Create a sensor
     - ``INVALID_ARGUMENT`` or ``NOT_SUPPORTED``: the provider refuses the product (see
       :ref:`isaacsim-sensors-participant-api-python`). ``BUSY`` or ``OP_FAILED``: the product is
       tried again at the next activation. ``RESET_REQUIRED``: the providers reset, also when no
       sensor is served, and the product is created after the reset.
   * - Step
     - ``RESET_REQUIRED``: the providers reset, and the activation steps once more.
   * - Fetch
     - ``OP_FAILED`` or ``TIMEOUT``: the whole step fails. After ``TIMEOUT``, the step stays
       pending.
   * - Map an output
     - ``OP_FAILED``, ``TIMEOUT``, ``BUSY`` or ``NOT_SUPPORTED``: the RenderVars that select the
       output are invalid in this frame. ``RESET_REQUIRED``: the same, and the providers reset
       before the next step.
   * - Reset
     - ``TIMEOUT``: the reset stays pending. ``BUSY``: cleanup that a failed map left is pending;
       the reset starts nothing, and a later activation tries it again. ``OP_FAILED``: the reset is
       needed again at the next activation, and counts toward ``maxResets``.
   * - Release a step, unmap an output, destroy a sensor
     - ``INVALID_HANDLE``: the call counts as done, and a release answered so is logged once.
       ``BUSY``, ``OUT_OF_MEMORY``, ``OP_FAILED``, ``RESET_REQUIRED`` or ``INTERNAL``: a provider's
       cleanup failed, and the call is repeated (see :ref:`isaacsim-sensors-participant-cleanup`).
       ``RESET_REQUIRED`` also resets the providers before the next step.
   * - Destroy the instance
     - Any status but ``INVALID_HANDLE``: ``close()`` returns an error and can be called again.
