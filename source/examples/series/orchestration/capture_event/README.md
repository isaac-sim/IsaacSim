<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Capture on an event

This example drops a cube onto a ground plane. It saves one rendered PNG when the cube first makes
contact. You can also trigger the capture after a selected number of physics frames. This extends
the falling cube example (`orchestration.falling_cube`) with a camera sensor, rendered by a sensor
participant, and a reactive participant that saves the image.

The example runs without a window. You must have an NVIDIA GPU for rendering. Physics uses CPU
dynamics and MBP broadphase.

## Run

The default run writes `contact.png`. Add `--after-frames 15` to capture frame 15 as
`frame_0015.png`. Both images are 480 × 320 pixels. Use `--output /tmp/cube-contact` to select an
output directory. The default renderer is OVRTX. `--backend lite.gl` selects OpenGL, and `--backend lite.vk`
selects Vulkan, with the same event-driven workflow; this example shows the same sensor rendered by
each renderer library. To use a new temporary directory, omit `--output`. The example prints the
directory path. It replaces existing captures with the same filename in the selected directory.
First-use renderer shader initialization can take several minutes.

`--after-frames N` selects the frame-count trigger instead of the contact trigger. Frames here mean
completed physics steps at 60 Hz. Time zero is step zero, so frame 15 captures the state at
0.25 seconds. The default contact run lasts two simulated seconds. Frame-count runs continue for
five steps after the requested frame. Each run captures once.

## How the event reaches the image

Physics and the detector run at 60 Hz. When an event occurs, the participants run in this order:

1. **Physics** advances the cube and publishes its transform to the stage.
2. **Detector** samples the cube's contact forces after physics, or counts completed physics steps. On the first
   matching step it publishes a capture event.
3. **Camera**, a sensor participant of `isaacsim.sensors.participant`, reacts to that event, renders the newly
   published pose through ovsensors, and publishes the image as the camera's `LdrColor` sensor output.
4. **Capture** reacts to the camera's publication, reads the frame with `read_output_frames`, and saves the PNG.

The contact trigger uses a nonzero measured contact force, rather than a height threshold or a
predicted landing time. Only the cube and ground can collide in this scene. The detector publishes
once, so continued contact does not produce more captures.

Both rendering and capture use reactive scheduling:

```python
simulation.attach_participant("camera", camera, position=3, reactive=True, trigger_producers=["detector"])
capture_participant = PythonParticipant(capture)
simulation.attach_participant(
    "capture", capture_participant, position=4, reactive=True, trigger_producers=["camera"]
)
```

The camera creates its renderer at startup and renders nothing during the initial time-zero
activation. After that, only detector publications activate it. The camera prim is a sensor
(`OmniSensorAPI`), and its render product names the chosen renderer's ID as its provider token. The
camera samples at its own frame rate, which the example authors as the physics rate, so every event
step is a sample time. Its one activation steps the renderer from the previous activation to the
event, and the participant publishes the newest frame the renderer returns. The activation may take
as long as the simulation allows, which covers the renderer's first, cold frame.

The event is a stage data publication. Because the cube starts above the ground in this scene, the
capture generator yields during its initial time-zero activation, then resumes when the camera
publishes. Its later position makes sure that the camera finishes the matching frame before the
generator reads the pixels.

The capture records the frame's end time with the event time, and `test.py` checks that they
match, so that an older image cannot silently satisfy the capture. A consumer positioned before its
trigger producer would instead activate one nanosecond later and fail this check. The runtime owns
the worker thread, propagates exceptions, and closes the generator when the simulation closes.

## Test

The tests cover ground contact, frame 15, and frame 1 with each of the three renderers. They examine trigger
timing, cube height, matching render metadata, a single output file, and a valid PNG with a
nonuniform image.
