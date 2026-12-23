# Vulkan renderer implementation

`../renderer.h` is the backend's interface. `../renderer.cpp` owns construction,
device diagnostics, resize and factory entry points. This directory implements
that interface; none of its headers are installed.

| Responsibility | Implementation |
| --- | --- |
| Device creation and shutdown | `device.cpp` |
| Buffer/image allocation and queue serialization | `memory.cpp` |
| Geometry upload | `geometry.cpp` |
| Texture upload, allocation pools and reuse | `textures.cpp` |
| Generated material programs and immutable material snapshots | `materials.cpp` |
| Static shader variants and asynchronous pipeline publication | `pipelines.cpp` |
| Visibility, light-buffer and AO resources | `lighting_resources.cpp` |
| Environment depth, source sampling and dirty-region comparison | `environment*.cpp` |
| Depth products and camera selection | `depth_capture.cpp`, `selection.cpp` |
| Debug drawing and scaled output | `debug_output.cpp`, `spatial_output.cpp` |
| Retained exports, readback and completion | `output.cpp`, `readback.cpp` |
| Frame planning, resource preparation, submission and state commit | `frame_submission.cpp` |
| Ordered GPU recording stages | `*_commands.cpp`, `commands.cpp` |
| Retained camera visibility dependencies and reuse | `camera_visibility_state.h`, `camera_commands.cpp` |

`renderer_state.h` defines the private `VulkanBackend::Impl` resource owner and
declares its operations. It contains no pass implementations. `resources.h`
defines retained material/texture/output ownership and small shared helpers.
`pipeline_shaders.h` is the embedded shader registry, included only by pipeline
construction. Ordinary recording or upload edits do not parse those binaries.

`frame_recording.h` defines a stack-scoped recorder. It borrows the prepared
request, draw lists, plans and current frame slot for one submission. Its methods
record commands without submitting or waiting; the caller lists the stages in
execution order. Dynamic culling/front-face state, debug labels and timestamp
indices are shared explicitly across passes. The slot retains all resources
needed after submission. Submission commits histories and revisions only after
successful queue submission, as before.

Camera work can reuse the slot's final GPU commands when its tracked inputs
remain unchanged. See [the dependency and validation contract](../../../../docs/camera-work-reuse.md).

The [optional mesh-shader integration design](../../../../docs/mesh-shader-integration.md)
describes the regional visibility path and its indexed fallback. The
[initial mesh shader check](../../../../docs/mesh-shader-current.md) compares
published geometry at 1×/4×; runtime selection and GPU work generation remain.

The private environment and public depth products share `prepareDepthCapture`
and `recordDepthCapture`. Camera, AO, receiver and color draws share the recorder's
opacity predicate and dynamic draw-state handling. Preserve these common paths
when adding another pass.

Add implementations as normal CMake sources. Keep barriers beside the producer
or consumer they order, and keep stage ordering visible in frame submission.
Do not reintroduce implementation `.inl` inclusion or move pass bodies into the
state header to shorten another file.
