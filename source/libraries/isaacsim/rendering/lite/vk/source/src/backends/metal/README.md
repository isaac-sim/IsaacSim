# Metal backend (`lite.mtl`)

`renderer.mm` implements the shared `RenderBackend` contract for macOS with
native Metal. Configure with `-DOVR_BACKEND=lite.mtl`; CMake compiles the `.metal`
shaders into an embedded library. The backend supports offscreen scene rendering,
diffuse and Lit shading, texture and light uploads, retained color output, and
depth capture. It currently supports one sample per pixel. The
[backend contract](../../../docs/backend-interface.md) describes frame ownership
and coordinate conventions.

Viewport authoring is incomplete on Metal. `capabilities()` does not advertise
GPU selection, selection outlines, debug lines, wireframe, or mesh edges, and
submitting those requests fails explicitly. Environment visibility, motion
readback, DMA-BUF output, and native GPU interop are also unavailable. These
limits are enforced at submission rather than silently dropping requested work.
The Vulkan backend implements the Linux authoring paths; its test results do
not qualify Metal.

Metal compilation, runtime rendering, output lifetime, picking/line feature
work, and performance still require a macOS machine for validation. No Mac
hardware support claim follows from Linux-only builds. The portable C++ API and
renderer package can be built for Metal, but the full flat authoring viewport
requirement remains open until the missing authoring passes and Mac checks pass.
