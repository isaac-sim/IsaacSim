# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- C++ and Python examples show how to borrow an OpenUSD or OVStage stage from a `UsdContext` and use it in a
  `LocalContext`.
- Multirate and multiprocess examples in C++ and Python show how to schedule fixed-rate and reactive components
  and run participants over gRPC.
- Python examples show how to run physics in another process, control a simulation remotely and serve multiple
  gRPC listeners from one server.
- Sensor examples schedule contact, IMU and joint state sampling and read frames through a context. A remote
  example samples IMU and contact data in a second process.
- A viewer example opens a USD scene. Application examples add a custom panel and connect a stage tree to a
  property inspector.
- `rendering.lite_vk_shading` changes Vulkan shading and ambient occlusion while rendering.

## [7.0.0a1] - 2026-09-16

### Added

- C, C++, Python, and C++-with-Python hello-world examples demonstrate the public `isaacsim.common.logging` APIs.
- A C++-with-Python JSON pipeline demonstrates `isaacsim.common.string` with `nlohmann_json` and `jsonpointer`.
