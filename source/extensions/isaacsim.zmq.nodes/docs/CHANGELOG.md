# Changelog

## [1.1.4] - 2026-12-13

### Fixed

- Include third-party license notices in the Linux ARM64 extension archive.

## [1.1.3] - 2026-11-16
### Fixed
- `ZMQCameraHelper`: detach Replicator writers when the node or its graph is removed during playback.

## [1.1.2] - 2026-11-06
### Changed
- Test the DD100 warehouse ZMQ scene and its camera, wheel joints, and articulation bindings.

## [1.1.1] - 2026-07-20
### Changed
- Renamed C++ headers from `.h` to `.hpp`; update downstream include directives.

## [1.1.0] - 2026-07-14
### Changed
- Depend on the new `isaacsim.zmq.protos` extension for the generated protobuf message library and Python schemas (previously hosted by `isaacsim.zmq.core`).

## [1.0.0] - 2026-07-07
### Added
- Initial release of the ZMQ bridge OmniGraph nodes.
- Publish nodes (PUSH): `OgnZMQPublishClock`, `OgnZMQPublishImage` (raw bytes or zero-copy CUDA IPC), `OgnZMQPublishPose`, `OgnZMQPublishJointStates`.
- Subscribe nodes (SUB, filtered by topic so they can share a port): `OgnZMQSubscribeJointCommand`, `OgnZMQSubscribeUpdatePrimAttribute`.
- `OgnZMQCameraHelper` Python node that attaches the RGB/depth image writers to a render product.
