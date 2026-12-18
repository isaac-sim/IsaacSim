# Changelog

## [1.0.1] - 2026-11-30
### Fixed
- Bundle zlib 1.3.2 (`cmeel-zlib`) in the extension's pip prebundle. The extension previously copied zlib from the USD dependency, which no longer ships it, and failed to start.

## [1.0.0] - 2026-07-14
### Added
- Initial release. The protobuf message schemas (`Clock`, `Image`, `Pose`, `JointStates`, `JointCommand`, `UpdatePrimAttribute`) and their generated C++/Python bindings, split out of `isaacsim.zmq.core` into a dedicated `isaacsim.zmq.protos` extension.
