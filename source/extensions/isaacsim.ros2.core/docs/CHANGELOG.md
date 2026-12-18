# Changelog

## [1.15.7] - 2026-12-17
### Fixed
- Included missing OpenSSL, Orocos KDL, EmPy, CycloneDDS and Zenoh-C notices on Linux and Windows, plus TinyXML2 on Windows.

## [1.15.6] - 2026-12-16
### Security
- Updated the bundled Linux ROS 2 Jazzy and Lyrical runtimes to use OpenSSL 3.5.10 on x86-64 and ARM64.

## [1.15.5] - 2026-12-03
### Fixed
- Dynamic messages with `wstring` fields no longer crash on write; values are written and read as UTF-8 strings.

## [1.15.4] - 2026-12-03
### Security
- Updated the bundled Windows Jazzy and Lyrical runtimes with security fixes for OpenSSL, SQLite, and Python packaging dependencies.

## [1.15.3] - 2026-12-01
### Fixed
- Windows ROS 2 recovery instructions use the bundled extension path and omit commands when Kit cannot resolve that path.

## [1.15.2] - 2026-11-25
### Fixed
- Fixed the fallback path used to load bundled ROS 2 libraries when the system lookup fails.

## [1.15.1] - 2026-11-25
### Fixed
- Lyrical publishers now log a ROS warning when CUDA buffer setup fails and publication falls back to CPU storage.

## [1.15.0] - 2026-11-13
### Added
- Point-cloud messages support organized dimensions on host and CUDA publishing paths.

## [1.14.0] - 2026-11-10
### Added
- Point-cloud messages support setting `is_dense` when retaining invalid returns.

## [1.13.0] - 2026-10-28
### Added
- Image messages support the `nv12` encoding: `step` is the width and data is `width * height * 3 / 2` bytes.

### Changed
- Image `nv21` data is now sized at 1.5 bytes per pixel and `nv24` at 3 bytes per pixel, matching their semi-planar layouts.
- `nv12` and `nv21` images with an odd width or height are rejected.
- `ros2_image_to_buffer`: report `nv12` as unsupported multi-plane YUV.

### Fixed
- Image messages with an unsupported encoding or dimensions are rejected with an error on stderr, and `step`, size, and data are reset instead of keeping the previous frame's layout.

## [1.12.0] - 2026-10-09
### Added
- Native ROSIDL buffer support for Lyrical Image and PointCloud2 publication, with CUDA synchronization, serialized delivery to standard subscribers, and CPU allocation fallback.

### Changed
- Build and stage the Lyrical backend from `nv_ros2_lyrical` and use Python 3.12 headers.
- Preserve a normally sourced Lyrical Python 3.12 environment and select the staged Lyrical runtime when `ROS_DISTRO=lyrical` is set explicitly.
- When `ROS_DISTRO` is unset, Isaac Sim now selects Jazzy on Ubuntu releases before 26.04 and Lyrical on Ubuntu 26.04 or newer and other Linux releases.

### Fixed
- Build Windows ROS 2 checks with generated interface include paths and preserve the selected ROS distribution when launching tests.

### Removed
- Remove bundled ROS 2 Humble dependencies, backends, and staging.

## [1.11.3] - 2026-10-05
### Fixed
- Preserve nanosecond timestamps when converting floating-point seconds into ROS 2 message headers and clock messages.

## [1.11.2] - 2026-09-23
### Fixed
- Handle unavailable render-product and OS metadata in ROS 2 helper APIs.

## [1.11.1] - 2026-09-23
### Fixed
- `camera_info_utils.compute_relative_pose`: return the true relative rotation for verged and tilted stereo rigs. The rotation is now read directly from the relative transform instead of being round-tripped through Euler angles, which were emitted in degrees but consumed as radians and silently corrupted stereo `CameraInfo` extrinsics.

## [1.11.0] - 2026-07-23
### Added
- `Ros2ContextHandle.getDomainId`: add an API for querying the effective ROS domain ID.

## [1.10.2] - 2026-07-20
### Changed
- Renamed C++ headers from `.h` to `.hpp`; update downstream include directives.

## [1.10.1] - 2026-07-15
### Added
- `ROS2TestCase.simulate_until_condition`: add an optional timeout failure message for predicate-based waits.

## [1.10.0] - 2026-07-13
### Added
- `python.sh` and `python.bat` now match `isaac-sim.sh` and `isaac-sim.bat` by automatically configuring bundled ROS 2 libraries when no ROS environment is set; pass `--no-ros-env` to disable this behavior.

## [1.9.6] - 2026-07-10
### Changed
- Staged ROS 2 package metadata and vendor libraries required by ros2_control.

## [1.9.5] - 2026-06-29
### Changed
- Publish ROS 2 utility APIs explicitly and stop publishing the Kit lifecycle class.

## [1.9.4] - 2026-06-12
### Fixed
- `camera_info_utils.compute_relative_pose`: defer the `cv2` import to first use.

## [1.9.3] - 2026-06-10
### Fixed
- `IPCBufferManager` destructor leaked one CUDA virtual address reservation (missing `cuMemAddressFree`) and one exported POSIX file descriptor per buffer on every teardown, and released allocation handles before unmapping them. Tear down in the documented VMM order (unmap, release, address-free) and close the exported file descriptors.
- Dynamic ROS 2 message publishing leaked the previous sequence buffer every tick: `Ros2DynamicMessageImpl::_setArray` re-initialized variable-length array fields without finalizing the prior allocation. Finalize before re-initializing.

## [1.9.2] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings, and update `python_api.md`.

## [1.9.1] - 2026-05-14
### Changed
- Add missing type annotations on `ROS2TestCase` methods and replace a bare `except` in viewport-ready setup

## [1.9.0] - 2026-05-07
### Fixed
- Downgraded bundled Fast-RTPS from 2.6.11 to 2.6.10 in the Humble nv_ros2 linux packages to avoid a regression introduced upstream in 2.6.11.

## [1.8.6] - 2026-04-28
### Changed
- `wait_for_publishers_on_topic` and `wait_for_subscribers_on_topic` now include the last-observed endpoint count in their timeout failure messages to aid flake diagnosis

### Fixed
- Make `Ros2TestBase` use the sourced distro so the test loads the same backend the plugin already initialized.

## [1.8.5] - 2026-04-28
### Fixed
- `read_camera_info()` ignored render product resolution for `opencvPinhole`/`opencvFisheye` lens models, publishing stale `CameraInfo` when the render product was retargeted to a different resolution than the authored `opencv*:imageSize`. Apply the render-product resolution and scale `fx`, `fy`, `cx`, `cy` accordingly.

## [1.8.4] - 2026-04-28
### Fixed
- Raise error if `/exts/omni.replicator.srtx/enabled=true` on non-Linux platforms.

## [1.8.3] - 2026-04-27
### Removed
- Remove the `omni.isaac.ml_archive` and `isaacsim.robot.wheeled_robots` dependencies

## [1.8.2] - 2026-04-24
### Fixed
- Fix joint state publisher writing no position/velocity data when effort retrieval fails

## [1.8.1] - 2026-04-22
### Added
- Added `wait_for_publishers_on_topic` and `wait_for_subscribers_on_topic` helpers to `ROS2TestCase` for waiting on DDS endpoint discovery before asserting on message delivery. Uses wall-clock timeout to handle platforms with no frame rate limiter.

## [1.8.0] - 2026-04-21
### Changed
- Migrated `camera_info_utils` from deprecated `isaacsim.sensors.camera` to `isaacsim.sensors.experimental.rtx` APIs
- Camera info now reads OpenCV distortion coefficients from `OmniLensDistortion` schemata (`OmniLensDistortionOpenCvPinholeAPI`, `OmniLensDistortionOpenCvFisheyeAPI`)
- Removed deprecated `isaacsim.sensors.camera` and `isaacsim.sensors.rtx` dependencies; added `isaacsim.sensors.experimental.rtx` and `isaacsim.sensors.rtx.nodes`
- Removed legacy physical distortion model support (`physicalDistortionModel`, `physicalDistortionCoefficients`)
- Refactored `test_camera_info_utils.py` to use `RtxCamera` and `OmniLensDistortion` schemas

## [1.7.4] - 2026-04-20
### Fixed
- Remove unused isaacsim.sensors.physx dependency

## [1.7.3] - 2026-04-17
### Changed
- Updated internal ROS 2 libraries to support latest simulation interfaces versions (v1.4.0 Humble and v1.5.0 Jazzy)

## [1.7.2] - 2026-04-15
### Fixed
- Fixed handling for fixed-size array types in `ROS2DynamicMessage.cpp` when the input array length differs from the expected size

## [1.7.1] - 2026-04-03
### Fixed
- Added explicit import of `_ros2_core` bindings module for stubgen discoverability
- Added Doxygen `@cond` to hide internal anonymous namespace in `Ros2Distro.hpp`

## [1.7.0] - 2026-04-01
### Changed
- Removed deprecated `isaacsim.core.api` and `isaacsim.core.utils` dependencies
- Replaced `render_product_utils.py` with `ViewportManager` from `isaacsim.core.rendering_manager`

## [1.6.1] - 2026-03-30
### Changed
- Added `LibraryLoader.hpp` include to `Ros2Types.hpp` for SRTX integration support

## [1.6.0] - 2026-03-17
### Changed
- Updated documentation with AI agent.

## [1.5.1] - 2026-03-09
### Fixed
- Hardened subprocess call to avoid shell=True with string concatenation

## [1.5.0] - 2026-02-26
### Added
- CompressedImage message backend

## [1.4.0] - 2026-02-24
### Changed
-  Removed hardcoded ROS 2 distribution checks. Added experimental support for any ROS 2 distribution beyond Jazzy to be sourced and used with Isaac Sim.

## [1.3.1] - 2026-02-20
### Changed
- Fixed ROS 2 service request polling so `takeRequest()` can receive a pending request on its first poll call.
- Added a regression doctest covering first-poll request/response behavior for `Ros2Service`.

## [1.3.0] - 2026-02-01
### Changed
- Removed isaacsim.sensors.experimental.physics dependency

## [1.2.7] - 2026-01-23
### Changed
- Set publish_with_queue_thread extension setting to true

## [1.2.6] - 2026-01-21
### Added
- Added ros2 image buffer utils

## [1.2.5] - 2025-12-23
### Changed
- Added a simulate_until_condition method to simplify test cases

## [1.2.4] - 2025-12-11
### Changed
- Update ros2 test case to wait for viewport to be ready

## [1.2.3] - 2025-12-07
### Changed
- Fix clang tidy issues in cpp code

## [1.2.2] - 2025-11-26
### Changed
- PointCloud2 message backend now optionally supports host-pinned buffer

## [1.2.1] - 2025-11-26
### Added
 - Default setting values to control ROS2PublishImage queue thread optimization.

## [1.2.0] - 2025-11-24
### Added
- Add flag to generateBuffer() to allocate CUDA pinned memory for image buffers

## [1.1.0] - 2025-11-24
### Changed
- Moved handle interface from isaacsim.core.nodes extension to this extension.

## [1.0.2] - 2025-11-20
### Changed
- Use set_lens_distortion_model in TestCameraInfoUtils

## [1.0.1] - 2025-11-07
### Changed
- Update to Kit 109 and Python 3.12

## [1.0.0] - 2025-11-02
### Added
- Initial release of `isaacsim.ros2.core` extension
- Moved core ROS 2 libraries and backend functionality from isaacsim.ros2.bridge to this extension
