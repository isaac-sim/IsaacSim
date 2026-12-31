# Changelog

## [Unreleased]

### Fixed

- Joint damping and friction authored as `newton:damping` and `newton:friction`, as the URDF and MJCF importers
  write them, are exported in `<dynamics>`.

## [7.0.0a2] - 2026-12-21

### Added

- `UsdToUrdfConverter` takes a `urdf_version` (`"1.0"` or `"1.2"`), a `variant_root_prim_path` for nested
  variant selection and a `stage_preprocess` callback.
- The exporter can derive missing passive mimic bounds from the source joints and records inferred limits for
  reimport. Material export records UDIM tile groups for reconstruction.
- Material export copies remote textures beside the meshes. Remote texture names cannot escape the export
  directory.

### Changed

- `UsdToUrdfConverter` ships in the `isaacsim-asset` wheel instead of a Kit extension; the
  `isaacsim.asset.exporter.urdf` import path is unchanged. The Kit extension remains on 6.x.
- Output defaults to URDF 1.2, which writes native capsules and higher-order joint limits and omits unavailable
  effort and velocity limits. Pass `urdf_version="1.0"` for URDF 1.0, which approximates capsules as cylinders
  and writes `100000` for missing effort and velocity limits.
- Geometry, joint offsets and inertial data are exported in SI units. Missing or one-sided required joint limits
  fail the export before an existing file is replaced.

### Fixed

- Different textures with the same filename are exported as distinct files, and mesh materials reference the
  delivered names.
- Geometry below nested rigid bodies and joints is no longer exported with the parent link, rigid links
  targeted through non-rigid descendant frames are kept, and reversed joints and axes point away from the
  articulation root.
