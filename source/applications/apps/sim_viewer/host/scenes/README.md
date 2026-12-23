# Viewer scenes

These local scenes open without an asset server.

- `falling_cube.usda`: the default scene. A rigid cube falls onto the ground. The scene also
  has the `/World/ViewportCamera` camera and the `/Render/Viewport` render product.
- `pyramid.usda`: a pyramid of 1,015 stacked rigid blocks. The `benchmarks.viewer.pyramid` and
  `benchmarks.viewer.pyramid_multiprocess` benchmarks open this file, so a change to it changes their
  workload.

See the [user guide](../../docs/guide.rst) to open a scene.
