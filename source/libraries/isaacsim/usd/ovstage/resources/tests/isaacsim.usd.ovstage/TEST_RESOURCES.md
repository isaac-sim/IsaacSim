module: isaacsim.usd.ovstage

# Test Resources

This directory is the working directory for C++ and Python tests of
`isaacsim.usd.ovstage`. The `isaacsim::common::test::resolveResourcePath`
helper searches upward from the process working directory to find this file.

`sensors.usda` tests sensor schema defaults and authored overrides, multiple-apply
firing patterns, depth settings on a camera, and populated RenderVar channels.

`ovrtx_schemas.usda` tests lens distortion, dome and physical lighting, light shaping,
projectors, runtime textures, NuRec types, playback, semantics, RTX settings, and ParticleField defaults.
