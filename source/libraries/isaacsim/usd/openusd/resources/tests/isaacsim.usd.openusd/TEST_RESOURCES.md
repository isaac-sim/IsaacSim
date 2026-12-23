module: isaacsim.usd.openusd

# Test Resources

This directory is the working directory for C++ and Python tests of
`isaacsim.usd.openusd`. The `isaacsim::common::test::resolveResourcePath`
helper searches upward from the process working directory to find this file.

`metadata/plugInfo.json` registers `isaacsimTestWeights`, a `float[]` metadata field of attributes, so tests can
author numeric array metadata, which no field that OpenUSD registers holds.
