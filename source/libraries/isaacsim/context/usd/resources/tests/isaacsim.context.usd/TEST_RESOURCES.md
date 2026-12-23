module: isaacsim.context.usd

# Test Resources

This directory is the working directory for C++ tests and the resource root for Python tests of
`isaacsim.context.usd`. The `isaacsim::common::test::resolveResourcePath` C++ helper searches upward
from the process working directory to find this file. The `isaacsim_test.resolve_resource_path`
Python helper resolves paths below this directory.
