module: isaacsim.simulation

# Test Resources

This directory is the working directory for C++ tests of `isaacsim.simulation`. The
`isaacsim::common::test::resolveResourcePath` C++ helper finds this file below the process working
directory.

- `world_state_serves.txt`: what a simulation read of its own run, read by read, for the test
  "World State serves what a simulation published as the simulation reads it, at every time,
  across growth" of `tests/cpp/Simulation.cpp`, which compares World State's reads of the published
  state with it. One line per read or table, keyed by the run's phase, the reader, the selection,
  the requested attributes and the time; each holds the status code, or the values (dtype, shape and
  each number in its shortest round-trip form) with one publication time per row, or a table's
  time, paths and columns with their absent rows. It was recorded from `Simulation::read`,
  `readWithTimestamps` and `readAttributes` of that test's run, which were removed later (the
  simulation now handles the lifecycle only), after checking that World State's
  reads gave the same text, so that the test does not depend on those calls. Record it again only
  for a documented change of what a simulation publishes: run the test with
  `ISAACSIM_RECORD_SIMULATION_GOLDENS` set to a directory, which writes World State's reads there,
  and copy the file here.
