# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `isaacsim.simulation` provides C++ and Python APIs to run, step, pause and stop a simulation on a borrowed
  OVStage stage. The stage must use Z up, meters and kilograms; in C++, `createSimulationStage()` of
  `isaacsim.usd.ovstage` creates such a stage. Close the simulation before creating another on the same stage.
- `isaacsim.simulation` replaces the run-control functions of the removed `isaacsim.foundation.ovsim` and
  `isaacsim.physics.ovsim` `control.simulation` modules. Create a simulation with `make_simulation()` instead of
  calling `initialize()`, then call its `play()`, `step()`, `pause()` and `stop()` methods. `get_parameter()`,
  `set_parameter()` and `invalidate()` have no counterpart on `Simulation`.
- Schedule participants at fixed rates or in response to other participants' writes. Set `output_rate` to
  publish less often than a participant runs. Participants can also connect from other processes.
- Suspend and resume fixed-rate participants while the rest of the simulation runs. In a single process,
  you can also attach or remove fixed-rate participants during a run.
- Use a `SimulationView` to read inputs and publish edits during a participant activation.
  Outside the simulation, use a context over the stage. The simulation records stage inputs by default
  for incremental rendering. Physics-only runs can set `record_stage_inputs=False`.
- `pause()` lets active participants finish. Use `wait_until_paused()` to wait for the pause to take effect.
- Python supports generator-based participants with `PythonParticipant` and optional wall-clock pacing
  with `FrameClock`.
