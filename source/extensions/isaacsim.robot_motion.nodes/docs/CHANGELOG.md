# Changelog

## [0.1.0] - 2026-11-09

### Added
- Create wired controller graphs for existing articulations with joint or spatial goals and optional joint feedback.
- Construct built-in or registered controllers with `CreateController`, and use `ControllerRuntime` to run them.
  The `combined` factory runs a `CombinedController` tree through one runtime.
- Read articulation feedback and compose or merge joint and site states, with timestamp checks for measured and merged data.
- Submit joint drive targets and efforts with `ApplyJointState`, or expose command arrays with `RobotStateToJointCommands`.
