# Overview

The `isaacsim.common` extension is deprecated. It is kept only so that downstream code that imports it keeps working,
and it will be removed in a future release. No Isaac Sim extension or app depends on it. New code uses Kit's APIs
directly:

| Deprecated API | Replacement |
|---|---|
| `isaacsim.common.logging.Logger` | `carb.log_verbose`, `carb.log_info`, `carb.log_warn`, `carb.log_error` |
| `isaacsim.common.profiling.ovpc.profile(name=...)` | `carb.profiler.profile(zone_name=...)` |
| `isaacsim.common.exceptions.IsaacSimException` | The built-in exception classes |

## Deprecation warning

Each of `isaacsim.common.logging`, `isaacsim.common.profiling.ovpc` and `isaacsim.common.exceptions` logs one
warning the first time a process imports it. The message names the package and its replacement and matches
`*isaacsim.common* is deprecated and will be removed in a future release*`. A test suite that fails on warnings can
exclude that pattern in its `stdoutFailPatterns.exclude` until it migrates.

## Functionality

The extension is pure Python and runs only inside Kit.

- `isaacsim.common.logging.Logger(channel)` submits each record to Kit's Carbonite logging with the channel as its
  source. Pass `capture_source=True` to attach the calling function's file, name and line. `report` also prints
  `[channel] message` to standard output. `is_enabled` and the records follow Kit's global `/log/level` setting;
  per-channel `/log/channels/<name>` thresholds do not apply. `flush()` returns at once.
- The logging configuration names (`configure_global`, `GlobalLoggingConfig`, `ChannelLoggingConfig`,
  `ChannelSettingBehavior`, `ConfigureResult`, `ElapsedTimeUnit`, `OutputStream`) can be imported but raise
  `NotImplementedError` when used. Configure logging with Kit's `/log/*` settings.
- `isaacsim.common.profiling.ovpc.profile` accepts the released arguments and returns the decorated function
  unchanged, so it records nothing. `InstrumentationMode` keeps its members.
- `isaacsim.common.exceptions.IsaacSimException` is a plain `Exception` subclass.

```python
import carb

carb.log_warn("The fallback path was selected")
```
