# Optional library instrumentation

These patterns use the repository's pinned `ovperf-collector` Python package and its bundled C/C++ SDK. Confirm
the installed wrapper/native APIs match the checkout's dependency pins before using them.
The installed package's `_decorators.py`, `_regions.py`, `sdk/include/ovperf_collector/regions.hpp`, and
`sdk/include/ovperf_collector/ovperf_regions.h` define the behavior described here.

## Select only the required work

Add permanent annotations to production library implementations, not tests, fixtures, test helpers, or test
runners. Validation should exercise the production annotations; it must not add profiling regions to test bodies.

| Requested modes | Behavior after category filtering |
|---|---|
| `NVTX` | Trace ranges when initialized with the NVTX gate enabled; no local duration or recorded series. |
| `RECORD` | Record durations during active collection; recording implies timing. |
| `RECORD \| NVTX` | Both outputs when their respective runtime gates permit them. |
| `TIMING` | Read elapsed host time even without initialization; use only when the caller consumes it. |

`ALL` includes `TIMING` and is the upstream default. Always pass modes explicitly for permanent annotations.
Requesting `TIMING` alone does not export a series. Excluding `TIMING` does not suppress the timing required by
`RECORD`. Filter the requested `RECORD` bit too when disabling recording.

Complete NVTX captures retain individual range durations. Their samples can produce operation distributions
without RECORD. RECORD provides duration samples without an attached profiler. Both measure the annotated host
scope; neither makes an asynchronous submission a device-completion measurement. Choose one evidence source
per distribution when both modes are active, and exclude incomplete ranges and warm-up consistently.

Register a category once per subsystem, such as `isaacsim.physics.manager`, and cache the handle. Categories are
limited to 256 per process, including `default`; do not create one per function, frame, object, or asset. Use stable,
bounded labels such as `PhysicsManager.step`, not paths, timestamps, or frame indices. Categories select operations;
NVTX domains identify trace ownership. Do not treat a category name as an automatically created NVTX domain.

### Name categories and regions consistently

- Use the lowercase dotted public subsystem name as the category, for example `isaacsim.physics.manager` or
  `isaacsim.rendering.manager`. Python and native implementations in the same subsystem share that category.
  Do not add language, source-directory, class, or function suffixes to categories.
- Name whole-method regions `Class.method`, preserving the implementation's spelling. Name free-function
  regions `module.function` so labels such as `update` and `read` are unambiguous.
- Name a phase inside an operation by appending a short, fixed phase name, for example
  `MJCFImporter.import_mjcf.build_meshes`. Add phase regions only for independently useful work.
- Prefer explicit C++ region labels when the function-name macro would omit the class or module. Distinguish
  overloads only when they represent different work, using a fixed descriptive suffix rather than a signature.
- Describe the work inside the scope. A host submission region does not represent asynchronous GPU completion;
  use the corresponding submit, wait, or result-fetch operation name. Keep a region on its starting thread.
- Keep names stable across input changes. Never embed paths, object identifiers, sizes, timestamps, or frame
  numbers in category or region names. Treat renaming an established label as a change to trace consumers.

## Python

Library operations support installation without the collector. Permanent annotations using `NVTX`,
`RECORD`, or both import `ovpc` from `isaacsim.common.profiling` and retain the decorator syntax
shown below. This import supplies the collector when installed and a no-op substitute when absent.
Install `isaacsim-common[profiling]` to get the pinned collector. Configuration must still precede
instrumented imports. Benchmarking requires the collector. Lifecycle owners import the collector directly;
normal library annotations must not introduce another required collector dependency.

For whole synchronous functions, use `@ovpc.profile` with explicit modes and a string category. The application
calls `ovpc.configure` **before importing any decorated modules**, for example:

```python
import ovperf_collector as ovpc

ovpc.configure(modes=ovpc.InstrumentationMode.NVTX)
# Import the instrumented workload after configuration.
```

The library owns only the annotation. For example, in `updates.py`:

```python
from isaacsim.common.profiling import ovpc

@ovpc.profile(name="updates.update_batch", category="isaacsim.physics.manager", modes=ovpc.InstrumentationMode.NVTX)
def update_batch(items):
    for item in items:
        item.update()
```

The effective modes are the intersection of the decorator's requested modes and the application's configured
modes. Configuration defaults to zero. An empty intersection returns the original function, with no wrapper,
category registration, or native loading. Pass the category as a string to preserve that path; constructing a
`Category` beforehand would load native code. The first decoration freezes configuration even when disabled.
Later `configure` calls raise `RuntimeError`; collector shutdown does not reset it. Configure before imports in
each new process. Runtime category filters cannot activate a decorator that returned the original function.
`configure` does not initialize the collector or affect explicit `Region` calls or C/C++ annotations.

Enabled calls allocate independent regions, so recursion and concurrent calls do not share mutable state.
Enabled decorators reject coroutine and generator functions. Place `@ovpc.profile` inside `@classmethod` or
`@staticmethod`. For local `TIMING`, supply `on_timing` on `configure` or `profile`; an effective `TIMING` bit
without a callback fails at decoration. The callback receives `(label, elapsed_seconds)` after successful calls;
the elapsed value can be `None` when filtered. Exceptions from the workload propagate after region cleanup,
without calling the timing callback. `RECORD` alone needs no callback.

Explicit context managers require an installed collector. They are suitable for profiling tools and
benchmark runners that explicitly require it. For a partial function or runtime activation independent of
import order, use a context manager with a cached category:

```python
import ovperf_collector as ovpc

_CATEGORY = ovpc.Category("isaacsim.physics.manager")
_MODES = ovpc.InstrumentationMode.NVTX

def update_batch(items):
    with ovpc.Region("updates.update_batch", category=_CATEGORY, modes=_MODES):
        for item in items:
            item.update()
```

Use direct collector imports only in tools that explicitly require profiling. Permanent library annotations
use the optional import above. Category construction loads native code but does not initialize or start
collection; include that startup cost in import-sensitive evaluations.

Fixed labels avoid the preliminary native query used for callable labels. When a dynamic label is necessary,
pass a callable so disabled instrumentation does not format it. Keep callbacks free of side effects. For a
serial loop, construct one `Region` before the loop and re-enter it each iteration to reuse encoded labels and
native storage. Do not cache one mutable region globally for concurrent or recursive calls. Allocate separate
regions for those calls. Do not span `await`, `yield`, thread handoff, or other suspension points with recording
regions: they require same-thread stack order. Instrument synchronous work between suspension points.

Even a filtered explicit region or enabled decorator incurs Python context-manager and native-call overhead.
Only the startup-disabled decorator has the identity path. For very small operations, annotate the caller's
batch or native implementation instead.

## C++

Use `<isaacsim/common/profiling/Profiling.hpp>` from `isaacsim.common.profiling`. It provides stack-based
RAII annotations that load the optional collector at runtime, so modules never link it. Library modules
get the header and library through `isaacsim_add_instrumentation`. Keep instrumentation in
implementation files; other public headers must not expose collector types.

Register a function-local category with `ISAACSIM_PROFILE_CATEGORY`, then pass explicit modes to
`ISAACSIM_PROFILE_REGION`. Use the repository's `s_k` prefix for the category identifier:

```cpp
#include <isaacsim/common/profiling/Profiling.hpp>

void updateBatch()
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Updates.updateBatch");
    // Perform the batch operation here.
}
```

Add `OVPC_INSTRUMENT_RECORD` when recorded durations are useful. Names and categories use the same conventions
as Python. The name expression is evaluated only when a requested mode is enabled for the category, and may be
a `const char*` or a `std::string`. It is evaluated in the enclosing function, in the declaration that begins
the region, so `__func__` works and temporaries in it stay alive until the collector has read the name. RAII
closes regions on returns and exceptions; keep recording regions on their starting thread and in stack order.
The region macro requires a name and is a statement in a braced scope, never an unbraced `if`, `else` or loop
body; both build modes reject those uses. Wrap a `case` body that opens a region in braces.

For registered modules, call `isaacsim_add_instrumentation(MODULE ... RUNTIME_OWNER isaacsim_common)`.
Private source helpers and tests that compile production sources link `${ISAACSIM_INSTRUMENTATION_TARGET}`.
This supplies the annotation header, the selected compile mode, and the `isaacsim.common.profiling` runtime,
without linking the collector. Do not link `ovperf_collector::ovpc_core` or propagate the SDK's runtime
interface through static helper libraries. The profiling library alone resolves the installed collector.

The application or benchmark runner still owns collector initialization and shutdown. Without the
collector, annotations do no profiling. Availability is fixed at the first profiled native operation;
install the collector before launching the process. Generated Python bindings preload an installed
collector before they load native code, on Linux and Windows, including when it is not installed beside
the Isaac Sim packages. A process that loads annotated native code another way must load the collector
first (for example `ovperf_collector.get_version()`), before any import that can run an annotated
operation; the benchmark runner also preloads it, but only after the application's imports.
Runtime filters select NVTX and recording once it is available.
An installed collector is shared by native and Python annotations.

`OVPC_ENABLE_INSTRUMENTATION=0` removes `ISAACSIM_PROFILE_CATEGORY` and compiles `ISAACSIM_PROFILE_REGION` to
compile-time checks with no code: arguments are not evaluated and categories are not registered, but the name
and braced-scope rules still apply, and the modes and name must be valid in an unevaluated operand (no lambda
expressions under C++17). Under Clang, a lambda capture or an internal helper used only by region modes or
names can warn as unneeded in that mode: mark the helper `[[maybe_unused]]`, and replace the explicit capture
with a capture default (`[&]` or `[=]`). Do not remove the capture, because the enabled build needs it. The
pinned SDK remains a build dependency in either mode. Verify disabled builds at `-O0` and optimized settings,
check that label expressions are not evaluated, and inspect dynamic dependencies for collector references.
Runtime filtering and enabled annotation calls are not zero overhead.

Code built against the installed Isaac Sim SDK uses the same header and macros for optional profiling: link
`isaacsim::common-profiling`, and define `OVPC_ENABLE_INSTRUMENTATION=0` to compile regions out. Any other
collector headers on the include path must match the SDK's major/minor version. Direct SDK
classes and C APIs are for the optional backend and tools that explicitly require profiling; they must not
reintroduce a required collector runtime into ordinary libraries. Such a tool includes
`<ovperf_collector/regions.hpp>` and uses the SDK's `OVPC_CATEGORY` and `OVPC_REGION` macros, which take the
same arguments. It links `ovperf_collector::ovperf_collector` when enabled, or
`ovperf_collector::instrumentation_disabled` (which defines `OVPC_ENABLE_INSTRUMENTATION=0`) when compiled out.

## C

The direct C API below requires the collector. Ordinary library C operations need an optional bridge
before using these annotations; do not add a required collector link to a normal library distribution.

Include `<ovperf_collector/ovperf_regions.h>` and pair `OVPC_REGION_BEGIN(region, category, modes, name)` or
`OVPC_FUNCTION_BEGIN(region, category, modes)` with `OVPC_REGION_END(region)` on every exit path. C has no RAII.
Use `-DOVPC_ENABLE_INSTRUMENTATION=0` (or `/DOVPC_ENABLE_INSTRUMENTATION=0` with MSVC) before including the header to
remove these macros and their arguments. No region variable exists in that configuration; do not read its state
or use the end macro as a timing result. Guard explicit C category registration with
`#if OVPC_ENABLE_INSTRUMENTATION`, or keep it entirely inside a removed macro argument. The C++
`OVPC_CATEGORY` macro is not available in C. For an enabled pure-C consumer, link `ovperf_collector::core`;
for a disabled one, use the SDK include directory and the compile definition without linking the runtime.
Do not use the SDK's `instrumentation_disabled` target for pure C: it requires the `cxx_std_17` compile feature.

## Application-owned control

Set filters before launching workers when they need a consistent configuration boundary. For example, these
application-level calls disable every operation, then permit trace-only regions in one subtree:

```python
for modes, include in (
    (ovpc.InstrumentationMode.ALL, []),
    (ovpc.InstrumentationMode.NVTX, ["isaacsim.physics"]),
):
    status = ovpc.set_category_filter(modes, include=include)
    if status != ovpc.API_SUCCESS:
        raise RuntimeError(f"Cannot configure profiling categories: {status}")
```

Prefix matching includes the named category and dot-separated descendants; exclusions take precedence.
For operations that request `NVTX | RECORD`, select either output without reinstalling the annotation:

```python
# At startup, before importing decorated workload modules:
ovpc.configure(modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD)
ovpc.set_category_filter(ovpc.InstrumentationMode.RECORD, include=[])

# At a later measurement boundary, with collection active: RECORD only.
ovpc.set_category_filter(ovpc.InstrumentationMode.NVTX, include=[])
ovpc.set_category_filter(ovpc.InstrumentationMode.RECORD, include=["isaacsim.physics_engines"])
```

Check filter status as in the preceding example. `include=None` permits all categories; `include=[]` permits none.
Use phase boundaries for coordinated changes: separate filter calls are not an atomic policy update. Python
`configure` selects installed capabilities and cannot be changed after decoration. Runtime filters can select
only those installed capabilities; configuring both globally does not add RECORD to an NVTX-only annotation.

Filters and category handles survive shutdown and collection restart. Establish the desired policy each run;
do not assume shutdown resets it. A filter change affects subsequent begins, so always close an already active
region even when its category has since been disabled. Legacy `Scope` and `Range` do not honor category filters.

For tracing, the application initializes once with NVTX auto-detection or an explicit gate; collection is not
required. For duration series, it also starts collection and exports before final shutdown. Disable automatic
resource metrics at initialization when only regions are needed. Do not initialize, query resources, export,
synchronize a GPU, or change filters inside a decorated function.

`isaacsim.performance.benchmarking` already owns the lifecycle during a run and rejects another initialization
owner. Use its capture option when recording is needed; do not start a nested collector. Its `benchmark.measure()`
result regions and native ovperf regions are different outputs. Preserve the runner's existing result semantics.
Application teardown must wait for active instrumentation to finish.
