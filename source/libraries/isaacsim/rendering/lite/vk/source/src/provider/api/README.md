# OVRTX API implementation

`../api.cpp` contains lifecycle, configuration, stage attachment and operation
status entry points. This directory separates attribute reads/writes, bindings,
queries, USD ingestion, selection, frame/result ownership, and extensions.

`state.h` defines private opaque-handle storage; it contains no GPU resources.
`error.cpp` owns thread-local errors and wait reports. `types.h` shares tiny value
conversions. `support.h/.cpp` provide common validation, configuration and
process-state helpers. `dispatch.h` declares the private metadata-fetch entry.

`frames.cpp` owns stepping, result finalization, waits and maps. `extensions.cpp`
owns runtime controls and platform output leases. Result metadata and image
readiness have distinct boundaries. A retained result keeps its image and exact
convergence state across later submissions and renderer destruction where the
output API guarantees that lifetime.

The installed OVRTX headers and export map remain authoritative for ABI 0.6.
Keep version guards with their functions. All public entry points must contain
C++ exceptions; preserve enum-representation validation for C callers. Do not
add another per-file error store or let API modules depend on backend state.
