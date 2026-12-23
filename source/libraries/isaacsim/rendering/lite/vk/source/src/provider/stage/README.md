# Stage integration

`../stage_backend.cpp` contains attached-stage stepping and result accessors.
`context.h` defines the private stage owner, `be_ctx`; the other headers declare
its synchronization and product operations.

| Module | Responsibility |
| --- | --- |
| `attributes.cpp` | Typed OVStage I/O and operation completion |
| `transforms.cpp` | Transform authority and hierarchy interpretation |
| `census.cpp` | Snapshot/discovery comparison and bookkeeping |
| `mirror.cpp` | Source admission, typed mirror writes and selection state |
| `direct_scene.cpp` | Retained transform/visibility preparation and validation |
| `product_settings.cpp` | Authored camera, product and render-variable interpretation |
| `sensor_schedule.cpp` | Sensor timing and exposure scheduling |
| `product_render.cpp` | Product rendering and frame publication |
| `owned_stage.cpp` | Renderer-owned stage operations, attachment and immediate output |
| `runtime_abi.cpp` | Refusing OVStage instances from runtimes without the released 0.4 ABI |
| `snapshots.cpp`, `selection.cpp`, `usd.cpp` | Query ownership, selection and USD population |

Source reads belong in `../source/`. GPU submission belongs behind
`../scene/renderer_updates.h` and the renderer adapter. Keep query/read handles
with their owning stage and invalidate bindings when identity or membership
changes. Preserve complete deletion and ancestor-induced transform handling.
Admit and prepare changes before mutating committed scene/sensor history.

`scene_sync.h` retains generic algorithms whose callable types require visible
definitions. Other implementations compile normally; no implementation files
are textually included.
