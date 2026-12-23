# Scene collection and renderer adaptation

`../scene_reader.cpp` owns construction/refresh entry points. The adjacent
`../scene/collection/` modules interpret public stage attributes, materials,
textures, geometry, Gaussian fields and lights. `collection/state.cpp` owns its
serialized scratch; `collection/context.h` declares that scratch and its helper
interfaces. The adapter's single `sceneMutex` still protects this inherited
collection model. It is not safe to parallelize builds by merely bypassing it.

`../renderer_adapter.cpp` provides rendering and runtime controls.
`renderer_state.h` defines its private `ovgl_renderer` owner. This directory
separates scene building, material publication, lighting and destruction.
`material_worker.h/.cpp` own cancellable CPU material preparation; workers
publish immutable completions and the rendering thread applies GPU updates.
`support.cpp` owns the shared error store and collection lock.

Both Fast Diffuse and General Raster use the same material system. Collection
determines source semantics; material preparation evaluates required properties;
the adapter publishes records/textures; the backend creates GPU resources.
Retain snapshots until all consumers release them. Cancel/join material work
before releasing its SDK session, and preserve generation checks when a scene
is replaced while work is pending.
