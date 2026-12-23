# Isaac Sim skills

`skills/` owns the standalone 7.x workflow guides. Route by each skill's
frontmatter description and load only the workflows needed for the task.

<!-- BEGIN GENERATED: skill table -->

### Repo-native, public

- [`build-docs`](build-docs/SKILL.md)
- [`profile-isaac-sim`](profile-isaac-sim/SKILL.md)
- [`validation-diff-gifs`](validation-diff-gifs/SKILL.md)
- [`isaac-sim-assets`](isaac-sim-assets/SKILL.md)
- [`isaac-sim-migration`](isaac-sim-migration/SKILL.md)

### Foundations and operating loop

- [`isaac-sim-orchestrator`](isaac-sim-orchestrator/SKILL.md)
- [`isaac-sim-workflow`](isaac-sim-workflow/SKILL.md)
- [`meta-skills`](meta-skills/SKILL.md)
- [`skill-distillation`](skill-distillation/SKILL.md)
- [`isaac-sim-validator`](isaac-sim-validator/SKILL.md)
- [`isaac-sim-troubleshooting`](isaac-sim-troubleshooting/SKILL.md)

### Robot asset pipeline

- [`urdf-mjcf-to-usd-conversion`](urdf-mjcf-to-usd-conversion/SKILL.md)
- [`usd-articulation`](usd-articulation/SKILL.md)

### Physics

- [`physics-simulation`](physics-simulation/SKILL.md)

### Mobile robot navigation


### Manipulation

- [`manipulation-ik`](manipulation-ik/SKILL.md)
- [`motion-generation`](motion-generation/SKILL.md)

### Sensors and perception


### Synthetic data generation


### Action and event data generation


### Rendering


### USD pipeline

- [`spatial-reasoning`](spatial-reasoning/SKILL.md)
- [`usd-pipeline`](usd-pipeline/SKILL.md)
- [`usd-composition-architecture`](usd-composition-architecture/SKILL.md)

### ROS 2

- [`isaac-sim-ros-workspaces`](isaac-sim-ros-workspaces/SKILL.md)

<!-- END GENERATED: skill table -->

## Composition

Use `isaac-sim-workflow` to resolve a missing delivery contract, then
`isaac-sim-orchestrator` to implement it. Convert robot descriptions with
`urdf-mjcf-to-usd-conversion`, validate their hierarchy with `usd-articulation`,
and step them with `physics-simulation`. Use `motion-generation` for controller
workflows, `profile-isaac-sim` when instrumenting generated Python/C++ library operations or measuring performance,
and `isaac-sim-validator` for delivery.

Use `build-docs` to write, simplify, review, build, or preview Isaac Sim documentation.
This includes consistency and readability reviews of guides, READMEs, and diagrams.
