# Equivalent inertia from the Gain Tuner API

Use `GainTuner.compute_joints_accumulated_inertia()` followed by
`get_joint_accumulated_inertia(entry.joint)`. These public methods reuse the
extension's link-subtree traversal and physics tensors; no skill-owned math or
wrapper is needed.

The caller owns simulation lifecycle: bind only after the articulation tensors
are valid, keep the timeline in the intended state, and do not move the robot
unexpectedly just to obtain inertia. Computation requires valid robot topology
and link mass/COM/inertia data. A returned zero means the value is unavailable
or unusable for force-drive sizing; stop and diagnose it.

For a revolute joint, the tuner translates each subtree's link inertia to the
joint origin with the parallel-axis theorem, projects onto the rotation axis,
and combines the moving sides. For a prismatic joint the effective quantity is
subtree mass. One fixed side contributes only the moving side; two moving sides
combine as `I1*I2/(I1+I2)`. D6 joints require an axis-specific treatment; do not
assume one scalar per joint describes every axis.

Some asset pipelines author `physics:JointEquivalentInertia`. It is not the
Gain Tuner's source of truth and may be stale for a changed pose or payload.
If supplied independently, validate its provenance, units, finiteness and
positivity instead of silently falling back to an arbitrary value.

Equivalent inertia is pose dependent. Sample representative configurations and
payloads, then test the chosen bandwidth and damping over the actual trajectory.
Increasing damping does not guarantee stability under discretization, torque
saturation, contacts or controller delay. Acceleration-drive sizing uses an
effective inertia of 1 by definition, not as a fallback for failed computation.
