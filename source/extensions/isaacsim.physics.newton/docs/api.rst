Python API
==========

.. Summary

The following table summarizes the available classes and functions.

.. currentmodule:: isaacsim.physics.newton

.. autosummary::
    :nosignatures:

    acquire_interaction
    acquire_physics_interface
    acquire_stage
    configure_newton
    get_newton_config
    get_active_physics_engine
    get_available_physics_engines

Configuration Classes
^^^^^^^^^^^^^^^^^^^^^

.. currentmodule:: isaacsim.physics.newton

.. autosummary::
    :nosignatures:

    NewtonConfig
    NewtonSolverOutputConfig
    CollisionConfig
    HydroelasticConfig
    XPBDSolverConfig
    MuJoCoSolverConfig
    KaminoSolverConfig

Tensor Interface
^^^^^^^^^^^^^^^^

The Newton tensor backend is provided by the separate
:ref:`isaacsim.physics.newton.tensors extension <ext_isaacsim_physics_newton_tensors>`.
Its generated Python API lists the simulation and view interfaces available when the extension is loaded.

.. API Details

Functions
^^^^^^^^^

.. autofunction:: isaacsim.physics.newton.acquire_interaction

.. autofunction:: isaacsim.physics.newton.acquire_physics_interface

.. autofunction:: isaacsim.physics.newton.acquire_stage

.. autofunction:: isaacsim.physics.newton.configure_newton

.. autofunction:: isaacsim.physics.newton.get_newton_config

.. autofunction:: isaacsim.physics.newton.get_active_physics_engine

.. autofunction:: isaacsim.physics.newton.get_available_physics_engines

Configuration Classes
^^^^^^^^^^^^^^^^^^^^^

.. autoclass:: isaacsim.physics.newton.NewtonConfig
    :members:
    :undoc-members:
    :show-inheritance:

.. autoclass:: isaacsim.physics.newton.NewtonSolverOutputConfig
    :members:
    :undoc-members:
    :show-inheritance:

.. autoclass:: isaacsim.physics.newton.CollisionConfig
    :members:
    :undoc-members:
    :show-inheritance:

.. autoclass:: isaacsim.physics.newton.HydroelasticConfig
    :members:
    :undoc-members:
    :show-inheritance:

.. autoclass:: isaacsim.physics.newton.XPBDSolverConfig
    :members:
    :undoc-members:
    :show-inheritance:

.. autoclass:: isaacsim.physics.newton.MuJoCoSolverConfig
    :members:
    :undoc-members:
    :show-inheritance:

.. autoclass:: isaacsim.physics.newton.KaminoSolverConfig
    :members:
    :undoc-members:
    :show-inheritance:

Pre-solver callbacks
^^^^^^^^^^^^^^^^^^^^

Use ``acquire_physics_interface().subscribe_pre_solver_events(callback)`` to launch Warp kernels
after external collision detection and before each solver substep. The callback receives
``(model, state, control, contacts, dt)``, where ``state`` is the current substep input
and ``dt`` is the substep duration. External collision detection runs once per physics
step, and substeps reuse its contact buffer. Existing ``physics_callbacks`` run after
the complete physics step.

For contact material edits, select a solver that consumes external per-contact properties
(for example, MuJoCo Warp with ``use_mujoco_contacts=False``). The contact buffer must have
``rigid_contact_stiffness`` and ``rigid_contact_damping`` arrays allocated; hydroelastic
contact pipelines allocate these arrays. Solvers using internal collision detection can
ignore the external contacts or pass ``None`` to the callback.

The following example updates materials in an initialized stage with these arrays:

.. code-block:: python

    import warp as wp
    from isaacsim.physics.newton import acquire_physics_interface

    @wp.kernel
    def set_materials(
        count: wp.array(dtype=wp.int32),
        stiffness: wp.array(dtype=wp.float32),
        damping: wp.array(dtype=wp.float32),
    ):
        i = wp.tid()
        if i < count[0]:
            stiffness[i] = 1000.0
            damping[i] = 20.0

    def update_contacts(model, state, control, contacts, dt):
        wp.launch(
            set_materials,
            dim=contacts.rigid_contact_max,
            inputs=[contacts.rigid_contact_count,
                    contacts.rigid_contact_stiffness,
                    contacts.rigid_contact_damping],
            device=model.device,
        )

    interface = acquire_physics_interface()
    subscription_id = interface.subscribe_pre_solver_events(update_contacts)
    # After simulation, remove the callback between physics steps.
    # interface.unsubscribe_pre_solver_events(subscription_id)

With CUDA graphs enabled, Python callbacks execute during uncaptured warm-up and graph
capture. Their captured Warp operations replay before every solver substep. Use device
buffers for values that change between replays, and avoid host reads or other operations
that cannot be captured. Registering or unregistering a callback invalidates the graph;
registration also repeats warm-up so new kernels compile before capture.

Callbacks run in ascending ``order``, with registration order for ties, and survive model
reinitialization. Use the supplied model and state instead of retaining state buffers across calls. Register and unregister
between physics steps. A callback exception aborts the step and propagates to its caller;
the step is not rolled back.

.. autoclass:: isaacsim.physics.newton.impl.interface.NewtonPhysicsInterface
    :members: subscribe_pre_solver_events, unsubscribe_pre_solver_events

Interaction Provider
^^^^^^^^^^^^^^^^^^^^

``acquire_interaction()`` returns the same provider registered with the physics
interaction callbacks. Viewport tools send rays and read feedback through this
provider rather than accessing ``NewtonStage``. Rays and feedback use stage units.

Picking resources are allocated on first use. That allocation invalidates the
physics CUDA graph so force application is captured inside every solver substep.
Cancellation retains those buffers for graph replay; model replacement discards
them along with the graph. Pause and stop cancel API-driven picks as well as UI picks.

.. autoclass:: isaacsim.physics.newton.NewtonInteraction
    :members: handle_raycast, get_pick_points, has_input, cancel
