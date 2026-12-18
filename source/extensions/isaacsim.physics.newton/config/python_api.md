# Public API for module isaacsim.physics.newton:

## Classes

- class NewtonConfig
  - num_substeps: int
  - debug_mode: bool
  - use_cuda_graph: bool
  - time_step_app: bool
  - update_fabric: bool
  - disable_physx_fabric_tracker: bool
  - collapse_fixed_joints: bool
  - fix_missing_xform_ops: bool
  - contact_ke: float
  - contact_kd: float
  - contact_kf: float
  - contact_mu: float
  - contact_ka: float
  - restitution: float
  - contact_margin: float
  - soft_contact_margin: float
  - joint_limit_ke: float
  - joint_limit_kd: float
  - armature: float
  - pd_scale: float
  - solver_cfg: NewtonSolverConfig
  - solver_outputs: NewtonSolverOutputConfig
  - collision_cfg: CollisionConfig

- class NewtonSolverOutputConfig
  - body_acceleration: bool
  - contact_forces: bool
  - link_incoming_joint_force: bool

- class CollisionConfig
  - broad_phase: Literal[nxn, sap, explicit]
  - rigid_contact_max: int | None
  - hydroelastic: HydroelasticConfig

- class HydroelasticConfig
  - enabled: bool
  - reduce_contacts: bool
  - buffer_fraction: float
  - buffer_mult_broad: int
  - buffer_mult_iso: int
  - buffer_mult_contact: int
  - normal_matching: bool
  - anchor_contact: bool
  - output_contact_surface: bool
  - mc_edge_clamp_min: float

- class NewtonStage
  - def __init__(self, cfg: NewtonConfig | None = None, device: str | None = None)
  - def init(self)
  - [property] def contacts(self) -> newton.Contacts | None
  - [property] def collision_pipeline(self) -> newton.CollisionPipeline | None
  - def on_timeline_event(self, e: omni.timeline.TimelineEventType)
  - def on_update(self, event: carb.events.IEvent, dt: float)
  - def step_sim(self, dt: float)
  - def update_fabric(self)
  - def on_detach(self)
  - def on_attach(self, stage_id: int, meters_per_unit: float)
  - def on_resume(self, currentTime: float)
  - def on_change(self, path: str)
  - def update_fabric_attrs(self)
  - def initialize_newton(self, device: str | None)
  - def ensure_joint_force_output(self) -> bool
  - def simulate(self, num_substeps: int | None = None, dt: float | None = None)

- class NewtonInteraction
  - def __init__(self, stage: NewtonStage)
  - [property] def has_input(self) -> bool
  - def cancel(self)
  - def reset(self)
  - def handle_raycast(self, origin: carb.Float3 | None, direction: carb.Float3 | None, has_input: bool) -> bool
  - def apply_forces(self, state: newton.State)
  - def get_pick_points(self) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None

- class XPBDSolverConfig(NewtonSolverConfig)
  - solver_type: Literal[xpbd]
  - iterations: int

- class MuJoCoSolverConfig(NewtonSolverConfig)
  - solver_type: Literal[mujoco]
  - njmax: int
  - nconmax: int | None
  - cone: Literal['pyramidal', 'elliptic'] | None
  - use_mujoco_cpu: bool
  - disable_contacts: bool
  - update_data_interval: int
  - save_to_mjcf: str | None
  - use_mujoco_contacts: bool
  - include_sites: bool

- class KaminoSolverConfig(NewtonSolverConfig)
  - solver_type: Literal[kamino]
  - config: SolverKamino.Config | None

- class MPMSolverConfig(NewtonSolverConfig)
  - solver_type: Literal[mpm]
  - config: SolverImplicitMPM.Config | None
  - project_particles: bool

## Functions

- def acquire_interaction() -> NewtonInteraction | None
- def acquire_physics_interface() -> NewtonPhysicsInterface | None
- def acquire_stage() -> NewtonStage | None
- def configure_newton(cfg: NewtonConfig)
- def get_newton_config() -> NewtonConfig | None
- def get_active_physics_engine() -> str
- def get_available_physics_engines(verbose: bool = False) -> list[tuple[str, bool]]
- def get_newton_solver_to_physics_scene_object() -> dict
- def switch_newton_solver(newton_solver: str, prim: Usd.Prim, dynamics_solver: str | None = None) -> bool
- def get_newton_solver(prim: Usd.Prim) -> str
- def get_newton_solver_from_api_schema(api: str) -> str | None
- def create_mpm_domain(path: str) -> Usd.Prim

## Variables

- newton_solver_to_api_schema: Dict
