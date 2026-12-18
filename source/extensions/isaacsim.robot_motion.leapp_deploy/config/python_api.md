# Public API for module isaacsim.robot_motion.leapp_deploy:

## Classes

- class LeappController(BaseController)
  - def __init__(self, export_path: str | Path)
  - [property] def robot_spec(self) -> RobotSpec
  - def forward(self, **kwargs: object) -> RobotState | None
  - def reset(self, **kwargs: object) -> bool

## Functions

- def create_minimal_robot_spec(export_path: str | Path) -> RobotSpec
