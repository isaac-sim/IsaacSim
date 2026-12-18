# Public API for module isaacsim.robot_motion.controllers:

## Classes

- class AckermannController(BaseController)
  - def __init__(self)
  - [property] def robot_spec(self) -> RobotSpec
  - def reset(self, **kwargs: object) -> bool
  - def forward(self, **kwargs: object) -> RobotState | None

- class DifferentialDriveController(BaseController)
  - def __init__(self)
  - [property] def robot_spec(self) -> RobotSpec
  - def reset(self, **kwargs: object) -> bool
  - def forward(self, **kwargs: object) -> RobotState | None

- class DifferentialIKController(BaseController)
  - def __init__(self)
  - class def from_usd_stage(cls) -> DifferentialIKController
  - class def from_usd_file(cls) -> DifferentialIKController
  - [property] def robot_spec(self) -> RobotSpec
  - def set_joint_limits(self)
  - def reset(self, **kwargs: object) -> bool
  - def forward(self, **kwargs: object) -> RobotState | None

- class HolonomicController(BaseController)
  - def __init__(self)
  - [property] def robot_spec(self) -> RobotSpec
  - def reset(self, **kwargs: object) -> bool
  - def forward(self, **kwargs: object) -> RobotState | None

- class JointImpedanceController(BaseController)
  - def __init__(self)
  - class def from_usd_stage(cls) -> JointImpedanceController
  - class def from_usd_file(cls) -> JointImpedanceController
  - [property] def robot_spec(self) -> RobotSpec
  - def reset(self, **kwargs: object) -> bool
  - def forward(self, **kwargs: object) -> RobotState | None

- class OperationalSpaceController(BaseController)
  - def __init__(self)
  - class def from_usd_stage(cls) -> OperationalSpaceController
  - class def from_usd_file(cls) -> OperationalSpaceController
  - [property] def robot_spec(self) -> RobotSpec
  - def reset(self, **kwargs: object) -> bool
  - def forward(self, **kwargs: object) -> RobotState | None
