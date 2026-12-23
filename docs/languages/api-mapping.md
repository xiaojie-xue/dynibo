# API Mapping

Dynibo exposes one numerical model through four idiomatic interfaces. Operation
names remain recognizable; resource ownership, buffers, and errors follow each
language's conventions.

Rust uses crate and type namespaces, Python uses modules and classes, and C++
uses `namespace dynibo`. C has no namespace, so every stable ABI symbol carries
the `dynibo_` library prefix. The prefix is the C spelling of a namespace, not a
different numerical API.

| Concept | Rust | Python | C++ | C |
|---|---|---|---|---|
| Load fixed-base model | `Robot::from_urdf` | `Robot.from_urdf` | `dynibo::Robot(path)` | `dynibo_robot_from_urdf` |
| Load floating-base model | `FloatingRobot::from_urdf` | `FloatingRobot.from_urdf` | `dynibo::FloatingRobot(path)` | `dynibo_floating_robot_from_urdf` |
| Resolve fixed/floating link | `robot.link_id` | `robot.link_id` | `robot.link_id` | `dynibo_robot_link_id` / `dynibo_floating_robot_link_id` |
| Fixed forward kinematics | `Robot::forward_kinematics` | `Robot.forward_kinematics` | `Robot.forward_kinematics` | `dynibo_forward_kinematics` |
| Floating forward kinematics | `FloatingRobot::forward_kinematics(base, …)` | `FloatingRobot.forward_kinematics(base, …)` | `FloatingRobot.forward_kinematics(base, …)` | `dynibo_floating_forward_kinematics` |
| Fixed/floating Jacobian | `Robot` / `FloatingRobot` methods | `Robot` / `FloatingRobot` methods | `Robot` / `FloatingRobot` methods | `dynibo_jacobian` / `dynibo_floating_jacobian` |
| Fixed mass/dynamics | `Robot` methods | `Robot` methods | `Robot` methods | `dynibo_mass_matrix`, `dynibo_inverse_dynamics`, `dynibo_forward_dynamics` |
| Floating mass/dynamics | `FloatingRobot` methods with `base` | `FloatingRobot` methods with `base` | `FloatingRobot` methods with `base` | `dynibo_floating_mass_matrix`, `dynibo_floating_inverse_dynamics`, `dynibo_floating_forward_dynamics` |
| Fixed/floating workspace | Owned by typed robot | Owned by typed robot | Owned by typed robot | `DyniboWorkspace` / `DyniboFloatingWorkspace` |
| Configure gravity | `set_gravity` / `gravity_vector` | `set_gravity` / `gravity_vector` | `set_gravity` / `gravity_vector` | `dynibo_[floating_]workspace_set_gravity` / `dynibo_[floating_]workspace_gravity` |
| Parse URDF text | `RobotModel::from_urdf_str`, `Robot::from_urdf_str`, `FloatingRobot::from_urdf_str` | `from_urdf_str` | `from_urdf_str` | `dynibo_[floating_]robot_from_urdf_str` |
| Inspect all joints including fixed | `model_joint_count`, `joint_id`, `joint_id_at`, `joint_info` | `model_joint_count`, `joint_id`, `joint_id_at`, `joint_info` | `model_joint_count`, `joint_id`, `joint_id_at`, `joint_info` | `dynibo_[floating_]robot_model_joint_count`, `dynibo_[floating_]robot_joint_id`, `dynibo_[floating_]joint_info` |
| Edit and apply parameters | `parameters`, `update_parameters`, `try_update_parameters_in_place` | `parameters`, `update_parameters`, `try_update_parameters_in_place` | `parameters`, `update_parameters`, `try_update_parameters_in_place` | `dynibo_[floating_]parameters_create`, `dynibo_[floating_]workspace_update_parameters`, `dynibo_[floating_]workspace_try_update_parameters_in_place` |
| Copy a candidate | `clone`, `copy_from` | `copy`, `copy_from` | `clone`, `copy_from` | `dynibo_parameters_clone`, `dynibo_parameters_copy_from` |
| Export model or candidate inertias | `inertial_parameter_count`, `inertial_parameters` | `inertial_parameter_count`, `inertial_parameters` | `inertial_parameter_count`, `inertial_parameters`, `inertial_parameters_into` | `dynibo_[floating_]robot_inertial_parameter_count`, `dynibo_parameters_inertial_parameter_count`, `dynibo_[floating_]workspace_inertial_parameters`, `dynibo_parameters_inertial_parameters` |
| Inverse dynamics regressor | `inverse_dynamics_regressor` on robots and state snapshots | `inverse_dynamics_regressor` | `inverse_dynamics_regressor`, `inverse_dynamics_regressor_into` | `dynibo_[floating_]inverse_dynamics_regressor` |
| State snapshot | `Robot::state` / `FloatingRobot::state` | — | — | — |
| Matrix output | Caller buffer | Flat NumPy array or reusable `out=` | Flat `std::vector` or reusable `*_into` | Caller buffer |
| Errors | `Result<T>` | Exceptions | `dynibo::Error` | `DyniboStatus` |

## Value types

| Meaning | Rust | Python | C++ | C |
|---|---|---|---|---|
| Pose | `Frame` | `Pose` | `DyniboPose` | `DyniboPose` |
| Spatial motion | `Twist` | `Twist` | `DyniboTwist` | `DyniboTwist` |
| External load | `IndexedLoad` | `Load` | `DyniboLoad` | `DyniboLoad` |
| IK options | `InverseKinematicsOptions` | `IkOptions` | `DyniboIkOptions` | `DyniboIkOptions` |
| Joint handle and metadata | `JointId`, `JointInfo` | `JointId`, `JointInfo` | `dynibo::JointId`, `dynibo::JointInfo` | `size_t`, `DyniboJointInfo` |
| Candidate parameters and link inertia | `ModelParameters`, `LinkInertial` | `ModelParameters`, `LinkInertial` | `dynibo::ModelParameters`, `DyniboLinkInertial` | `DyniboModelParameters`, `DyniboLinkInertial` |
| Link identifier | `LinkId` | `LinkId` (`int` subclass) | `dynibo::LinkId` | `size_t` |

The C++ wrapper deliberately reuses ABI-compatible C value structs while
adding RAII, methods, move semantics, and exceptions around object handles.

See the [User Guide](../user-guide/index.md) for shared semantics and the
individual language pages for integration details.
