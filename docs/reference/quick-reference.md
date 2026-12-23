# Conventions and API Quick Reference

Single-page reference for all shared numerical conventions, Pinocchio
differences, mathematical symbols, and public operations across Rust, Python,
C++, and C.

## Core conventions

| Topic | Rule |
|---|---|
| Units | SI: metres (m), radians (rad), seconds (s), kilograms (kg), newtons (N), newton-metres (N·m) |
| Joint count `J` | Number of non-fixed URDF joints (`revolute`, `continuous`, `prismatic`) |
| Joint order | Breadth-first topological order from the root link (children of the same parent preserve URDF joint declaration order); inspect with `joint_name(i)` in Rust |
| Generalized count `G` | Fixed base: `G == J`; floating base: `G == J + 6` |
| Joint inputs (`q`, `qd`, `qdd`) | Always length `J`; never prepend base pose or velocity |
| Floating generalized order | `[base_angular_xyz, base_linear_xyz, J joints]` for velocities/accelerations; `[base_torque_xyz, base_force_xyz, J joint forces]` for forces (world frame, at root origin) |
| Quaternion order | `(x, y, z, w)` unit quaternion in Python, C++, and C; `nalgebra::Isometry3<f64>` (`Frame`) in Rust |
| Twists (`Twist` / `DyniboTwist`) | Angular-first `[wx, wy, wz, vx, vy, vz]`; **classical** velocity and **classical** acceleration in the world frame (not Featherstone spatial acceleration, which differs by $\omega \times v$) |
| External loads (`Wrench` / `Load` / `DyniboLoad`) | Torque-first `[tx, ty, tz, fx, fy, fz]`, expressed in the **target link's local frame at its origin**, as a **resisting** wrench (`+` in `gravity` / `inverse_dynamics`, `-` in `forward_dynamics`; opposite sign to a physical force applied to the robot) |
| Matrix layout | Flat **column-major** storage uses `values[col * rows + row]`. Jacobians and derivatives have `6 * G` entries, mass matrices `G * G`, and regressors `G * P` with `P = 10 * link_count`. In NumPy use `arr.reshape((rows, cols), order="F")` |
| `forward_kinematics_all` layout | All `link_count` world poses in link-ID order (index `0` is root). Python returns flat `7 * link_count` (`reshape((link_count, 7))`, rows `[x, y, z, qx, qy, qz, qw]`) |
| Default gravity | `[0.0, 0.0, -9.80665]` m/s² in the world frame; configurable per robot/workspace via `set_gravity` |
| `forward_dynamics` base state | Uses `BaseState.frame` and `BaseState.velocity`; **ignores** `BaseState.acceleration`. Set the first 6 generalized forces to zero for an unactuated floating base |
| Default IK options (fixed-base only) | `max_iterations = 100`, `translation_tolerance = 1e-6` m, `rotation_tolerance = 1e-6` rad, `damping = 1e-3`, `max_step_norm = 0.5` |
| Concurrency | One calculation at a time per `Robot`/`FloatingRobot`/C workspace. Use `fork()` (Rust/Python), separate instances (C++), or separate workspaces (C) for parallel execution |

## Differences from Pinocchio

If you are migrating code from Pinocchio, note these convention differences:

| Convention | dynibo | Pinocchio (default) |
|---|---|---|
| Spatial / Jacobian row order | **Angular first**: `[angular_xyz, linear_xyz]` | **Linear first**: `[linear_xyz, angular_xyz]` |
| Reference frame of `jacobian` & kinematics | World-aligned at target origin (equivalent to `LOCAL_WORLD_ALIGNED`), **classical** acceleration | Selectable (`LOCAL`, `WORLD`, `LOCAL_WORLD_ALIGNED`); spatial vs classical acceleration |
| Floating-base representation | Explicit `BaseState` argument; `q` has length `J`; generalized base coords are world-frame `[ang, lin]` | Free-flyer joint inside `q` (`7 + J`, `[xyz, xyzw]`) and `v` (`6 + J`, local-frame `[lin, ang]`) |
| External wrench sign | **Resisting** wrench in link-local frame (`+` in RNEA, `-` in ABA) | Applied external force `fext` (`-` in RNEA, `+` in ABA) |
| Branched-tree joint order | **Breadth-first** from root | **Depth-first** from root |
| Standard inertial parameters per body | `[m, hx, hy, hz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz]` | `[m, hx, hy, hz, Ixx, Ixy, Iyy, Ixz, Iyz, Izz]` |
| Calculation storage | Owned per `Robot` / `FloatingRobot` (`state()` snapshot in Rust; explicit workspace in C) | Separate `Model` and `Data` objects |

Before comparing libraries, align frames, the root and the treatment of fixed
joints. Swap zero-based entries 6 and 7 in each ten-element block and the
corresponding regressor columns.

## Identification

- `model_joint_count` includes fixed connections. Use `joint_info` to look up
  the corresponding `dof_index`. Python exposes counts as properties.
- Edit a candidate independently. To branch from pending edits, use `clone()`
  in Rust/C++, `copy()` in Python or `dynibo_parameters_clone` in C.
  Use `copy_from` to restore a candidate without allocating new parameter arrays.
- In C and C++, the workspace starts with a shared model. Apply the first candidate
  with `update_parameters` before calling `try_update_parameters_in_place`. In Rust and Python, only shared models need
  detachment, for example after `fork()`.
- For unloaded inverse dynamics, `tau = Y * pi`. The column-major regressor
  `Y` has shape `G × P`. Export `pi` in link order including the root. Reuse `Y`
  when only inertias change. Recompute it after geometry, gravity or motion changes.

## Mathematical symbol mapping

| Symbol | Meaning | Corresponding API / layout |
|---|---|---|
| $q, \dot q, \ddot q \in \mathbb{R}^J$ | Active joint positions, velocities, accelerations | `q`, `qd`, `qdd` (length `J`, BFS topological order) |
| $\nu, \dot\nu \in \mathbb{R}^G$ | Generalized velocity and classical acceleration | Fixed: $\dot q, \ddot q$; Floating: `[base_ang, base_lin, qd/qdd]` |
| ${}^W T_{\text{target}}(q)$ | Target-link pose in world frame | `forward_kinematics` (`Frame` / `Pose` / `DyniboPose`) |
| ${}^W V_{\text{target}} = J(q)\nu$ | World-frame classical velocity twist at target origin | `forward_velocity_kinematics` (at `tool = identity`) |
| ${}^W A_{\text{target}} = J(q)\dot\nu + \dot J(q,\nu)\nu$ | World-frame classical acceleration twist at target origin | `forward_acceleration_kinematics` |
| $J(q), \dot J(q,\nu) \in \mathbb{R}^{6 \times G}$ | World-frame target-origin geometric Jacobian and time derivative | `jacobian`, `jacobian_derivative` (flat column-major `6 * G`) |
| $M(q) \in \mathbb{R}^{G \times G}$ | Symmetric generalized inertia matrix | `mass_matrix` (flat column-major `G * G`) |
| $C(q,\nu)\nu \in \mathbb{R}^G$ | Coriolis and centrifugal generalized forces | `velocity_product_forces` (length `G`) |
| $g(q) \in \mathbb{R}^G$ | Gravity generalized forces (optionally plus $\tau_{\mathrm{load}}$) | `gravity` (length `G`) |
| $\tau = M\dot\nu + C\nu + g + \tau_{\mathrm{load}}$ | RNEA required generalized effort | `inverse_dynamics` (length `G`) |
| $\dot\nu = M^{-1}(\tau - C\nu - g - \tau_{\mathrm{load}})$ | ABA generalized acceleration | `forward_dynamics` (length `G`) |

## Complete four-language API table

For floating-base kinematics and dynamics, pass `base` before the joint vectors (`&BaseState` in Rust, `BaseState` in Python/C++, `const DyniboBaseState *` in C) and use `FloatingRobot` / `dynibo_floating_*`.

| Operation | Output size | Rust (`Robot` / `FloatingRobot`) | Python (`Robot` / `FloatingRobot`) | C++ (`dynibo::Robot` / `FloatingRobot`) | C (`dynibo.h`) |
|---|---|---|---|---|---|
| Load fixed / floating | Handle | `Robot::from_urdf` / `FloatingRobot::from_urdf` | `Robot.from_urdf` / `FloatingRobot.from_urdf` | `Robot(path)` / `FloatingRobot(path)` | `dynibo_[floating_]robot_from_urdf` |
| Parse URDF text | Handle | `from_urdf_str` | `from_urdf_str` | `from_urdf_str` | `dynibo_[floating_]robot_from_urdf_str` |
| Immutable shared model | Handle | `RobotModel::from_urdf`, `robot.model()` | — | — | `Dynibo[Floating]Robot` |
| Independent parallel copy | Handle | `fork()` | `fork()` | Separate instance | `dynibo_[floating_]workspace_create` |
| Counts & name | Scalar | `name`, `joint_count`, `generalized_count`, `link_count` | `.name`, `.joint_count`, `.generalized_count`, `.link_count` | `name()`, `joint_count()`, `generalized_count()`, `link_count()` | `dynibo_[floating_]robot_{name,joint_count,generalized_count,link_count}` |
| Link lookup | `LinkId` / `size_t` | `link_id`, `link_id_at`, `root_link_id` | `link_id`, `link_id_at` | `link_id`, `link_id_at` | `dynibo_[floating_]robot_link_id` |
| Joint & link metadata | Scalar / Vec / Mat | `joint_{name,type,lower_limit,upper_limit,velocity_limit}`, `link_{name,mass,center_of_mass,inertia}` | — | — | — |
| Inspect all joints | `JointInfo` | `model_joint_count`, `joint_id`, `joint_id_at`, `joint_info` | `model_joint_count`, `joint_id`, `joint_id_at`, `joint_info` | `model_joint_count`, `joint_id`, `joint_id_at`, `joint_info` | `dynibo_[floating_]robot_{model_joint_count,joint_id}`, `dynibo_[floating_]joint_info` |
| Create candidate | `ModelParameters` | `parameters()` | `parameters()` | `parameters()` | `dynibo_[floating_]parameters_create`, `dynibo_parameters_destroy` |
| Copy candidate | `ModelParameters` | `clone()`, `copy_from` | `copy()`, `copy_from` | `clone()`, `copy_from` | `dynibo_parameters_clone`, `dynibo_parameters_copy_from` |
| Read candidate | Pose, axis, inertia | `joint_origin`, `joint_axis`, `link_inertial` | `joint_origin`, `joint_axis`, `link_inertial` | `joint_origin`, `joint_axis`, `link_inertial` | `dynibo_parameters_{joint_origin,joint_axis,link_inertial}` |
| Edit geometry and inertia | — | `set_joint_origin`, `set_joint_axis`, `set_link_inertial` | `set_joint_origin`, `set_joint_axis`, `set_link_inertial` | `set_joint_origin`, `set_joint_axis`, `set_link_inertial` | `dynibo_parameters_set_{joint_origin,joint_axis,link_inertial}` |
| Apply parameters | — | `update_parameters`, `try_update_parameters_in_place` | `update_parameters`, `try_update_parameters_in_place` | `update_parameters`, `try_update_parameters_in_place` | `dynibo_[floating_]workspace_{update_parameters,try_update_parameters_in_place}` |
| Parameter count | `P` | `inertial_parameter_count()` | `.inertial_parameter_count` | `inertial_parameter_count()` | `dynibo_[floating_]robot_inertial_parameter_count`, `dynibo_parameters_inertial_parameter_count` |
| Export inertias | `P` | `inertial_parameters` | `inertial_parameters(out=)` | `inertial_parameters[_into]` | `dynibo_[floating_]workspace_inertial_parameters`, `dynibo_parameters_inertial_parameters` |
| Inverse dynamics regressor | `G * P` | `inverse_dynamics_regressor` | `inverse_dynamics_regressor(..., out=)` | `inverse_dynamics_regressor[_into]` | `dynibo_[floating_]inverse_dynamics_regressor` |
| Fixed base frame | — | `set_base_frame`, `base_frame` | `set_base_frame` | `set_base_frame` | `dynibo_workspace_set_base_frame` |
| Gravity vector | 3 | `set_gravity`, `gravity_vector` | `set_gravity`, `.gravity_vector` | `set_gravity`, `gravity_vector` | `dynibo_[floating_]workspace_{set_gravity,gravity}` |
| Single-link FK | 1 pose | `forward_kinematics` | `forward_kinematics` | `forward_kinematics` | `dynibo_[floating_]forward_kinematics` |
| All-link FK | `link_count` poses (`7*L` in Py) | `forward_kinematics_all` | `forward_kinematics_all(..., out=)` | `forward_kinematics_all[_into]` | `dynibo_[floating_]forward_kinematics_all` |
| Velocity kinematics | 1 twist | `forward_velocity_kinematics` | `forward_velocity_kinematics` | `forward_velocity_kinematics` | `dynibo_[floating_]forward_velocity_kinematics` |
| Acceleration kinematics | 1 twist | `forward_acceleration_kinematics` | `forward_acceleration_kinematics` | `forward_acceleration_kinematics` | `dynibo_[floating_]forward_acceleration_kinematics` |
| Jacobian | `6 * G` | `jacobian` | `jacobian(..., out=)` | `jacobian[_into]` | `dynibo_[floating_]jacobian` |
| Jacobian derivative | `6 * G` | `jacobian_derivative` | `jacobian_derivative(..., out=)` | `jacobian_derivative[_into]` | `dynibo_[floating_]jacobian_derivative` |
| Inverse kinematics (fixed only) | `J` | `inverse_kinematics` | `inverse_kinematics(..., out=)` | `inverse_kinematics[_into]` | `dynibo_inverse_kinematics` |
| Mass matrix (CRBA) | `G * G` | `mass_matrix` | `mass_matrix(..., out=)` | `mass_matrix[_into]` | `dynibo_[floating_]mass_matrix` |
| Velocity-product forces | `G` | `velocity_product_forces` | `velocity_product_forces(..., out=)` | `velocity_product_forces[_into]` | `dynibo_[floating_]velocity_product_forces` |
| Gravity (+ loads) | `G` | `gravity` | `gravity(..., loads=, out=)` | `gravity[_into]` | `dynibo_[floating_]gravity` |
| Inverse dynamics (RNEA) | `G` | `inverse_dynamics` | `inverse_dynamics(..., loads=, out=)` | `inverse_dynamics[_into]` | `dynibo_[floating_]inverse_dynamics` |
| Forward dynamics (ABA) | `G` | `forward_dynamics` | `forward_dynamics(..., loads=, out=)` | `forward_dynamics[_into]` | `dynibo_[floating_]forward_dynamics` |
| Reusable load buffer | Buffer | `load_buffer()` -> `LoadBuffer` | `load_buffer()` -> `LoadBuffer` | `make_load(...)` -> `DyniboLoad` | `DyniboLoad[]` array |
| State snapshot reuse | Borrowed view | `state(&q, &qd)` / `state(&base, &q, &qd)` | — | — | — |
