# Rust Guide

The Rust crate is dynibo's native interface. It exposes strongly typed link IDs,
instance-local workspaces, caller-owned output buffers, and detailed `Error` variants.

```bash
cargo add dynibo
```

## Typical setup

```rust
use dynibo::Robot;

fn main() -> dynibo::Result<()> {
    let mut robot = Robot::from_urdf("robot.urdf")?;
    let target = robot.link_id("tool")?;
    let q = vec![0.0; robot.joint_count()];

    let pose = robot.forward_kinematics(&q, target)?;
    println!("{}", pose.translation.vector.transpose());
    Ok(())
}
```

## Allocation, snapshots, and concurrency

Create output buffers once when repeatedly calculating matrices or generalized
forces. When querying multiple kinematics and dynamics quantities at the same
`(q, qd)` state in a control loop, use `robot.state(&q, &qd)` (or
`floating_robot.state(&base, &q, &qd)`) to compute joint transforms, poses, and
link velocities once and reuse them across `forward_kinematics`, `jacobian`,
`mass_matrix`, `inverse_dynamics`, and `forward_dynamics` without allocating.

Use `Robot::fork()` to create independent instances for concurrent threads.
`set_gravity(...)` configures per-instance gravitational acceleration (default
`[0.0, 0.0, -9.80665]` m/s²) and is inherited by `fork()`. A `LinkId` is
model-scoped and cannot be mixed with an independently loaded model.

## Model parameters and identification

Rust users can load URDF text with `RobotModel::from_urdf_str` and edit a copy of
the numeric parameters. `model_joint_count()` and `joint_id_at(i)` include fixed
connections. Use `joint_info(id)?.dof_index` to find the corresponding entry in
`q`. A fixed joint has no entry. Changing its origin still moves its entire subtree.

Use `Robot::from_urdf_str` or `FloatingRobot::from_urdf_str` to build a calculation
instance directly from a string.

The following example uses the fixed flange mount in the bundled Franka model.

```rust
use dynibo::RobotModel;

fn evaluate(xml: &str, q: &[f64], qd: &[f64], qdd: &[f64]) -> dynibo::Result<()> {
    let model = RobotModel::from_urdf_str(xml)?;
    let mount = model.joint_id("fer_joint8")?;
    let nominal = model.parameters();
    let mut trial = nominal.clone();
    let mut robot = model.robot();
    robot.update_parameters(&nominal)?;

    let mut pi = vec![0.0; robot.inertial_parameter_count()];
    let mut y = vec![0.0; robot.generalized_count() * pi.len()];
    nominal.inertial_parameters(&mut pi)?;
    for dx in [0.0, 0.001] {
        trial.copy_from(&nominal)?;
        let mut origin = trial.joint_origin(mount)?;
        origin.translation.vector.x += dx;
        trial.set_joint_origin(mount, origin)?;
        robot.try_update_parameters_in_place(&trial)?;
        robot.inverse_dynamics_regressor(q, qd, qdd, &mut y)?;
    }
    Ok(())
}
```

`parameters()` and cloning a parameter set allocate. Reuse `copy_from` for
absolute trials. `update_parameters` detaches a shared model on write, preserving
other instances, IDs, load buffers and workspace sizes. Do this once per worker
outside the loop. Keeping a new `robot.model()` snapshot or fork alive shares the
model again. In that case `try_update_parameters_in_place` returns `Error::SharedModel`
without changing the instance. Independently loaded models reject each other's
handles and parameters, even when their XML is identical.

For fixed geometry and motion, the unloaded inverse dynamics result is `Y * pi`.
The column-major matrix Y has `generalized_count()` rows and `10 * link_count()`
columns. Each link in `link_id_at` order contributes
`[m, hx, hy, hz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz]`. The first moment h equals mass
times center of mass. I is about the link origin. When editing a link, supply
`LinkInertial::inertia_at_com` about the **center of mass** in link axes.
A change in inertias alone requires a new pi but allows reuse of Y.

To compare candidate inertias, allocate `trial.inertial_parameter_count()`
elements once, then call `trial.inertial_parameters(&mut pi)?` and evaluate
`Y * pi` without changing the robot. If a joint origin or axis changes,
apply the candidate and recompute Y first.

Fixed roots have ten zero columns. For floating robots, pass `&base` before
`q`. The first six rows give world torque and force at the root origin.
Both state snapshots expose `state.inverse_dynamics_regressor(qdd, &mut y)`.
External loads and friction are excluded. Run `cargo run --example identification`
from the repository to check the product against inverse dynamics.

## Types and errors

`Frame` is nalgebra's three-dimensional isometry (re-exported via
`dynibo::nalgebra`). `Twist` and `Wrench` expose named angular/linear and
torque/force components with arithmetic operators. Fallible calls return
`dynibo::Result<T>`; `Error::category()` provides a stable coarse category while
the error variant preserves detail.

[Open the Rust API reference](https://docs.rs/dynibo){ .md-button }
