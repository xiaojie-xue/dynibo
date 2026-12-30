# Robot Model and URDF

Dynibo loads a complete tree-structured robot model from a URDF file at runtime.
The root link may be fixed to the world or treated as a six-degree-of-freedom
floating base.

## Supported topology

Models may contain revolute, continuous, prismatic, and fixed joints. Branching
is supported: a robot may have multiple leaf links and calculations may target
any link. Fixed joints do not occupy an entry in joint-state vectors, but their
transforms, masses, and inertias still affect descendants and dynamics.

Dynibo rejects topology it cannot represent, including disconnected structures,
cycles, and invalid parent-child relationships. URDF parse and model validation
fail while loading, before a workspace is created.

Joint origins and moving-joint axes must be finite. Revolute and prismatic
position limits must be finite and ordered; continuous joints have unbounded
position limits. Moving-joint velocity limits must be finite and non-negative.
Mimic constraints are currently rejected with a model error rather than loaded
as independent degrees of freedom.

## Closed mechanisms

Cut one connection per loop to form the URDF tree. Add a Dynibo `<constraint>` extension
directly under `<robot>` for each cut. This example uses one closure from the parallel
ankle fixture. Each optional xyz is in metres in its own link frame and defaults to zero.

```xml
<constraint name="loop_a" type="spherical">
  <frame_a link="roda" xyz="0 0 -0.2"/>
  <frame_b link="foot" xyz="0.04 0.035 0"/>
</constraint>
```

Spherical constraints require coincident points. For a fixed length, use
`type="distance"` and include a positive `<distance value="0.2"/>` child.
Both base modes support closures. Original tree methods operate on all tree coordinates
without enforcing closure. In Rust or Python, call `reduced_model` to solve the loops.
C and C++ currently expose only tree calculations.

```python
from dynibo import Robot

tree = Robot.from_urdf("examples/data/parallel_ankle.urdf")
motors = tree.reduced_model(["j_cranka", "j_crankb"])
q = [0.1, -0.05]
full = motors.expand_position(q)
residual = tree.constraint_residual(full)
torques, reactions = motors.inverse_dynamics_with_reactions(q, [0.1, 0.2], [0.0, 0.3])
```

Supply `joint_count - constraint_dimension` independent joint names in the desired
order. Newton iteration starts at zero and reuses the last successful full position.
Use `set_seed` with a nearby full tree position for multiple assembly branches or
singular zero configurations. The solver requires a nonsingular dependent Jacobian
and checks joint position limits.

Inverse dynamics returns generalized forces conjugate to the independent coordinates.
Reaction recovery assumes zero applied effort on dependent joints. Each spherical
multiplier triple is the force at A in root axes. Multiply a distance multiplier by
the A-minus-B displacement for the force. The closure Jacobian has one column per
tree joint, omitting zero base columns. Floating-base reduced dynamics retain the
usual `BaseState` input and six leading generalized components.

## Names and IDs

`Robot.name` comes from the URDF robot name. Links retain their URDF names.
Resolve a name once and reuse the returned link ID in repeated calculations:

=== "Rust"

    ```rust
    let robot = Robot::from_urdf("robot.urdf")?;
    let tool = robot.link_id("tool")?;
    ```

=== "Python"

    ```python
    robot = Robot.from_urdf("robot.urdf")
    tool = robot.link_id("tool")
    ```

=== "C++"

    ```cpp
    dynibo::Robot robot("robot.urdf");
    const auto tool = robot.link_id("tool");
    ```

=== "C"

    ```c
    DyniboRobot *robot = NULL;
    size_t tool = 0;
    check(dynibo_robot_from_urdf("robot.urdf", &robot));
    check(dynibo_robot_link_id(robot, "tool", &tool));
    ```

A link ID is scoped to the model that produced it. Do not persist it as model
data or use it with an independently loaded robot.

## Model state and calculation state

In Rust, you can separate immutable model loading from mutable calculation storage:

- `RobotModel::from_urdf(path)` loads and validates the model without allocating
  a workspace, and exposes the same metadata queries as a robot.
- `model.robot()` creates a fixed-base instance at the world origin;
  `model.floating_robot()?` checks that the root link has positive mass and
  creates a floating-base instance.
- `robot.model()` and `model.clone()` share the immutable model without
  allocating a workspace. All instances derived from the same model share link
  IDs, whereas independently loaded URDFs have distinct ID scopes.
- `RobotModel` does not store a fixed-base pose; use `robot.fork()` to copy the
  current fixed-base pose and gravity vector into an independent instance with
  fresh calculation storage.

Topology and inertial data come from URDF, while joint position, velocity, and
acceleration are supplied to each calculation. A fixed `Robot` persists its base
frame; a `FloatingRobot` takes pose, velocity, and acceleration explicitly via
`BaseState` on every call. See [Fixed and Floating
Bases](fixed-and-floating-bases.md).
