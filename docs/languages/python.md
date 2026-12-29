# Python Guide

The Python binding provides an object-oriented interface over the native dynibo
library. Install it with `python -m pip install dynibo` and import public types
from `dynibo`.

## Lifetime and errors

Use `Robot` as a context manager so native resources are released
deterministically:

```python
from dynibo import DyniboError, Robot

try:
    with Robot.from_urdf("robot.urdf") as robot:
        print(robot.name)
except DyniboError as error:
    print(f"dynibo: {error}")
```

Invalid model input raises `ModelError`, numerical solver failure raises
`SolverError`, and a panic caught at the native boundary raises `PanicError`.
All inherit from `DyniboError`.

## Arrays and results

Joint inputs accept NumPy arrays or Python sequences of numbers. Contiguous
`float64` arrays avoid dtype conversion and strided copies before being copied
into an owned Rust buffer for the GIL-free calculation. Poses and twists are
immutable value objects. Vector and matrix methods return `float64` NumPy
arrays; matrices stay flat and column-major—reshape them with
`arr.reshape((rows, cols), order="F")`. See
[Frames and Spatial Vectors](../user-guide/frames-and-spatial-vectors.md).

Reuse caller-owned storage in control loops with `out=`:

```python
import numpy as np

q = np.zeros(robot.joint_count)
gravity = np.empty(robot.generalized_count)
robot.gravity(q, out=gravity)
```

Each `Robot` owns one native workspace. Calls on the same instance are
serialized. Use separate robot instances when calculations must run in parallel.

## Floating bases

`FloatingRobot` has its own workspace and never stores a mutable base state.
Supply `BaseState` as the first argument to every calculation:

```python
from dynibo import BaseState, FloatingRobot, Pose

with FloatingRobot.from_urdf("robot.urdf") as robot:
    target = robot.link_id("tool")
    q = [0.0] * robot.joint_count
    base = BaseState(frame=Pose(translation=(0.1, 0.0, 0.0)))
    pose = robot.forward_kinematics(base, q, target)
    mass = robot.mass_matrix(base, q)
```

For floating robots, `generalized_count == joint_count + 6`; generalized
outputs begin with world-frame angular then linear base components. Only fixed
`Robot` exposes `set_base_frame()`; both `Robot` and `FloatingRobot` expose
`gravity_vector` and `set_gravity()`.

`link_id()` and `link_id_at()` return a model-scoped `LinkId` (an `int`
subclass) that rejects cross-model use while still indexing NumPy arrays.
Passing a plain `int` remains accepted with a `DeprecationWarning`. The package
ships PEP 561 type stubs (`py.typed` and `__init__.pyi`).

## Parameter updates and inverse dynamics regression

For either base type, unloaded generalized forces satisfy `tau = Y * pi`.
The column-major regressor has shape `G x P`, with `P = 10 * link_count`.
Each link including the root contributes
`[m, hx, hy, hz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz]` in link order.
Here `h` is mass times the center of mass and `I` is about the link origin.
Supply inertia about the center of mass when editing a link.
Reuse `Y` for inertia-only changes at the same motion sample. Recompute it
when joint geometry, gravity or motion changes.

The example assumes a loaded fixed-base robot and one motion sample. For a
floating robot pass `base` before `q`. Use `Robot.from_urdf_str(xml)` for XML
text. `robot.model_joint_count` includes fixed joints, whose
`robot.joint_info(joint).dof_index` is `None`.

```python
import numpy as np
from dynibo import LinkInertial

g, p = robot.generalized_count, robot.inertial_parameter_count
buf = np.empty(g * p)
y = robot.inverse_dynamics_regressor(q, qd, qdd, out=buf).reshape((g, p), order="F")
candidate = robot.parameters()
link = robot.link_id_at(robot.link_count - 1)
old = candidate.link_inertial(link)
candidate.set_link_inertial(link, LinkInertial(
    old.mass + 0.05, old.center_of_mass, old.inertia_at_com
))
predicted = y @ candidate.inertial_parameters()
robot.update_parameters(candidate)
np.testing.assert_allclose(predicted, robot.inverse_dynamics(q, qd, qdd), atol=1e-10)
```

Candidates are independent. Restore one with `candidate.copy_from(saved)`.
The first `update_parameters` detaches the instance from any forks. Use
`try_update_parameters_in_place` once exclusive. A separate URDF load creates
a new scope and rejects the original candidate.

`set_joint_origin` normalizes the quaternion. If the translation is non-finite
or the squared quaternion norm is non-finite or at most `1e-24`, the call
raises `ValueError` and leaves the previous pose intact.

Use `trial = candidate.copy()` to branch from pending edits. `trial.copy_from(trial)`
leaves the values unchanged. Joint snapshots compare by value within a model
scope, including forks. `LinkInertial` accepts NumPy arrays of shape `(3,)`
for the center of mass and `(3, 3)` for the tensor. `set_joint_axis` accepts a
three-element array and normalizes it.

[Open the Python API reference](../reference/python.md){ .md-button }
