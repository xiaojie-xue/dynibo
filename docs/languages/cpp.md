# C++ Guide

The C++17 interface is a header-only RAII wrapper over dynibo's stable C ABI.
Include `<dynibo/dynibo.hpp>` and link the native library through the installed
CMake target:

```cmake
find_package(dynibo CONFIG REQUIRED)
target_compile_features(my_robot PRIVATE cxx_std_17)
target_link_libraries(my_robot PRIVATE dynibo::dynibo)
```

## Ownership and errors

`dynibo::Robot` owns both a native robot handle and its reusable workspace. It
cannot be copied, but it can be moved. Its destructor releases both handles.
Failures are reported as `dynibo::Error`:

```cpp
try {
    dynibo::FloatingRobot robot("robot.urdf");
    // Use robot...
} catch (const dynibo::Error& error) {
    std::cerr << error.what() << '\n';
    std::cerr << "status: " << error.status() << '\n';
}
```

One `Robot` contains one mutable workspace. Do not invoke calculation methods
concurrently on the same object. Use a separate `Robot` per parallel worker.

## Value types

The wrapper intentionally reuses ABI-compatible C value types:

| Meaning | Type |
|---|---|
| Link identifier | `dynibo::LinkId` (model-scoped, `.index()`; pass to `robot.make_load(...)`) |
| Joint identifier and snapshot | `dynibo::JointId`, `dynibo::JointInfo` |
| Joint motion type | `DyniboJointType` |
| Physical link inertia | `DyniboLinkInertial` |
| Move-only candidate | `dynibo::ModelParameters` |
| Pose | `DyniboPose` |
| Spatial motion | `DyniboTwist` |
| External load | `DyniboLoad` |
| IK settings | `DyniboIkOptions` |
| Floating state | `dynibo::BaseState` calculation argument |

Both `dynibo::Robot` and `dynibo::FloatingRobot` support `set_gravity()` and
`gravity_vector()`. Matrix operations return flat `std::vector<double>` values in
column-major order; use the `*_into` overloads (such as `jacobian_into`,
`mass_matrix_into`, `inertial_parameters_into`, `inverse_dynamics_regressor_into`, `inverse_dynamics_into`, `forward_dynamics_into`, and
`forward_kinematics_all_into`) to write into preallocated, exactly sized output
buffers without allocating. See [Frames and Spatial Vectors](../user-guide/frames-and-spatial-vectors.md).

## Parameter updates and inverse dynamics regression

For either base type, unloaded generalized forces satisfy `tau = Y * pi`.
The column-major regressor has shape `G x P`, with `P = 10 * link_count`.
Each link including the root contributes
`[m, hx, hy, hz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz]` in link order.
Here `h` is mass times the center of mass and `I` is about the link origin.
Supply inertia about the center of mass when editing a link.
Reuse `Y` for inertia-only changes at the same motion sample. Recompute it
when joint geometry, gravity or motion changes.

`robot.parameters()` returns a move-only `dynibo::ModelParameters`.
Call `update_parameters` once to detach the workspace from the underlying
model. The following assumes a loaded robot and a motion sample. Pass
`base` before `q` on floating robots.

```cpp
auto candidate = robot.parameters();
robot.update_parameters(candidate);
const auto link = robot.link_id_at(robot.link_count() - 1);
auto inertia = candidate.link_inertial(link);
inertia.mass += 0.05;
candidate.set_link_inertial(link, inertia);
robot.try_update_parameters_in_place(candidate);
std::vector<double> pi(robot.inertial_parameter_count());
std::vector<double> y(robot.generalized_count() * pi.size());
robot.inertial_parameters_into(pi);
robot.inverse_dynamics_regressor_into(q, qd, qdd, y);
```

Both robot classes accept XML via `from_urdf_str(xml)`. Iterate through
`model_joint_count()` using `joint_id_at(i)`. For a fixed joint, both
`joint_info(id).axis` and `dof_index` are `std::nullopt`.

`set_joint_origin` normalizes the quaternion. If the translation is non-finite
or the squared quaternion norm is non-finite or at most `1e-24`, the call
raises `dynibo::Error` with status `DYNIBO_STATUS_INVALID_ARGUMENT` and leaves the previous pose intact.

Use `auto trial = candidate.clone()` to keep pending edits and vary one parameter.
`trial.copy_from(candidate)` restores the values using existing storage. Both
candidates keep the original model scope. `candidate.native_handle()` borrows
the C handle until the candidate is moved or destroyed. Never free it from C.

## Native interoperation

`native_handle()` and `workspace_handle()` are escape hatches for calling the C
API. The returned pointers are borrowed: do not destroy them and do not retain
them after the `dynibo::Robot` is moved or destroyed.

[Open the C++ API reference](../cpp-api/dynibo_8hpp.md){ .md-button }
