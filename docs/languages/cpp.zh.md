# C++ 指南

C++17 接口是建立在 dynibo 稳定 C ABI 之上的 header-only RAII 封装。包含
`<dynibo/dynibo.hpp>`，并通过安装后的 CMake target 链接原生库：

```cmake
find_package(dynibo CONFIG REQUIRED)
target_compile_features(my_robot PRIVATE cxx_std_17)
target_link_libraries(my_robot PRIVATE dynibo::dynibo)
```

## 所有权与错误

`dynibo::Robot` 同时持有原生机器人句柄和可复用 workspace。对象不可复制，但可以移动；
析构函数会自动释放两个句柄。失败通过 `dynibo::Error` 异常报告：

```cpp
try {
    dynibo::FloatingRobot robot("robot.urdf");
    // 使用 robot……
} catch (const dynibo::Error& error) {
    std::cerr << error.what() << '\n';
    std::cerr << "status: " << error.status() << '\n';
}
```

每个 `Robot` 只包含一个可变 workspace，因此不要在同一对象上并发调用计算方法。
每个并行工作线程应使用独立的 `Robot` 实例。

## 值类型

当前封装直接复用与 ABI 兼容的 C 值类型：

| 含义 | 类型 |
|---|---|
| Link 标识 | `dynibo::LinkId`（绑定到所属模型，提供 `.index()`；可传给 `robot.make_load(...)`） |
| 关节标识与快照 | `dynibo::JointId`、`dynibo::JointInfo` |
| 关节运动类型 | `DyniboJointType` |
| 连杆物理惯性 | `DyniboLinkInertial` |
| 仅支持移动的候选参数 | `dynibo::ModelParameters` |
| 位姿 | `DyniboPose` |
| 空间运动 | `DyniboTwist` |
| 外部载荷 | `DyniboLoad` |
| IK 配置 | `DyniboIkOptions` |
| 浮动基座状态 | 每次计算传入 `dynibo::BaseState` |

`dynibo::Robot` 和 `dynibo::FloatingRobot` 均提供 `set_gravity()` 与
`gravity_vector()`。矩阵操作返回列主序的一维 `std::vector<double>`；如需避免循环内
分配内存，可使用 `*_into` 重载（如 `jacobian_into`、`mass_matrix_into`、
`inertial_parameters_into`、`inverse_dynamics_regressor_into`、`inverse_dynamics_into`、`forward_dynamics_into`、`forward_kinematics_all_into`）
写入尺寸精确匹配的预分配缓冲区，详见[参考系与空间向量](../user-guide/frames-and-spatial-vectors.md)。

## 参数更新与逆动力学回归矩阵

固定基座与浮动基座均可计算无外载荷的广义力 `τ = Y π`。回归矩阵按列存储，
大小为 `G × P`，其中 `P = 10 × 连杆数`。每个连杆（含根连杆）依次占用
`[m, hx, hy, hz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz]`。这里的 `h` 为质量乘以质心坐标，
`I` 为相对连杆原点的惯量。编辑连杆惯性时请传入相对质心的惯量。
仅调整惯性时可复用同一运动样本的 `Y`。更新关节原点、轴、重力或运动状态后需重新计算。

`robot.parameters()` 返回只能移动的 `dynibo::ModelParameters`。先调用
`update_parameters` 让工作区与底层模型分离，随后可原地提交。以下示例假定
`robot`、`q`、`qd`、`qdd` 已就绪，浮动基座需在 `q` 前传入 `base`。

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

`Robot::from_urdf_str(xml)` 和 `FloatingRobot::from_urdf_str(xml)` 支持内存中的 URDF。
用 `joint_id_at(i)` 遍历 `model_joint_count()` 个关节。固定关节的
`joint_info(id).axis` 与 `dof_index` 均为 `std::nullopt`。

`set_joint_origin` 会归一化四元数。若平移含非有限值，或四元数的模长平方非有限或不大于
`1e-24`，接口会抛出 `dynibo::Error`（状态码 `DYNIBO_STATUS_INVALID_ARGUMENT`），并保留原位姿。

用 `auto trial = candidate.clone()` 保留尚未提交的编辑，再独立修改某个参数。
`trial.copy_from(candidate)` 可复用已有存储恢复参数。两个候选对象仍属于同一模型。
`candidate.native_handle()` 返回借用的 C 句柄，候选对象移动或销毁后即失效，请勿从 C 端释放。

## 与 C API 互操作

`native_handle()` 和 `workspace_handle()` 提供直接调用底层 C API 的入口。返回的指针
仅为借用：不要手动销毁它们，也不要在 `dynibo::Robot` 被移动或销毁后继续使用。

[打开 C++ API 参考](../cpp-api/dynibo_8hpp.md){ .md-button }
