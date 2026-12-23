# C 指南

C 接口是 dynibo 的稳定 ABI。包含 `<dynibo/dynibo.h>`，并链接安装后的
`dynibo::dynibo` CMake target 或 `dynibo_c` 动态库。

## 命名

C 语言没有命名空间，因此所有导出函数使用 `dynibo_` 前缀，常量使用 `DYNIBO_`，
不透明对象类型和值结构体使用 `Dynibo` 前缀。与其他语言接口的对应关系参见
[API 对照](api-mapping.md)。

## 所有权

机器人句柄与 workspace 句柄均为不透明类型。Workspace 只能与创建它的机器人句柄一起
使用，不能跨模型混用。两个句柄都需要显式释放：

```c
DyniboRobot *robot = NULL;
DyniboWorkspace *workspace = NULL;

/* 创建并使用句柄…… */

dynibo_workspace_destroy(workspace);
dynibo_robot_destroy(robot);
```

销毁函数接受空指针（`NULL`）。输入和输出数组始终由调用方持有。除非函数文档另有说明，
指针参数不得为空，且输出缓冲区不得与任何输入重叠。

## 错误处理

可能失败的函数返回 `DyniboStatus`。失败后，`dynibo_last_error_message()` 返回线程局部的
错误消息；该字符串在同一线程再次调用可能失败的 dynibo 函数前保持有效：

```c
static int check(DyniboStatus status) {
    if (status == DYNIBO_STATUS_OK)
        return 1;
    fprintf(stderr, "dynibo: %s\n", dynibo_last_error_message());
    return 0;
}
```

如果需要长期保存消息，请先复制字符串。下一次成功调用会清空该消息。

## 缓冲区与 workspace

API 会严格校验输入和输出长度。关节状态数组长度使用 `dynibo_robot_joint_count()`，
广义输出长度使用 `dynibo_robot_generalized_count()`。矩阵存储和浮动基座顺序定义在
[关节与广义坐标](../user-guide/joint-and-generalized-coordinates.md)中。

Workspace 是可变的，每个并行计算都需要独立的 workspace。固定基座世界位姿请通过
`dynibo_workspace_set_base_frame()` 按 workspace 配置（`dynibo_robot_set_base_frame()`
已弃用），重力加速度通过 `dynibo_workspace_set_gravity()` /
`dynibo_floating_workspace_set_gravity()` 按 workspace 配置。`DyniboFloatingRobot`
不保存基座状态，而是在每次计算时传入 `DyniboBaseState`。

## 浮动基座

浮动基座机器人与 workspace 使用独立的 C 类型：

```c
DyniboFloatingRobot *robot = NULL;
DyniboFloatingWorkspace *workspace = NULL;
check(dynibo_floating_robot_from_urdf("robot.urdf", &robot));
check(dynibo_floating_workspace_create(robot, &workspace));

DyniboBaseState base = {0};
base.frame.rotation_xyzw[3] = 1.0;
size_t target = 0;
check(dynibo_floating_robot_link_id(robot, "tool", &target));
check(dynibo_floating_forward_kinematics(
    robot, workspace, &base, q, joint_count, target, &pose));

dynibo_floating_workspace_destroy(workspace);
dynibo_floating_robot_destroy(robot);
```

浮动基座的 `generalized_count` 为 `joint_count + 6`；广义输出依次为世界坐标系下的
角分量、线分量，以及各关节分量。

## 参数更新与逆动力学回归矩阵

固定基座与浮动基座均可计算无外载荷的广义力 `τ = Y π`。回归矩阵按列存储，
大小为 `G × P`，其中 `P = 10 × 连杆数`。每个连杆（含根连杆）依次占用
`[m, hx, hy, hz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz]`。这里的 `h` 为质量乘以质心坐标，
`I` 为相对连杆原点的惯量。编辑连杆惯性时请传入相对质心的惯量。
仅调整惯性时可复用同一运动样本的 `Y`。更新关节原点、轴、重力或运动状态后需重新计算。

从字符串加载可使用 `dynibo_robot_from_urdf_str`。下面的函数将已修改的候选参数
应用到当前工作区，其他工作区保持不变。调用方为 `y` 分配 `G × P` 个 double。

```c
DyniboStatus apply_and_regress(const DyniboRobot *r, DyniboWorkspace *w,
                               const DyniboModelParameters *candidate,
                               const double *q, const double *qd, const double *qdd,
                               double *y, size_t y_len) {
    DyniboStatus status = dynibo_workspace_update_parameters(w, candidate);
    if (status != DYNIBO_STATUS_OK) return status;
    return dynibo_inverse_dynamics_regressor(
        r, w, q, qd, qdd, dynibo_robot_joint_count(r), y, y_len);
}
```

用 `dynibo_parameters_create(r, w, &candidate)` 复制当前参数，使用后调用
`dynibo_parameters_destroy(candidate)`。首次提交后可使用
`dynibo_workspace_try_update_parameters_in_place`。通过
`dynibo_workspace_inertial_parameters` 或 `dynibo_parameters_inertial_parameters`
导出当前值或候选值。浮动基座用 `dynibo_floating_inverse_dynamics_regressor`，
第三个参数为基座状态。关节编号从 0 开始，包括固定关节，固定关节的
`DyniboJointInfo.dof_index` 为 `(size_t)-1`。

`dynibo_parameters_set_joint_origin` 会归一化四元数。若平移含非有限值，或四元数的模长平方非有限或不大于
`1e-24`，接口会返回 `DYNIBO_STATUS_INVALID_ARGUMENT`，并保留原位姿。

`DyniboJointInfo.name` 借用机器人持有的 `name_len` 个 UTF-8 字节，不保证以 NUL 结尾。
请用 `fwrite(info.name, 1, info.name_len, stdout)` 等按长度读取，避免使用 `strlen` 或 `%s`。
更新工作区不会使该指针失效，销毁机器人后则不可继续访问。

`dynibo_parameters_clone(candidate, &trial)` 复制包含未提交编辑的独立候选参数。
用 `dynibo_parameters_copy_from(trial, candidate)` 恢复已有副本。
每个独立句柄都需调用一次 `dynibo_parameters_destroy` 释放。

## ABI 与版本检查

头文件定义了 `DYNIBO_VERSION_MAJOR`、`DYNIBO_VERSION_MINOR` 和
`DYNIBO_VERSION_PATCH`，`dynibo_version()` 在运行时返回实际链接的原生库版本。
部署时应确保头文件和动态库来自同一个 dynibo 版本；运行时版本字符串便于排查部署不一致
问题。C ABI 不会在运行时协商不兼容的结构体布局。

## pkg-config 与动态库

非 CMake 构建可以使用已安装的 pkg-config 元数据：

```bash
cc main.c $(pkg-config --cflags --libs dynibo)
```

动态库文件名在 Linux 上为 `libdynibo_c.so`，macOS 上为 `libdynibo_c.dylib`，Windows 上为
`dynibo_c.dll`。动态库遵循各平台的常规加载规则：安装到标准搜索目录、配置合适的运行时
搜索路径，或在平台支持时与可执行程序一同部署。

[打开 C API 参考](../c-api/dynibo_8h.md){ .md-button }
