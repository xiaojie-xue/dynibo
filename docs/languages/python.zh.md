# Python 指南

Python 绑定在 dynibo 原生库之上提供面向对象接口。使用 `python -m pip install dynibo`
安装，并从 `dynibo` 导入公开类型。

## 生命周期与错误

建议将 `Robot` 用作上下文管理器，以便确定性地释放原生资源：

```python
from dynibo import DyniboError, Robot

try:
    with Robot.from_urdf("robot.urdf") as robot:
        print(robot.name)
except DyniboError as error:
    print(f"dynibo: {error}")
```

无效模型输入会抛出 `ModelError`，数值求解器失败会抛出 `SolverError`，原生边界
捕获到 panic 时会抛出 `PanicError`。这些异常都继承自 `DyniboError`。

## 数组与结果

关节输入接受 NumPy 数组或数值序列；连续 `float64` 数组在拷贝到原生 Rust 缓冲区执行
释放 GIL 的计算前，无需额外的 dtype 转换或步长重排。`Pose` 和 `Twist` 是不可变的
值对象。向量和矩阵方法返回 `float64` NumPy 数组，矩阵采用列主序的一维布局，转为二维
视图时请使用 `arr.reshape((rows, cols), order="F")`，详见
[参考系与空间向量](../user-guide/frames-and-spatial-vectors.md)。

控制循环可通过 `out=` 复用调用方预先分配的输出缓冲区：

```python
import numpy as np

q = np.zeros(robot.joint_count)
gravity = np.empty(robot.generalized_count)
robot.gravity(q, out=gravity)
```

每个 `Robot` 持有一个原生 workspace，同一实例上的调用会按顺序串行执行。需要并行计算时，
请使用 `fork()` 或独立的机器人实例。

## 浮动基座

`FloatingRobot` 拥有独立 workspace，且不保存可变的基座状态。每次计算都需将
`BaseState` 作为第一个参数传入：

```python
from dynibo import BaseState, FloatingRobot, Pose

with FloatingRobot.from_urdf("robot.urdf") as robot:
    target = robot.link_id("tool")
    q = [0.0] * robot.joint_count
    base = BaseState(frame=Pose(translation=(0.1, 0.0, 0.0)))
    pose = robot.forward_kinematics(base, q, target)
    mass = robot.mass_matrix(base, q)
```

浮动基座满足 `generalized_count == joint_count + 6`；广义输出先是世界坐标系下的角分量，
再是线分量。只有固定基座 `Robot` 提供 `set_base_frame()`；`Robot` 和 `FloatingRobot`
均提供 `gravity_vector` 和 `set_gravity()`。

`link_id()` 与 `link_id_at()` 返回绑定到所属模型的 `LinkId`（`int` 子类），既可直接用于
NumPy 数组索引，又能拒绝跨模型误用；传入普通 `int` 仍兼容，但会触发 `DeprecationWarning`。
软件包内置 PEP 561 类型存根（`py.typed` 与 `__init__.pyi`）。

## 参数更新与逆动力学回归矩阵

固定基座与浮动基座均可计算无外载荷的广义力 `τ = Y π`。回归矩阵按列存储，
大小为 `G × P`，其中 `P = 10 × 连杆数`。每个连杆（含根连杆）依次占用
`[m, hx, hy, hz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz]`。这里的 `h` 为质量乘以质心坐标，
`I` 为相对连杆原点的惯量。编辑连杆惯性时请传入相对质心的惯量。
仅调整惯性时可复用同一运动样本的 `Y`。更新关节原点、轴、重力或运动状态后需重新计算。

下面的固定基座示例使用已加载的 `robot` 和一组关节状态。浮动基座在 `q` 前传入 `base`。
`robot.model_joint_count` 包含固定关节，`robot.joint_info(joint).dof_index`
对固定关节返回 `None`。也可用 `Robot.from_urdf_str(xml)` 从字符串加载。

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

候选参数与原模型独立。可用 `candidate.copy_from(saved)` 恢复同一模型的候选值。
与 `fork()` 共享模型时，首次调用 `update_parameters` 会分离当前实例。
独占后可调用 `try_update_parameters_in_place`。不同加载实例的参数不可混用。

`set_joint_origin` 会归一化四元数。若平移含非有限值，或四元数的模长平方非有限或不大于
`1e-24`，接口会抛出 `ValueError`，并保留原位姿。

`trial = candidate.copy()` 会复制尚未提交的编辑，`trial.copy_from(trial)` 保持原值。
同一模型及其 `fork()` 实例的关节快照按值比较。`LinkInertial` 支持形状为 `(3,)` 的
质心数组和 `(3, 3)` 的 NumPy 惯量矩阵。`set_joint_axis` 接受三元素数组并自动归一化。

[打开 Python API 参考](../reference/python.md){ .md-button }
