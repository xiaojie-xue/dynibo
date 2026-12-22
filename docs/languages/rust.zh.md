# Rust 指南

Rust crate 是 dynibo 的原生接口，提供强类型 link ID、每个实例独立的 workspace、
调用方持有的输出缓冲区，以及详细的 `Error` 枚举变体。

```bash
cargo add dynibo
```

## 典型设置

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

## 内存分配、状态快照与并发

重复计算矩阵或广义力时，应预先创建并复用输出缓冲区。如果在控制循环的同一 `(q, qd)`
状态下连续查询多项运动学与动力学结果，可以使用 `robot.state(&q, &qd)`（或
`floating_robot.state(&base, &q, &qd)`）一次性预计算关节变换、位姿和速度，再零分配地
复用于 `forward_kinematics`、`jacobian`、`mass_matrix`、`inverse_dynamics` 和
`forward_dynamics` 等查询中。

每个并发计算都需要独立的 `Robot::fork()` 实例。`set_gravity(...)` 按实例配置重力加速度
（默认 `[0.0, 0.0, -9.80665]` m/s²），并由 `fork()` 继承。`LinkId` 绑定到所属模型，不能
与独立加载的其他模型混用。

## 模型参数与辨识

Rust 接口可用 `RobotModel::from_urdf_str` 读取 URDF 字符串并编辑数值参数副本。
`model_joint_count()` 和 `joint_id_at(i)` 包含固定关节。通过
`joint_info(id)?.dof_index` 查找对应的关节向量下标。固定关节没有下标，但修改其原点
会移动它所连接的整个子树。

也可以调用 `Robot::from_urdf_str` 或 `FloatingRobot::from_urdf_str` 直接从字符串构建计算实例。

下面使用随仓库提供的 Franka 模型，调整法兰的固定安装位置。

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

`parameters()` 和克隆参数集会分配内存。多次尝试不同参数时，用 `copy_from` 恢复标称值。
`update_parameters` 在写入共享模型时复制一份，其他实例、原有句柄、载荷缓冲区和工作区
尺寸均保持不变。建议每个工作线程在循环外先完成一次分离。如果之后持有新的
`robot.model()` 快照或 fork，模型会重新共享，此时 `try_update_parameters_in_place`
返回 `Error::SharedModel`，实例不变。即使 XML 相同，独立加载的模型也不能混用参数或句柄。

几何和运动状态给定时，空载逆动力学结果为 `Y * pi`。Y 按列主序存储，有
`generalized_count()` 行和 `10 * link_count()` 列。按 `link_id_at` 顺序，每个连杆贡献
`[m, hx, hy, hz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz]`。一阶矩 h 为质量乘以质心坐标，
I 是关于连杆原点的惯量。编辑模型时 `LinkInertial::inertia_at_com` 需要填写关于
**质心**、以连杆坐标轴表达的惯量。只改变惯性参数时，更新 pi 即可复用 Y。

若只比较不同的质量、质心和惯量，可在预分配好 `trial.inertial_parameter_count()` 个
元素后，使用 `trial.inertial_parameters(&mut pi)?` 直接导出候选参数并计算 `Y * pi`。
此过程不会改变机器人。若修改了关节原点或轴向，需要先提交参数再重算 Y。

固定基座的根连杆对应十个零列。浮动基座调用时在 `q` 前传入 `&base`，前六行依次为
根原点处的世界系力矩和力。两种状态快照都支持
`state.inverse_dynamics_regressor(qdd, &mut y)`。回归矩阵不含外部载荷和摩擦。
在仓库中运行 `cargo run --example identification`，可对照逆动力学结果验证矩阵乘积。

## 类型与错误

`Frame` 是 nalgebra 的三维刚体变换 `Isometry3<f64>`（crate 已重导出 `dynibo::nalgebra`）。
`Twist` 和 `Wrench` 提供具名的 angular/linear 与 torque/force 分量及算术运算符。可能失败的
调用返回 `dynibo::Result<T>`；`Error::category()` 提供稳定的粗粒度分类，具体错误变体则
保留详细信息。

[打开 Rust API 参考](https://docs.rs/dynibo){ .md-button }
