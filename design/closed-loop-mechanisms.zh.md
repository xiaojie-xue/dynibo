# 基于 URDF 闭环约束的运动学与动力学

## 模型边界

选取一棵生成树，把切开的运动副表示为 robot 的直接子元素 constraint。
每个 link 仍只出现一次，树上包含曲柄、推杆、被动关节及它们的惯量。
如原先已把推杆质量合并到小腿，建模时应先扣除，避免重复计入。

```xml
<constraint name="left" type="spherical">
  <frame_a link="rod" xyz="0 0 -0.20"/>
  <frame_b link="foot" xyz="0.04 0.035 0"/>
</constraint>
<constraint name="right" type="distance">
  <frame_a link="crank" xyz="0.04 0 0"/>
  <frame_b link="foot" xyz="0.04 -0.035 0"/>
  <distance value="0.20"/>
</constraint>
```

这是 Dynibo 的 URDF 扩展。两个示例展示了显式推杆和忽略推杆惯性的两种建模方式。
同一支链只使用一种。锚点 xyz 在各自 link 中表达，单位 m，默认零。
球铰约束有三行，定长约束有一行。按 XML 顺序堆叠。约束数量与约束秩不同。
顶层 joint 的父子关系仍然必须构成一棵树。现有 urdf-rs 过滤扩展标签，
加载器从原始 XML 提取约束，在树已经排序后绑定 link 索引，加载和字符串解析使用相同路径。

Robot 和 FloatingRobot 保留完整树坐标，原有树算法不会主动闭合机构。
通过 reduced_model 选择独立坐标及其顺序，返回共享当前模型快照、具有独立工作区的实例。
驱动器和独立坐标是不同概念。只有在独立坐标取电机轴、从属关节无驱动时，
降维关节力才可直接解释为电机输出轴力矩。按 pitch/roll 建立的实例返回踝关节等效力矩。
从电机和从踝角出发解算是同一组方程的两种坐标划分。无需独立的传动描述文件。

## 约束计算

令 n 为树的活动关节数，m 为约束行数，k=n−m。只处理局部独立约束。
所有约束在根坐标系求值，消去基座刚体运动。H 为 m×n 的列主序关节雅可比。
浮动基广义雅可比对应 [0ₘₓ₆ H]，约束反力在根坐标系表达。外部世界坐标中的
接触、摩擦不等式、碰撞和时间积分均不由内部闭环约束处理。

对每个锚点，r 是旋转到根坐标系的偏移。点速度和加速度偏置为
vₚ = v + ω×r 和 aₚ = a + α×r + ω×(ω×r)，其中树关节加速度设为零。
记 d=pₐ−pᵦ，D=Jₐ−Jᵦ，w=vₐ−vᵦ，c=aₐ−aᵦ。

| 类型 | Φ | H | γ = Ḣ q̇ | 乘子在 A 点产生的力 |
|---|---|---|---|---|
| spherical | d | D | c | λ |
| distance | (dᵀd−L²)/2 | dᵀD | wᵀw+dᵀc | λd |

B 点受反向力。定长乘子单位 N/m。位置迭代中用实际长度误差判定收敛，
避免长度尺度不同导致短杆过早收敛。

## 坐标分割及投影

给定独立关节 i，补集为 d。按树索引取列 Hᵢ、Hᵈ，要求 Hᵈ 在当前构型可逆。
只对从属变量做 Newton 更新 Hᵈ Δqᵈ = −Φ，限制步长并回溯。零位或用户传入的完整
构型作为初值。最近成功闭合的构型可作为下一次初值。失败不能污染已保存的装配分支。
多解时初值决定局部分支，不能保证找到所有解。对奇异、超限、不收敛分别报告错误。

在原始树顺序写入 Nᵢ=I，Nᵈ=−(Hᵈ)⁻¹Hᵢ，bᵢ=0，bᵈ=−(Hᵈ)⁻¹γ。
于是 q̇=Nv，q̈=Na+b。计算使用分解和回代。浮动基投影 P=diag(I₆,N)，
固定基 P=N。浮动基的基座运动沿用 BaseState，q、qd、qdd 始终仅包含关节。

## 动力学

树动力学满足 M a + h = τ + Hᵀλ（浮动基时 H 补零列）。h 包括重力、速度项及已知阻力载荷。
降维末端雅可比 JP，惯量 PᵀMP，逆动力学 PᵀRNEA(q,q̇,q̈)，无载回归矩阵 PᵀY。
降维正动力学解 (PᵀMP) aᵣ = τᵣ − PᵀRNEA(q,q̇,b)，此时基座加速度置零。
完整正动力学将任意树广义力投到约束切空间并求解以下对称不定系统。

```text
[ M  -Hᵀ ] [ a ]   [ τ − h ]
[-H   0  ] [ λ ] = [   γ   ]
```

即使 M 因无质量虚拟连杆而奇异，完整系统仍有可能可解。
给定一致运动且只在独立关节上施力时，逆动力学的从属行给出 Hᵈᵀ λ = τ_tree,d。
浮动基的前六项是实现指定运动所需的基座 wrench。自由漂浮时应核查它是否为零，
或显式建模已知接触载荷。积分后需重新闭合位置和速度，单独满足加速度约束无法消除漂移。

## 验证与优化

用双 RUS 踝关节验证两种坐标系往返、HN=0、时间差分、虚功一致性、降维与完整
动力学交叉验证、反力符号。另用定长约束验证非零偏置、根锚点、单位和奇异性。
测试固定与浮动基、外载、工作区复用、输入错误和计算期分配。
基准实现采用预分配的稠密求解。大规模模型后续可按支链分组做位置迭代，
或在树质量矩阵可逆时复用 ABA 分解实现 Schur 补。不同支链的整机惯性耦合仍须保留。

## 使用与接口约定

[并联脚踝模型](../examples/data/parallel_ankle.urdf) 包含 8 个活动关节。两条支链各有电机、两个相交的万向副转轴和一根刚性推杆，
推杆末端与足部之间各有 3 行球铰约束。每组求解保留 2 个独立位置。下面的计算把输出角转换为电机角，
再在电机坐标下求电机轴力矩与两处闭合力。

```rust
use dynibo::Robot;

fn main() -> dynibo::Result<()> {
    let tree = Robot::from_urdf("examples/data/parallel_ankle.urdf")?;
    let mut pr = tree.reduced_model(&["j_pitch", "j_foot"])?;
    let mut ab = tree.reduced_model(&["j_cranka", "j_crankb"])?;
    let mut full = [0.0; 8];
    pr.expand_position(&[0.10, -0.08], &mut full)?;
    let axes = ab.independent_indices();
    let q = [full[axes[0]], full[axes[1]]];
    ab.set_seed(&full)?;
    let mut u = [0.0; 2];
    let mut reactions = [0.0; 6];
    ab.inverse_dynamics_with_reactions(
        &q, &[0.1, -0.2], &[0.4, 0.3], &[], &mut u, &mut reactions,
    )?;
    Ok(())
}
```

记 G 为树广义维数，K 为降维广义维数。固定基座时 G=n、K=k，浮动基座时 G=n+6、K=k+6。
矩阵按列主序展平。约束几何在根坐标系计算，因此展开函数无需输入基座位姿。

| 对象 | 方法 | 输入 → 输出 |
|---|---|---|
| 树 | constraint_residual / constraint_jacobian / constraint_bias | 完整关节状态 → m / m×n / m |
| 降维模型 | expand_position / expand_velocity / expand_acceleration | 独立关节状态 → n |
| 降维模型 | velocity_map | 独立位置 → G×K |
| 降维模型 | forward_kinematics / jacobian | 独立位置、目标 link → 世界位姿 / 6×K |
| 降维模型 | mass_matrix | 独立位置 → K×K |
| 降维模型 | inverse_dynamics / inverse_dynamics_with_reactions | 独立运动、已知外载 → K / (K, m) |
| 降维模型 | forward_dynamics | 独立位置和速度、K 维力、外载 → K 维加速度 |
| 降维模型 | constrained_forward_dynamics | 独立位置和速度、G 维力、外载 → G 维加速度和 m 维乘子 |
| 降维模型 | inverse_dynamics_regressor | 独立运动 → K×(10×link_count) |

Rust 通过切片写入输出，Python 对单数组结果支持 out，双输出返回一对数组。
浮动基座的末端查询和动力学方法将 BaseState 放在关节输入之前。树实例和降维实例共享创建时的模型，
之后对原实例的几何、惯量、重力或根位姿修改不会自动同步。修改后应重新创建降维实例。

### 求解器和故障处理

- 初始化时传入不重复的活动关节名，要求 0 < m < n。局部秩在具体构型求值时检查。
- 初值默认全零。set_seed 接收完整 n 维位置，求解时独立位置由调用参数覆盖。
  首次迭代的从属雅可比已经奇异时，需要另选初值或独立坐标。
- ClosureOptions 默认最多 40 次更新、位置误差 1e-11 m、每轴步长上限 0.4 rad 或 0.4 m。
  每次最多尝试 16 次步长，逐次减半。求解成功后检查 URDF 位置限位。速度和力矩限幅由调用者处理。
- 线性系统采用行缩放、部分选主元 LU 和回代残差检查。遇到奇异矩阵或无法收敛时，
  Rust 分别返回 ConstraintSingular 或 ClosureNotConverged，Python 抛出 SolverError。
  不对冗余约束自动删行，不为不可行目标自动裁剪坐标。位置闭合失败保留之前的装配分支初值。
- 计算期间的无堆分配保证针对 Rust 成功路径。降维实例构建时分配稠密工作区，包含完整回归矩阵暂存。
  Python 仍需处理输入转换和输出数组。

### 复现

在源码根目录运行 `cargo test --locked -p dynibo --test closed_loop --test allocation`。
安装本分支构建的 Python wheel 后运行 `python3 examples/python/parallel_ankle.py`。
测试模型为合成数据，未标定任何实体机器人。测试覆盖正常装配分支附近的往返和数值一致性，
不构成对整个可达空间、实时最坏耗时或实机控制安全性的验证。
