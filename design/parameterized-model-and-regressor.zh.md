# Dynibo 参数化模型与逆动力学回归矩阵

基于 `87fcc3c7`（0.5.4）设计。Rust 核心已实现，保留原有公开签名、绑定行为和 `f64` 计算路径。新增方法仅开放给 Rust。参见 [Rust 指南](../docs/languages/rust.zh.md)、[完整示例](../examples/rust/identification.rs) 和文末的实测数据。

## 1. 两种工作负载

| 用户在改变什么 | 每次需要做什么 | 可以复用什么 |
|---|---|---|
| 几何、关节轴，或需要直接验证一套新惯量 | 对一个实例提交参数，再遍历整批样本计算 FK、RNEA 等 | 关节顺序、拓扑、句柄、工作区 |
| 几何和样本已固定，只辨识刚体惯性参数 | 每个样本计算一次 `Y`，后续由上层对不同 `π` 计算 `Yπ` | 同一批样本的回归矩阵或分解结果 |
| 只估计编码器零偏 | 上层把 `q + offset` 写入复用的输入缓冲 | 整个模型，几何雅可比可用于位置观测 |
| 普通控制 | 照常调用现有接口 | 不创建参数副本或回归矩阵 |

**核心决策**：参数更新只发生在显式写入时。计算时继续直接读取 [Model](../src/robot/model.rs) 的 `joint_kinematics`、`link_dynamics` 连续数组。不给每次关节访问增加参数选择分支、锁、引用计数操作或动态派发。回归矩阵作为独立算法实现。Dynibo 只负责模型计算及标准参数约定，参数选择、单位缩放、可辨识性、约束、鲁棒损失和求解器由上层负责。不增加 `num-dual` 或优化库依赖。

## 2. 固定拓扑，显式提交参数

### 2.1 模型与句柄

沿用 [现有拓扑](../src/robot/topology.rs)。根 link 下标为 0，模型关节 `j` 的子 link 为 `j+1`，固定关节也占模型关节槽。保留 `joint_count()` 只统计活动自由度的含义。增加不透明、带模型作用域的 `JointId`，避免把活动 DOF 编号误当模型关节编号。

```rust
// RobotModel 上的新增入口，以下省略 pub
fn from_urdf_str(xml: &str) -> Result<Self>;
fn model_joint_count(&self) -> usize;
fn joint_id(&self, name: &str) -> Result<JointId>;
fn joint_id_at(&self, index: usize) -> Result<JointId>;
fn joint_info(&self, id: JointId) -> Result<JointInfo<'_>>;
fn parameters(&self) -> ModelParameters;
```

- `JointInfo` 返回名称、类型、父子 `LinkId`、`dof_index: Option<usize>`、父系到关节的零位变换（将关节系坐标映射到父系）及关节系单位轴。固定关节的轴和 DOF 均为 `None`。原有按 DOF 的查询签名不变。
- `from_urdf_str` 与文件入口共用 [convert_urdf](../src/model/tree.rs)，仅在加载阶段解析。首版不向公开 API 暴露 `urdf_rs::Robot`，也不要求调用方持有解析器。参数迭代无需 XML。
- `model_id` 标识同一次加载所得的拓扑作用域。提交参数保留它，旧的 `JointId`、`LinkId` 和 `LoadBuffer` 仍能定位同一对象。重新加载相同 XML 产生独立作用域，跨作用域一律拒绝。ID 不代表参数版本，不能用作回归矩阵的唯一缓存键。

### 2.2 候选参数与校验

```rust
// ModelParameters 具有私有字段，支持显式深复制和同作用域的原地恢复
fn copy_from(&mut self, source: &Self) -> Result<()>;
fn joint_origin(&self, joint: JointId) -> Result<Frame>;
fn joint_axis(&self, joint: JointId) -> Result<Option<Vector3<f64>>>;
fn set_joint_origin(&mut self, joint: JointId, origin: Frame) -> Result<()>;
fn set_joint_axis(&mut self, joint: JointId, axis: Vector3<f64>) -> Result<()>;
fn link_inertial(&self, link: LinkId) -> Result<LinkInertial>;
fn set_link_inertial(&mut self, link: LinkId, value: LinkInertial) -> Result<()>;

// Robot 与 FloatingRobot 使用相同的两种提交入口
fn update_parameters(&mut self, parameters: &ModelParameters) -> Result<()>;
fn try_update_parameters_in_place(&mut self, parameters: &ModelParameters) -> Result<()>;
```

`ModelParameters` 只存作用域 ID 和两组可复制的紧凑数值数组。它不持有 `Arc<Model>`，不包含名称、拓扑、限位、重力、基座位姿和外载荷。关节类型只能读取。修改采用绝对值，优化器通过 `copy_from(nominal)` 和本次参数重建候选值，避免把上轮被拒绝的增量累积到下一轮。

| 数据 | setter 的处理 |
|---|---|
| 关节原点 | 支持固定关节。检查平移及旋转有限、四元数满足单位约束，避免 unchecked 构造绕过校验。保持 URDF 的 `origin × motion(q)` 顺序。 |
| 轴 | 拒绝固定关节。复用 [Joint::new](../src/model/joint.rs) 的缩放归一化和最小范数约束，防止大数求范数溢出。 |
| `LinkInertial { mass, center_of_mass, inertia_at_com }` | 整体替换。输入为 kg、m、kg·m²，质心和关于质心的惯量均以 link 轴表达。质量非负，数据有限，拒绝明显非对称矩阵，容差内对称化，再按现有缩放谱检验检查半正定性。 |
| 派生量 | 在 setter 内复用 [Link::new](../src/model/link.rs) 的数值稳定实现，先算出完整 `LinkDynamics`，检查一阶矩及原点惯量有限，再覆盖候选槽。浮动根质量必须在提交时大于零。 |

将校验和派生计算提取为 crate 内部纯函数，让 URDF 导入和 setter 共享数学约定。URDF 的惯性坐标系旋转只在导入时应用一次。严格物理可实现性、三角不等式、先验及辨识约束留给上层，避免改变既有 URDF 的接受范围。成功的 setter 不分配，单项失败保持该槽原值。批量修改中任一步失败应放弃本轮候选或从标称参数恢复。

### 2.3 写时复制和一致性

保留 [Robot 和 FloatingRobot](../src/robot.rs) 现有字段及 `Arc<Model>`。为内部 `Model` 提供保留作用域的私有复制能力。两条提交路径共用校验和无失败写入逻辑。

1. 先检查作用域、两组数组长度、基座模式要求。候选字段私有且 setter 已完成数值验证，提交时无需再做特征值分解。任何可恢复错误都在写入前返回。
2. 普通入口使用 `Arc::make_mut`。若仍有 `RobotModel`、`fork()` 或外部保存的 `robot.model()` 快照共享此版本，首次写入会复制整个模型，包括名称和拓扑数组。只复制已验证的数据，不重建拓扑。旧句柄继续观察旧版本。
3. 严格入口仅使用 `Arc::get_mut`。共享时返回 `SharedModel`，绝不静默复制。先在初始化阶段调用一次普通入口取得私有版本，之后避免在迭代间持有新的模型快照。并行时每个工作线程准备一个私有实例。
4. 对两组紧凑数组使用 `copy_from_slice`，同步更新 `Joint.kinematics` 和 `Link.dynamics` 的只读查询副本。为这两个私有字段增加 crate 内部赋值方法，只复制已经验证的值。所有写入集中在一个函数，保持 RNEA 读取的质心惯量、CRBA/ABA 读取的空间惯量和元数据查询一致。首版提交为 O(L)，不引入脏位、逐关节版本号或按帧扫描。
5. `&mut self` 保证提交期间没有仍可使用的 [状态快照](../src/robot/state.rs)。下一次 `state()` 覆写缓存，普通内核依旧初始化自己读取的 scratch。无需清零整个工作区。提交不改变当前重力、固定基座位姿、限位或已分配容量。

```rust
let model = RobotModel::from_urdf(path)?;
let mount = model.joint_id("fer_joint8")?; // 固定关节也可更新
let tool = model.link_id("fer_link8")?;
let nominal = model.parameters();
let mut trial = nominal.clone();
let mut robot = model.robot();
robot.update_parameters(&nominal)?; // 在循环外完成共享模型分离

for delta in candidates {
    trial.copy_from(&nominal)?;
    let mut pose = nominal.joint_origin(mount)?;
    pose.translation.vector.x += delta;
    trial.set_joint_origin(mount, pose)?;
    robot.try_update_parameters_in_place(&trial)?;
    for q in &samples {
        let world_from_tool = robot.forward_kinematics(q, tool)?;
        // 上层累积本候选的误差
    }
}
```

每轮只提交一次。需要发布已接受参数时，在迭代结束后用 `robot.model()` 取得共享只读快照。如果后续还要严格原地更新，须先释放该快照，或在非实时阶段再次分离。若实测首次复制的峰值内存不可接受，再评估把名称和拓扑独立共享，不提前改变控制内核的访存路径。

## 3. 逆动力学回归矩阵

### 3.1 调用与数据布局

```rust
// RobotModel、Robot、FloatingRobot、ModelParameters
fn inertial_parameter_count(&self) -> usize;
fn inertial_parameters(&self, output: &mut [f64]) -> Result<()>;

// Robot
fn inverse_dynamics_regressor(&mut self, q: &[f64], qd: &[f64],
    qdd: &[f64], output: &mut [f64]) -> Result<()>;

// FloatingRobot
fn inverse_dynamics_regressor(&mut self, base: &BaseState,
    q: &[f64], qd: &[f64], qdd: &[f64], output: &mut [f64]) -> Result<()>;

// RobotState、FloatingRobotState
fn inverse_dynamics_regressor(&mut self, qdd: &[f64],
    output: &mut [f64]) -> Result<()>;
```

同一几何、重力和运动状态下，应满足以下关系，误差按浮点容差判断。

```text
inverse_dynamics(..., loads = []) ≈ Y π
inverse_dynamics(..., loads)      ≈ Y π + τ_load
```

回归器不接收 `loads`。外载作用与待辨识惯性无关，按 Dynibo 的阻抗载荷符号约定单独相加。可用同一状态有载和空载两次 RNEA 的差求 `τ_load`。测量包含摩擦、电机惯量或零偏时，上层另建列或校正观测。关节几何、重力、基座运动或样本状态改变后必须重算 `Y`，仅改变质量、质心或惯量时可复用。

令 `L = link_count()`，`J = joint_count()`，`G = generalized_count()`，`P = 10 L`。

- `q, qd, qdd` 各长 J，浮动基座的六维运动由 `BaseState` 提供。Y 是 G 行 P 列，按列主序写入调用方的 `&mut [f64]`，单元地址为 `output[col * G + row]`。
- 行顺序严格沿用 [广义坐标约定](../docs/user-guide/joint-and-generalized-coordinates.zh.md)。固定基座为 J 个活动关节，浮动基座先写世界系、根原点处的三维力矩和三维力，再写 J 个关节。移动关节的行给出力。
- 每个 `link_id_at(i)` 对应列 `10*i..10*i+10`，包含根、零质量连杆和固定关节的子连杆。固定基座的前 10 列恒零，浮动根只贡献前 6 行。固定关节没有自己的行，但其子连杆可影响活动祖先和浮动根。当前质量为零不意味着对应列应当为零。
- 不合并固定关节，不按当前惯量或可辨识性删列。这样模型切换基座模式也能共用同一个 π。上层可按需选列、去掉结构零列、做秩揭示分解。仅含固定关节的固定基座模型允许 G=0、空输出，校验通过后直接返回。

| 模型 | L | J | Y 形状 | 每份 Y 的字节数 |
|---|---:|---:|---:|---:|
| Franka 固定基座 | 9 | 7 | 7 × 90 | 5,040 |
| G1 浮动基座 | 38 | 29 | 35 × 380 | 106,400 |
| test_arm_40 固定基座 | 41 | 40 | 40 × 410 | 131,200 |

建议暴露常量 `INERTIAL_PARAMETERS_PER_LINK = 10`，将每块的字段顺序固定为下表。质心坐标为 c，惯量张量的坐标轴均与 link 坐标系平行。

| 块内索引 | 字段 | 含义 |
|---|---|---|
| 0 | m | 质量，kg |
| 1、2、3 | hx, hy, hz | 一阶矩 h = m c，kg·m |
| 4、5、6、7、8、9 | Ixx, Ixy, Ixz, Iyy, Iyz, Izz | 关于 link 原点的对称惯量 I 的上三角，kg·m²，直接取矩阵元素 |

`I = I_com + m ((cᵀc) E − c cᵀ)`，E 为三维单位矩阵。导出直接读取 [SpatialInertia](../src/spatial/inertia.rs) 的 `mass`、`first_moment` 和 `origin_inertia`。不要从 `link_inertia()` 直接拷贝后六项，该接口返回关于质心的惯量。不要把未约束求解得到的十维块直接当作可提交参数，尤其不能在 m 为零时用 h/m 还原质心。

### 3.2 解析算法

新建 `src/robot/dynamics/inverse_dynamics_regressor.rs`。内部用 `B: BaseKind` 静态区分固定和浮动基座，与 [RNEA](../src/robot/dynamics/inverse_dynamics.rs) 一致。最初使用逐列传播验证公式。当前实现用栈上 `WrenchBlock` 同步传播一个连杆的十列。

**第一步，准备运动量。** 入口验证所有状态长度、有限性和输出长度。P 和 G×P 的乘法使用 `checked_mul`，在模型构建时保证 P 可表示，矩阵长度溢出在调用时返回错误。普通入口使用 `populate_parent_from_child` 写入 `workspace.frames`，快照入口使用 `StateCache.parent_from_child` 和已缓存的 `qd`。两者调用相同的内部递推。

对每个连杆求在自身坐标系表达的角速度 ω、角加速度 α 和**连杆原点经典线加速度减重力** a。若 R 将根坐标映射到世界坐标，则根初值为

```text
ω₀ = Rᵀ ω_world
α₀ = Rᵀ α_world
a₀ = Rᵀ (a_world − g_world)
```

固定基座的运动项为零，保留根旋转和重力。非根连杆按现有 RNEA 向外递推，保留移动关节的 `2ω × (axis · qd)` 项，此处括号表示轴向速度向量。复用 `angular_velocities`、`angular_accelerations`、`origin_accelerations`，不读质心加速度或依赖当前惯性。快照缓存的根系相对速度不能直接当作局部绝对速度使用。

RNEA 与回归器复用强制内联的单关节运动递推 `propagate_motion`，RNEA 主循环无需判断是否求回归矩阵。

**第二步，构建连杆的局部力矩和力。** 将 RNEA 的质心形式展开到连杆原点，局部力矩 n 和力 f 为

```text
n = h × a + I α + ω × (I ω)
f = m a + α × h + ω × (ω × h)
```

由各项的线性系数直接得到十列。令 eᵢ 为坐标轴，Bᵢᵢ = eᵢeᵢᵀ，i ≠ j 时 Bᵢⱼ = eᵢeⱼᵀ + eⱼeᵢᵀ。

| 参数 | n 列 | f 列 |
|---|---|---|
| m | 0 | a |
| hᵢ | eᵢ × a | α × eᵢ + ω × (ω × eᵢ) |
| Iᵢⱼ | Bᵢⱼ α + ω × (Bᵢⱼ ω) | 0 |

非对角分量同时影响两个对称元素，不能漏掉下三角，也不能对角翻倍。通过分量选取实现 B 乘向量，避免构造通用动态矩阵。这里不使用数值差分或逐参数重复运行 RNEA。

**第三步，沿祖先路径投影。** 输出缓冲预填零。每个连杆沿祖先路径只走一次。前四列存储三维力和力矩，后六列仅有力矩。旋转和平移都不会把纯力矩变为力，因此在移动关节及浮动根线性行可以保留后六列的零值。

```text
for link in link_id_at 顺序:
    计算并保留局部运动量，供子连杆使用
    若为固定基座且从根到 link 没有任何活动关节，跳过本块
    N, F = local_block(ω, α, a)   // 3×10 和 3×4
    cur = link
    while cur != root:
        j = incoming_joint_index(cur)
        若 j 有 DOF d:
            转动关节给本块第 B::DOF + d 行写入 axisᵀ N
            移动关节给该行前四列写入 axisᵀ F
        cur = parent_link_indices[j]
        若为固定基座且剩余路径没有活动关节，停止
        R, t = parent_from_child[j] 的旋转矩阵和位移
        F = R F
        N = R N
        N 前四列分别加上 t × F 的对应列
    若为浮动基座，在根原点将 N、F 旋转至世界坐标轴并写入前六行
```

`workspace.ancestor_path` 在固定基座的此次计算中临时充当布尔标记数组。按拓扑顺序覆盖每个关节槽，父节点已知的标记决定是否可提前停止。中间固定关节仍会传递力和力矩。失败后输出不保证有效，下一次调用重新初始化自己读取的所有中间量。

**复杂度。** 设 D 为各连杆深度之和，时间为 O(L + 10D + GP)，包括稠密输出清零及校验。每条经过的边只转换一次旋转矩阵，旋转 14 个三维向量并计算四次力臂叉乘。局部块包含 42 个 f64，共 336 字节。复用现有 O(L) 工作区，额外临时空间 O(1)，矩阵由调用方持有。

### 3.3 Rust 使用示意

```rust
let rows = robot.generalized_count();
let cols = robot.inertial_parameter_count();
let mut pi = vec![0.0; cols];
let mut y = vec![0.0; rows.checked_mul(cols).expect("matrix size")];
robot.inertial_parameters(&mut pi)?;
for (q, qd, qdd) in observations {
    robot.inverse_dynamics_regressor(q, qd, qdd, &mut y)?;
    // 立即筛选行列或写入上层的数据集，下一次调用将覆盖 y
}
```

浮动基座在 q 前传入 `&base`。只有关节力矩观测时，上层可跳过前六行。整批 Y 的缓存策略交给调用方，G1 的 1,000 个样本仅 Y 就约占 106.4 MB。

## 4. 设计阶段的原型验证

在临时副本中添加独立回归内核、标准参数导出和仅供试验的写时复制惯量修改函数。保留原 FK、Jacobian、RNEA、ABA 函数体和数据布局。未实现完整的候选参数类型、几何更新、错误接口、状态快照入口和绑定。以下为方案验证数据，正式实现应重新测量。

- 对 Franka、G1、40 关节链、分支树、混合关节、纯固定模型等共 10 个 URDF，使用 32 组确定性状态，涵盖倾斜基座、非默认重力以及允许浮动的 7 个模型。544 次状态与基座组合中，`Yπ` 对现有空载 RNEA 的最大分量绝对差为 `5.12e-13`。其中 32 次纯固定模型仅验证空输出。预分配输入输出后，组合调用 RNEA 与回归器的堆分配计数为零。
- 单独检查 2,150 个列扰动。逐 link 取参考质量 1、质心 0、原点惯量为单位阵，每次只给一个标准分量加 0.01，再反算质心及质心惯量交给 RNEA。最大 `|Δτ − 0.01 Y[:, k]|` 为 `2.06e-13` 以内。该检查覆盖名义值为零的列，避免单独验证 `Yπ` 掩盖列序错误。
- 在 i9-14900K 逻辑核 4、Rust 1.97.1、release、fat LTO、单代码生成单元下，比较仅调用现有控制 API 的程序。每个模型 128 组姿态，单次进程预热后取 11 组中位数，按旧、新、新、旧交错执行三轮，再对各版本 6 个进程取中位数。正数表示加入实验代码后耗时增加。

| 模型 | FK | Jacobian | RNEA | ABA |
|---|---:|---:|---:|---:|
| Franka 固定 | −1.12% | +0.46% | −0.58% | −1.40% |
| G1 浮动 | +1.08% | +0.41% | −0.48% | +1.29% |

控制程序的 `.text` 从 719,719 增至 719,735 字节，机器码未完全相同。该试验未隔离系统负载，数值变化与运行波动存在重叠。它只衡量新增代码对既有调用的影响，不能推断参数更新或计算 Y 本身的耗时，也不是硬实时上界。

## 5. 实施顺序与验收

| 阶段 | 改动位置 | 验收要点 |
|---|---|---|
| 1. 句柄与模型读取 | `src/model/tree.rs`、`src/robot/{model,topology}.rs`、`src/lib.rs` | 字符串和文件加载的拓扑、关节顺序、数值相同，独立加载的 ID 不互通。固定关节可寻址，现有 DOF 编号不变。 |
| 2. 参数提交 | 新增 `src/robot/parameters.rs`，调整 `src/model/{joint,link}.rs` 与 `src/error.rs` | 比较参数更新与独立重建 URDF 的 FK、雅可比、RNEA、质量矩阵、ABA 和元数据。含固定安装、任意轴、旋转惯性坐标系。检查回滚、恢复、fork 隔离、浮动根约束、重复更新及跨模型拒绝。 |
| 3. 标准参数与回归器 | `src/robot/dynamics/mod.rs`、新增 `inverse_dynamics_regressor.rs`、`src/robot/state.rs` | 比较直接和快照入口、逐列扰动、Yπ、已知外载荷差分、只改变惯量后 Y 不变。覆盖浮动根独立运动、异支零行、纯固定链、零质量、错误长度、非有限值、输出预填 NaN 和错误恢复。 |
| 4. 测试与基准 | `tests/{model_sharing,allocation,state_snapshot}.rs`、新增 `tests/{parameters,inverse_dynamics_regressor}.rs`、`crates/dynibo-bench` | 加入已有生成模型集；在独立参考端以逆动力学验证广义力。跨库比列前显式对齐坐标、惯量顺序及固定关节合并规则。 |
| 5. 发布 | `ci/public-api.txt`、Rust 文档、双语指南及后续绑定 | 新增错误映射到现有类别。输入错误包括错误句柄、作用域、共享冲突，非法模型参数归模型类，计算溢出归数值求解类。C/C++/Python 后续按各自工作区所有权设计增量接口，不能让多个 C workspace 观察到被原地修改的共享模型。 |

### 性能放行条件（建议）

1. **内存**。现有 `Robot`、`FloatingRobot`、`Model`、`Workspace`、`StateCache` 不增加常驻字段或数组，创建和 fork 的分配次数不增加。检查计数与容量，不能只比较 `size_of`。预分配后，原有计算、参数导出、回归器、候选恢复、成功 setter 和严格原地提交均为零堆分配。单独报告首次写时复制的时间与峰值分配。
2. **旧路径**。在相同机器、工具链、编译选项和 CPU 亲和性下做基线与候选的交错比较。沿用 [core 基准](../crates/dynibo-bench/benches/core.rs) 的 Franka、G1、40 关节链，覆盖单项和直接/快照控制循环，补单目标 FK 和单项质量矩阵。建议将单项中位耗时增加 3% 作为复查线。多轮复现且置信区间确认超过该线时，阻止合入并定位访存、内联或代码布局变化。噪声过大时先重测。
3. **新增路径**。分别测参数快照创建、首次分离、单关节与整模型候选的构造及提交、连续 1,000 样本 FK、直接和快照回归矩阵。把每批提交一次与每样本计算分开报告。分别记录矩阵字节数、耗时和分配次数，不把复制成本摊入旧算法。
4. **正确性优先**。按 `abs_error ≤ atol + rtol × scale` 比较，正常量级先采用 `atol=1e-10, rtol=1e-10`，强抵消时记录各列乘积绝对值之和。数值极端输入单独检查可表示性和错误类别。若单位参数列本身溢出，即使名义惯量为零也返回数值错误，禁止静默裁剪。

正式实现每阶段执行 `cargo fmt --all -- --check`、`cargo clippy --workspace --all-targets --locked -- -D warnings`、`cargo test --workspace --all-targets --locked`。性能对照使用 `cargo bench -p dynibo-bench --bench core --locked`，新增独立 benchmark 再覆盖参数与回归器。公开文档、绑定和 ABI 变化分别走仓库既有检查。


## 6. Rust 核心初版实施结果（023970ee）

[参数提交](../src/robot/parameters.rs)与[解析回归器](../src/robot/dynamics/inverse_dynamics_regressor.rs)已实现。RNEA 与回归器共享单关节原点运动递推 `propagate_motion`。首轮普通内联提示下 G1 的 RNEA 中位时间增加 4.72%，检查发现编译器保留了每个关节的函数调用。改为强制内联后重新对照。原有模型、工作区与状态缓存未增加字段。

### 现有接口

在 i9-14900K 逻辑核 4 上用 Rust 1.97.1、release、fat LTO、单代码生成单元运行。同一测试程序分别链接基线及当前核心，128 个确定性姿态，11 组取中位数，旧、新、新、旧交错执行三轮，对每版 6 个进程再取中位数。正数表示耗时增加。

| 模型 | 单目标 FK | Jacobian | 质量矩阵 | RNEA | ABA |
|---|---:|---:|---:|---:|---:|
| Franka 固定 | +0.35% | +0.22% | −1.24% | −0.42% | −0.11% |
| G1 浮动 | −2.22% | −0.47% | −0.37% | +0.39% | +0.60% |
| 40 关节固定链 | −1.82% | −0.43% | +0.12% | −1.12% | +0.38% |

独立运行仓库 `core` 基准，分别取基线和当前版 Criterion 时间估计中值。直接调用组合控制循环分别变化 +1.15%、+1.18%、+0.48%，状态快照控制循环分别变化 +0.24%、+0.16%、+1.46%。该组 21 项中最大增幅是 Franka Jacobian 的 2.64%，低于 3% 复查线。两套测试的输入、链接方式和统计口径不同，不能把差异当成硬实时保证。

### 新增接口

使用 [identification 基准](../crates/dynibo-bench/benches/identification.rs)，单次耗时为 Criterion 时间估计中值。首次分离在已创建的共享实例上计时。原地提交使用已准备好的候选参数，不含 setter。快照回归不含构建状态的时间。

| 模型 | 首次分离 | 原地提交 | 提交一次并执行 1000 次 FK | 回归器 | 快照回归器 |
|---|---:|---:|---:|---:|---:|
| Franka 固定 | 0.455 µs | 40.3 ns | 139.65 µs | 3.41 µs | 3.33 µs |
| G1 浮动 | 2.13 µs | 158.7 ns | 196.31 µs | 25.33 µs | 25.23 µs |
| 40 关节固定链 | 2.16 µs | 187.1 ns | 716.58 µs | 60.92 µs | 60.59 µs |

```bash
for bench in core identification; do
    taskset -c 4 cargo bench -p dynibo-bench --locked --bench "$bench" -- \
        --sample-size 24 --warm-up-time 0.25 --measurement-time 0.5 --nresamples 3000 --noplot
done
```

验证包括 [候选恢复、分离和错误回滚](../tests/parameters.rs)、[逐列扰动与矩阵布局](../tests/inverse_dynamics_regressor.rs)、[计算期零分配](../tests/allocation.rs)及生成模型。另用 Pinocchio 3.9.0 的固定及浮动基座逆动力学核对 Yπ。独立生成的 256 个模型通过重建测试，可用下列命令复现。

```bash
DYNIBO_TEST_RANDOMIZE=1 DYNIBO_TEST_MASTER_SEED=0x1de09b DYNIBO_TEST_CASES=256 \
    cargo test --locked --test generated_conformance generated_regressors
```


## 7. Review 后的性能对照

参数顺序保持 `[m, hx, hy, hz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz]`。新加的 `ModelParameters::inertial_parameters` 直接导出候选 π。几何、重力和运动状态固定时，可复用 Y，无需向机器人提交候选惯量。

### 回归器优化

直接比较 `894f8e89` 和 `93167f4a`，两者共用相同的 [Criterion 测项](../crates/dynibo-bench/benches/identification.rs)，区别仅为回归器优化及其测试。i9-14900K 逻辑核 4，Rust 1.97.1，release、fat LTO、单代码生成单元。按旧、新、新、旧交错执行两轮，每个版本四个进程。下表为各进程 Criterion 时间点估计的中位数，单位 µs。快照不含状态构建。加速倍数为优化前耗时除以优化后耗时。

| 模型 | 直接调用（前 → 后） | 加速 | 快照（前 → 后） | 加速 |
|---|---:|---:|---:|---:|
| Franka 固定 | 3.353 → 1.042 | 3.22× | 3.296 → 0.981 | 3.36× |
| G1 浮动 | 25.314 → 8.996 | 2.81× | 25.089 → 8.697 | 2.88× |
| 40 关节固定链 | 60.907 → 22.875 | 2.66× | 60.487 → 22.668 | 2.67× |

在两个版本各自的检出目录运行以下命令。去掉末尾筛选参数即可测量所有辨识相关操作。

```bash
taskset -c 4 cargo bench --locked -p dynibo-bench --bench identification -- \
  --noplot --sample-size 24 --warm-up-time 0.2 --measurement-time 0.45 \
  --nresamples 4000 inverse_dynamics_regressor
```

### 参数编辑、导出与原有控制路径

同机比较 review 开始前的 `023970ee` 和 `93167f4a`。旧版复制更新后的基准文件并删除尚不存在的候选导出测项。两个版本各执行一遍完整的 `identification` 和 `core` 基准。快照、编辑及原地提交另做交错复测，下表这三列用两版完全相同的基准文件（均移除候选导出测项）。每进程 28 个样本、预热 0.15 秒、计时 0.4 秒，Franka 每版 12 个进程，其他模型每版 4 个进程。原点编辑含恢复候选数组，设置惯性含对称性和特征值检查。以下单位均为 ns，箭头表示旧版到新版，候选导出为新增方法。

| 模型 | 参数快照 | 恢复并编辑原点 | 原地提交 | 设置惯性 | 导出模型 π | 导出候选 π |
|---|---:|---:|---:|---:|---:|---:|
| Franka 固定 | 34.41 → 35.29 | 15.43 → 13.92 | 44.29 → 44.06 | 196.61 → 197.10 | 7.45 → 7.36 | 7.23 |
| G1 浮动 | 103.24 → 108.20 | 55.19 → 57.82 | 171.39 → 162.94 | 239.72 → 241.22 | 27.33 → 26.96 | 31.45 |
| 40 关节固定链 | 112.58 → 109.25 | 64.92 → 64.61 | 183.84 → 180.38 | 60.76 → 61.04 | 29.59 → 29.12 | 29.70 |

纳秒级参数操作对运行条件较敏感。使用相同基准文件时，G1 参数快照和原点编辑中位耗时分别增加 4.81% 和 4.77%（约 5.0 ns 和 2.6 ns）。另一组交错复测只在新版保留候选导出测项，两者分别变化 −0.86% 和 −8.58%。Franka 的原地提交在两组复测中分别变化 −0.52% 和 +9.40%。这些小项无法确认稳定的加速或退化。保留入口归一化校验，模型提交没有增加常驻存储。

同机的 21 项原有 `core` 测项中，最大耗时增幅为 Franka 雅可比的 2.08%。三种模型 RNEA 分别变化 −0.09%、−0.34%、−0.33%。本次测量没有隔离频率和系统调度，结果仅作为本机对照。

优化后再次验证了回归列、固定前缀、纯力矩、分支零行以及快照工作区复用。另用 512 个生成模型核对空载广义力，复现时设置 `DYNIBO_TEST_RANDOMIZE=1 DYNIBO_TEST_MASTER_SEED=0x1de09b DYNIBO_TEST_CASES=512`。Pinocchio 3.9.0 的固定、浮动基座对照及零堆分配测试均通过。
