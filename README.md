# Rime Physics Engine

**Rime** 是一个从零实现的跨平台 3D 刚体物理引擎。核心用 Rust 编写、无任何第三方依赖，对外暴露稳定的 C ABI，并提供 C、C++、Python、Java（JNI，含 Android）与 Lua 绑定。全部计算使用国际单位制（米 / 千克 / 秒 / 牛顿），以真实刚体动力学与库仑接触力学为基础，单线程确定性运行。

- 版本：`0.9.0`
- 许可证：MIT
- 核心动态库体积：约 **400 KB**（Linux x86_64，`-O3 + LTO + strip`）；Android arm64-v8a 的 JNI 库约 **1.16 MB**
- Rust 核心 0 个第三方 crate，`cargo build --release` 约 1 秒；63 项物理回归 / 新算法 / 物理定律 / 查询与过滤 / 真实世界物理 / 动作优化与新增定律测试全部通过
- 多语言绑定全量同步：Rust API、C ABI（140 个导出函数）、C++ RAII、Python `ctypes`、Java/JNI（含 Android）、Lua 5.4

---

## 1. 特性

| 模块 | 实现 |
| --- | --- |
| 刚体 | 球体 `Sphere`、长方体 `Box`；动态 / 静态 / 运动学（Kinematic）三类刚体 |
| 动力学 | 半隐式（辛）欧拉积分、重力、外力 / 力矩、线 / 角阻尼、世界空间惯量张量 |
| 碰撞检测 | 球-球；球-盒（面区域与 Voronoi 区域最近点）；盒-盒（15 轴 SAT + 参考面/入射面 Sutherland–Hodgman 裁剪 + 棱-棱最近点） |
| 连续碰撞检测（CCD） | 扫掠球对球体（解析二次方程）与旋转盒体（局部 SDF + 膨胀 AABB slab + 固定次数粗扫/二分）；按首次 TOI 递归切分子步，高速小球不穿透薄壁 |
| 宽相 | 沿 X 轴的 Sweep-and-Prune（按 AABB 最小 x 排序后扫描，确定性顺序），O(n log n + k) |
| 约束求解 | 顺序冲量（Sequential Impulses）求解法向与双切向库仑摩擦；静 / 动摩擦分离与滚动阻力；恢复系数偏置；分裂冲量（Split Impulse）位置修正；热启动（Warm Starting，按法线 + 接触质心匹配上一子步冲量），可在运行时通过 C ABI / 各语言绑定开关 |
| 关节 | 距离关节（刚性与柔度 + 阻尼、锚点局部坐标、warm starting、Baumgarte 稳定）；弹簧-阻尼关节（胡克定律 + 三次非线性硬化 + 粘性阻尼 + 断裂距离）；删除刚体自动失效相关关节 |
| 休眠 | 速度阈值 + 时间阈值自动休眠，动态 / 运动学刚体接触唤醒；关闭休眠时立即唤醒全部休眠刚体 |
| 物理定律 | 万有引力（N 体平方反比）、库仑力与洛伦兹力、二次空气阻力、阿基米德浮力；距离关节柔度提供胡克弹性；默认全部关闭，旧场景行为不变 |
| 真实世界物理（0.7.0） | 12 种真实材料预设；Stribeck 摩擦曲线与塑性冲击恢复阈值；风场、空气粘滞、指数大气密度、Stokes 阻力、马格努斯效应；流体流动 / 粘滞 / 附加质量；旋转参考系科里奥利力与离心力；固定子步；全部默认关闭或为 0，旧场景行为完全不变 |
| 动作优化与 5 个新定律（0.8.0） | CFL 自适应子步；解析粘性积分与隐式二次阻力稳定；欧拉刚体旋转方程与角动量守恒（RK4 姿态积分）；伯努利压差升力；理想气体状态方程温度修正空气密度；牛顿冷却定律与斯特藩-玻尔兹曼热辐射；动能感知休眠、速度上限与非有限值守卫；全部默认关闭或为 0，旧场景行为完全不变 |
| 胶囊体与刚性关节（0.9.0） | `Shape::Capsule`（精确体积/惯量解析，全对窄相：球/盒/胶囊互碰、射线/点查询/CCD 扫掠目标端）；`FixedJoint`（三点锚点 + 连续四元数误差角修正锁定相对位姿）与 `BallSocketJoint`（锚点对齐自由旋转）；多命中 `raycast_all`、精确 `overlap_sphere` / `overlap_aabb`；碰撞事件 begin/end 流（`EventInfo`）；世界快照 `snapshot/restore`（含热启动缓存与 SAP 顺序，恢复后逐位继续模拟）；时间相干增量 SAP 宽相、热启动二分匹配、CCD 扫掠 AABB 预筛、场力距离截断、`dt` 钳制诊断、每子步位置/旋转校正限幅；FFI 关键入口 `catch_unwind` 守卫与 `rime_abi_version()`；多平台 CI 与随机压力测试 |
| 事件 | 每个子步记录“新接触对”事件（法向 / 切向冲量、接触点、法线）；步末提供接触快照 |
| 空间查询（0.6.0） | 射线投射（raycast，球解析 + 盒 slab，返回命中体 / 距离 / 点 / 表面外法线）、点查询（有符号距离，外部为正内部为负）；起点位于体内时 t=0、法线朝外 |
| 传感器与过滤（0.6.0） | 传感器刚体（sensor，只报接触事件不产生碰撞响应）；碰撞过滤（group / mask 双向掩码，默认全通过）；`rime_body_get_aabb` 查询世界空间包围盒 |
| 材质 | 12 种材料预设一键套用；逐刚体 `friction`、`static_friction`、`rolling_friction`、`restitution_threshold`、`restitution_decay`、`stribeck_velocity`、`magnus_factor`、`ccd_enabled`、`restitution`、`linear/angular damping`、`gravity_scale` |
| 内存 | 槽位池 + 句柄代数（generation）防悬空句柄；稳态运行无堆分配；`memory_usage()` 可查询 |
| 平台 | Linux / macOS / Windows（Rust 支持的目标）；Android（NDK 交叉编译，已产出 arm64-v8a / x86_64） |
| 多语言 | C（`rime.h`）、C++（`rime.hpp`，RAII）、Python（`ctypes`）、Java / Android（JNI）、Lua 5.4（C 模块） |

---

## 2. 目录结构

```
rime-physics-engine/
├── Cargo.toml
├── Makefile
├── LICENSE
├── README.md
├── src/
│   ├── math.rs       Vec3 / Mat3 / Quat
│   ├── shape.rs      Shape 与体积、转动惯量
│   ├── material.rs   12 种真实材料预设与几何投影（0.7.0）
│   ├── body.rs       刚体状态与变换
│   ├── collide.rs    窄相：球-球 / 球-盒 / 盒-盒 SAT + 裁剪
│   ├── ccd.rs        连续碰撞检测：扫掠球对球 / 旋转盒
│   ├── joint.rs      距离关节约束
│   ├── spring.rs     弹簧-阻尼关节（0.7.0）
│   ├── optimizer.rs  移动实体动作优化：CFL 子步、解析阻力积分、角动量积分（0.8.0）
│   ├── snapshot.rs   世界快照序列化/恢复：刚体/关节/弹簧/参数/热启动缓存（0.9.0）
│   ├── thermal.rs    牛顿冷却、斯特藩-玻尔兹曼辐射与理想气体密度（0.8.0）
│   ├── world.rs      世界、宽相、求解器、休眠、事件、真实物理场
│   ├── ffi.rs        C ABI 导出（140 个函数）
│   └── lib.rs
├── include/
│   ├── rime.h        C 头文件（唯一 ABI 契约）
│   └── rime.hpp      C++ RAII 封装（header-only）
├── bindings/
│   ├── python/rime.py, example_bounce.py
│   ├── java/src/com/rime/physics/{RimeNative,RimeWorld,RimeContact,RimeJoint,RimeSpringInfo}.java
│   ├── java/native/rime_jni.cpp
│   ├── java/test/RimeDemo.java
│   └── lua/rime_lua.c, example_bounce.lua
├── examples/
│   ├── c/bounce.c, bench.c
│   └── cpp/demo.cpp
├── tests/physics.rs, algorithms.rs, laws.rs, features.rs, realism.rs, optimization.rs
└── Makefile
```

---

## 3. 物理模型

所有公式均在 `src/` 中实现，代码不含注释，此处为唯一说明。

### 3.1 积分器

时间步被自动切分为不超过 `1/120 s` 的子步（`World::max_substeps = 8`，`max_substep_dt = 1/120`）；0.7.0 起可通过 `fixed_substeps`（默认 0）指定最少子步数，子步数 `n = max(ceil(dt / (1/120)) 钳制到 [1, 8], fixed_substeps, 1)`，用于在高刚度弹簧等刚性场景下稳定积分。0.8.0 起开启 `motion_optimization_enabled` 后按 CFL 稳定性条件进一步自适应增加子步数：对每个动态刚体估算 `linear = |v|·dt / (0.35·r)` 与 `angular = |ω|·dt / 0.25`（`r` 为球半径或盒半对角线），取 `demand = max(1, max_i(linear, angular))`，最终 `n = max(base, fixed_substeps, ceil(demand))`，上限 `min(max(max_substeps, fixed_substeps, 32), 128)`，保证单个子步位移小于特征半径的 35%、转角小于 0.25 rad，避免高速穿透与接触抖动。每个子步依次执行：热学更新 → 外力积分 → 宽相 → 窄相 → 约束准备 → 热启动 → 速度求解 → 位置求解 → 事件记录 → 缓存写入 → 位置积分 → 运动状态守卫与休眠更新。

- 线速度：`v ← (v + (g · gravity_scale + F / m) Δt) / (1 + Δt · c_linear)`
- 角速度：`ω ← (ω + I_w⁻¹ τ Δt) / (1 + Δt · c_angular)`，其中世界空间逆惯量 `I_w⁻¹ = R I_local⁻¹ Rᵀ`
- 位置：`x ← x + (v + v_pseudo) Δt`；姿态：`q ← normalize(q + ½ Δt · (0, ω + ω_pseudo) ⊗ q)`
- 惯量：球 `I = 2/5 m r²`；长方体 `I_xx = m/3 (h_y² + h_z²)`，其余轮换
- 质量：`m = density × volume`；动态刚体要求 `density > 0` 且有限（非法输入由 `add_sphere` / `add_box` 返回 0 拒绝），静态 / 运动学刚体 `1/m = 0`

### 3.2 接触与求解

- 接触有效质量：`k_n = 1/m_A + 1/m_B + (r_A × n)·I_A⁻¹(r_A × n) + (r_B × n)·I_B⁻¹(r_B × n)`
- 法向冲量：`Δj_n = (b_rest − v_n) / k_n`，累计冲量钳制为 `j_n ≥ 0`
- 恢复速度阈值：初始接近速度 `< −1 m/s` 时 `b_rest = −e · v_n⁰`，否则为 0（低速接触不反弹，避免抖动）
- 恢复系数混合：`e = max(e_A, e_B)`；摩擦系数混合：`μ = √(μ_A μ_B)`
- 库仑摩擦：沿两条正交切向分别求解，累计切向冲量钳制在 `[−μ j_n, +μ j_n]`
- 位置修正使用**分裂冲量**：伪速度 `v_pseudo`、`ω_pseudo` 只参与位置积分，不向真实速度注入能量；`b_pos = min(β · max(pen − slop, 0) / Δt, 2.5 m/s)`，`β = 0.2`，`slop = 0.002 m`
- 迭代次数：速度 10 次、位置 4 次（可通过 `rime_world_set_solver` 调整）
- 热启动：每子步结束缓存每个流形的法线方向、法线冲量与双切向冲量；下一子步按刚体对（body index）与法线方向（`n_prev·n > 0.9`）、接触点质心与尺度匹配旧流形，并逐个接触点按 `ra` 就近匹配，将上一子步冲量预施加到刚体作为求解初值；接近速度 `< −1 m/s` 时丢弃旧冲量（避免首次撞入被旧冲量放大）。可通过 `World::warm_start_enabled` 或 `rime_world_set_warm_start_enabled` 运行时关闭。8 层盒堆叠在 5 s 后顶点高度 7.48（关闭热启动会坍塌至 0.50 并漂移 6.85）
- 休眠：线速度 `< 0.05 m/s` 且角速度 `< 0.1 rad/s` 持续 `0.5 s` 后休眠；被清醒的动态刚体或运动的运动学刚体接触时唤醒；`rime_body_set_velocity` / `apply_impulse` 等写入操作也会唤醒；`rime_world_set_sleep_enabled(w, 0)` 关闭休眠时立即唤醒全部休眠中的动态刚体，避免其永久冻结
- 步内无堆分配：所有接触流形、事件、接触快照使用复用的 `Vec` 缓冲

### 3.3 事件与接触快照

- `events`：某子步内产生 **正法向冲量且上一子步不存在** 的刚体对记为一次 `begin` 事件，包含该子步累计的法向冲量、切向冲量模长、法线与加权接触点。一次 `world_step` 内多个子步的事件会累积在 `events` 中。
- `contacts`：`world_step` 结束后最后子步的仍接触流形，包含最大穿透深度、累计冲量与加权接触点。
- 事件 / 快照中的 `body_a`、`body_b` 为稳定句柄；法线方向为 **由 A 指向 B**。

### 3.4 坐标与单位

右手坐标系，Y 轴向上，SI 单位。四元数按 `(w, x, y, z)` 顺序传递，内部自动归一化。角度单位为弧度。

### 3.5 连续碰撞检测（CCD）

仅对 `ccd_enabled = true` 的动态球体启用（默认关闭，旧行为完全不变）。在每个子步求解前，对球体在整个子步位移 `Δx = v·h` 上扫掠所有其它刚体，求最早接触时间 TOI：

- 球-球：解析二次方程 `|p + t·Δx|² = (r_A + r_B)²`，取 `[0, 1]` 内最小根。
- 球-旋转盒：将起点与位移用 `q⁻¹` 转入盒体局部坐标，以盒体 SDF 减球半径定义符号距离 `f(t)`；先由膨胀 AABB slab 求进入下界，再以固定 32 段粗扫 + 18 次二分定位首次变号点，法线由盒体外法线转回世界坐标。固定迭代次数保证确定性。
- 找到 `t ∈ (0, 1)` 时把子步按 `t·h` 切分：先积分到略越过 TOI 处建立接触流形并求解碰撞，再以剩余时间递归（深度上限 4）继续推进。

`dt = 1/60 s`、球速 200 m/s 撞 0.2 m 薄墙时，离散检测直接隧穿至 `x > 0.5`，开启 CCD 后停在 `x < -0.15` 并以 `vx < 0` 反弹，同时发出接触事件。

### 3.6 静 / 动摩擦分离与滚动阻力

逐刚体新增 `static_friction`（默认 0，退化为旧库仑摩擦）与 `rolling_friction`（默认 0，即滚动阻力系数 Crr）：

- 接触面静摩擦系数仅在一方显式设置时生效：`μ_s = √(μ_sA · μ_sB)`（未设置方用其动摩擦系数），并保证 `μ_s ≥ μ_d`，其中 `μ_d = √(μ_A μ_B)`。
- 切向冲量求解时，若累计冲量 `|j_t + Δj_t| ≤ μ_s j_n`，静摩擦可完全锁住低速滑移；超过上限则降级为动摩擦上限 `μ_d j_n`。
- 滚动阻力按经典法向力前移模型：接触法向冲量作用线沿滚动方向前移 `c = Crr · r`，产生阻碍滚动的角冲量 `ΔL = (t̂ · c) × (n · j_n)`，并按当前角速度模长限幅防止反转。纯滚动时接触点相对速度为零，滚动方向由两体质心相对切向速度判定。等效减速度 `≈ Crr · g`，长时间滚动自然减速至静止。

### 3.7 距离关节约束

`DistanceJoint` 约束两个刚体局部锚点 `local_a`、`local_b` 之间的世界距离 `length`，支持刚性（`compliance = 0`）与弹性（柔度 `compliance > 0`）+ 阻尼 `damping`：

- 有效质量倒数 `k = 1/m_A + 1/m_B + (r_A×n)·I_A⁻¹(r_A×n) + (r_B×n)·I_B⁻¹(r_B×n)`，柔度松弛 `soft = compliance / h²`，求解质量 `mass = 1/(k + soft)`。
- 速度偏置 `bias = clamp(-(β/h)(dist − length) − damping·v_n, −2/h, 2/h)`，`β = 0.2`；顺序冲量增量 `Δλ = (bias − v_n − soft·λ)·mass`，累计冲量 `λ` 跨子步 warm starting。
- 刚性时 `soft = 0` 退化为 Baumgarte 距离约束；弹性时 `λ` 松弛允许外力拉伸，平衡伸长与关节力成正比。删除任一刚体时自动失效相关关节。

### 3.8 经典物理定律套件（0.5.0）

所有新增定律默认关闭（开关为 false、流体密度 0、刚体电荷 / 阻力系数 0），不改变既有场景结果；开启后在 `integrate_forces` 中按固定刚体顺序累加到 `force`，保持单线程确定性。

- **牛顿万有引力**：任意两动态刚体间 `F = G·m₁·m₂ / r²`，`G = 6.67430×10⁻¹¹ N·m²/kg²`，方向沿质心连线、作用力与反作用力等大反向；`r²` 下限 `0.01 m²` 防奇点。由 `rime_world_set_newtonian_gravity_enabled` 开启。
- **库仑定律**：带电动态刚体间 `F = k·q₁·q₂ / r²`，`k = 8.9875517923×10⁹ N·m²/C²`，同号相斥、异号相吸；由 `rime_world_set_electromagnetic_enabled` 开启，刚体电荷由 `rime_body_set_charge` 设置。
- **洛伦兹力**：磁场中运动电荷 `F = q·(v × B)`，均匀磁场由 `rime_world_set_magnetic_field` 设置；与库仑力共用电磁开关。
- **牛顿二次阻力**：`F = −½·ρ_air·C_d·A·|v|·v`，`ρ_air` 默认 `1.225 kg/m³`（`rime_world_set_air_density`），逐刚体 `C_d` 与 `A` 由 `rime_body_set_drag` 设置。
- **阿基米德浮力**：`F = −ρ_fluid·V_sub·g`，方向与重力相反；球体按球冠体积精确计算浸没体积，盒体按 AABB 竖直浸没比例计算；`rime_world_set_fluid(density, level)` 设置流体密度与液面高度。
- **胡克定律**：距离关节的 `compliance` 柔度（3.7）提供 `F ∝ Δx` 的弹性恢复；`compliance = 0` 为刚性约束。
- **守恒律**：万有引力 / 库仑力成对施加保证总动量守恒；`tests/laws.rs` 对平方反比、第三定律、洛伦兹力、阻力、浮力（含半浸球冠）逐项断言。

### 3.9 真实世界物理套件（0.7.0）

所有新增参数保持向后兼容：世界开关默认关闭、强度与速度阈值默认 0、刚体 `material = Custom (0)`，既有场景无需修改即可复现 0.6.0 的结果。

- **真实材料库**（`src/material.rs`）：12 种预设 `Steel / Aluminum / Rubber / Wood / Glass / Ice / Concrete / Plastic / Leather / TennisBall / BowlingBall / Cork`。`apply_to_body` 按材料密度与形状体积重算质量与惯量，并按几何投影设置迎风面积 `A`，一次写回密度、摩擦、静摩擦、滚动阻力、恢复系数、塑性阈值、恢复衰减、Stribeck 速度、阻力系数与马格努斯因子。
- **塑性冲击与速度相关恢复**：低速撞击（`|v_n| ≤ restitution_threshold`）完全不反弹（塑性形变吸能）；超过阈值后按 `e_eff = e / (1 + restitution_decay · (|v_n| − threshold))` 衰减，高速撞击不再像理想弹性球。
- **Stribeck 摩擦曲线**：切向摩擦上限由 `μ(v_t) = μ_d + (μ_s − μ_d)·exp(−(v_t / v_s)²)` 给出（`v_s = stribeck_velocity`），低速粘滑阻力更大、高速更滑，模拟边界润滑与真实起停。
- **风场与空气粘滞**：世界风场 `wind` 改变相对气流速度 `v_air = v − wind`；Stokes 线性粘滞阻力 `F = −6πηr·v_air`、自旋粘滞阻尼 `τ = −8πηr³·ω`；开启 `atmosphere_enabled` 后空气密度按指数大气 `ρ(y) = ρ₀·exp(−max(y,0)/8500)` 随高度衰减。
- **马格努斯效应**：旋转体在气流中受横向升力 `F = C_M · magnus_factor · ρ_air · A · r · (ω × v_air)`，可通过 `magnus_enabled` / `magnus_coefficient` 与逐刚体 `magnus_factor` 控制，用于弧线球、旋转弹丸等真实轨迹。
- **流体真实化**：`fluid_flow` 引入流体流速，`fluid_viscosity` 引入流体粘滞阻力；可选 `added_mass_enabled` 计入浸没排开流体带来的附加质量 `½·ρ_fluid·V_sub`（默认关闭以保持阿基米德浮力定律向后兼容）。
- **旋转参考系**：`frame_omega` 与 `frame_origin` 定义匀速旋转参考系，自动施加科里奥利力 `F = −2m·(ω × v)` 与离心力 `F = −m·(ω × (ω × r))`，可模拟地球自转等效应。
- **弹簧-阻尼关节**（`src/spring.rs`）：`SpringJoint` 按胡克定律 + 三次非线性硬化 + 粘性阻尼施力 `F = k·(d − L) + hardening·(d − L)³ + c·v_n`，超过 `break_distance` 自动断裂；与固定子步配合可稳定仿真高刚度弹簧。
- **固定子步**：`set_fixed_substeps(n)` 保证每步至少切分为 `n` 个子步，避免刚性关节在单帧大 `dt` 下发散。

`tests/realism.rs` 对马格努斯曲线、风场与自旋阻尼、指数大气、流体流动/粘滞/附加质量、塑性恢复、Stribeck 曲线、弹簧振荡/阻尼/断裂、材料预设、旋转参考系偏转与固定子步稳定性逐项断言（10 项）。

### 3.10 移动实体动作优化与 5 个新增物理定律（0.8.0）

所有策略默认关闭或强度为 0，0.7.1 场景行为与测试结果完全不变；开启后仅改变数值求解精度与物理真实度，不引入非物理的动画补偿。

**动作优化器**（`src/optimizer.rs`）：依据牛顿第二定律、动量-冲量定理、CFL 稳定性条件与能量守恒，对运动中刚体做自适应求解调整。

- **CFL 自适应子步**：按 3.1 的公式根据速度、角速度与特征半径增加子步，保证高速运动不穿透、接触法向不跳变。
- **解析粘性积分**：对 `dv/dt = a − k·v` 采用精确解 `v(t+h) = a/k + (v − a/k)·e^{−k h}`（统一按有效质量归一化的线 / 角粘性阻力系数 `k_linear`、`k_angular`），任意步长都不会越过终端速度。
- **二次阻力隐式稳定**：对 `F_d = −½ρ C_d A |v| v` 施加隐式阻尼因子 `1 / (1 + h·k_quad·|v|)`，避免大 `dt` 下显式过冲与振荡。
- **动能感知休眠**：`E_k = ½ m |v|² + ½ ωᵀ I_w ω`，结合外力功率判断休眠，避免完全静止但带有微小漂移的刚体反复唤醒。
- **数值守卫**：非有限速度 / 角速度归零，`max_speed > 0` 时按动量方向等比缩放线速度上限，杜绝 NaN 与爆炸。

**5 个新增物理定律**：

1. **欧拉刚体旋转方程与角动量守恒**（`gyroscopic_enabled`）：`Iα + ω × (Iω) = τ`，直接按角动量定理积分 `L(t+h) = L + τh`，用 RK4 姿态积分 `q̇ = ½(0, ω) ⊗ q` 推进姿态，再由 `ω = I_w⁻¹ L` 反解角速度；非对称惯量体在无外力矩时自由进动且 `|L|` 守恒。
2. **伯努利原理**（`bernoulli_enabled` + `flow_gradient`）：`p + ½ρ|v_rel|² = const` ⇒ `F = ½·ρ_eff·V·∇|v_rel|²`，其中 `ρ_eff·V = ρ_air·V + ρ_fluid·V_sub`；可模拟压差升力与流场加速区吸力。
3. **理想气体状态方程**（`gas_temperature`）：`p = ρ R_s T`，等压条件下 `ρ(T) = ρ_ref·T_ref/T`（`T_ref = 288.15 K`），温度修正空气密度并联动 Stokes 阻力、二次阻力、马格努斯升力与大气高度衰减。
4. **牛顿冷却定律**（`thermal_enabled` + 刚体 `temperature / heat_capacity / heat_transfer`）：`Q̇_conv = hA(T − T_env)`，解析解 `T(t+h) = T_env + (T − T_env)·e^{−hA·h/(m·c)}`，其中 `A` 为球 `4πr²` 或盒 `8(h_x h_y + h_y h_z + h_z h_x)`。
5. **斯特藩-玻尔兹曼热辐射定律**（`radiation_enabled` + 刚体 `emissivity`）：`P_rad = εσA(T⁴ − T_env⁴)`，`σ = 5.670374419×10⁻⁸ W·m⁻²·K⁻⁴`，半隐式限幅避免大步长过冲；与牛顿冷却共用热容 `m·c` 求解温度演化。

`tests/optimization.rs` 对上述 5 个定律与动作优化器逐项断言（10 项，含角动量守恒与自由进动、伯努利升力、理想气体温度-阻力联动、冷却指数衰减、`T⁴` 辐射、CFL 子步自适应、终端速度不过冲、高速防隧穿、非有限 / 限速守卫及组合场景稳定性）。

---

### 3.11 胶囊体、刚性关节与场景查询（0.9.0）

- **胶囊体**：`Shape::Capsule { radius, half_height }` 沿刚体局部 Y 轴，体积 `πr²·2h + 4/3·πr³`，惯量按圆柱段 + 两半球并联移轴精确合成；窄相覆盖球-胶囊（段最近点）、胶囊-胶囊（段-段最近点）、盒-胶囊（段到盒的三分搜索最近点，凸距离函数 24 次固定迭代保证确定性），射线/点查询/浸没体积/迎风面积/表面积同步支持；CCD 目标端支持胶囊扫掠（SDF 采样 + 二分，与盒一致）。
- **刚性关节**：`FixedJoint` 以 3 组点对锚点约束 + 连续四元数误差角速度修正锁定相对位姿（创建时记录 `ref_rel = qa⁻¹qb`）；`BallSocketJoint` 单锚点对齐、允许自由旋转。两者均使用顺序冲量 + Baumgarte 稳定，位置/旋转校正限幅在每子步 0.2 m / 0.15 rad，防止病态初始误差引发爆炸；误差表示采用 `2·sign(w)·v(q_err)` 的连续向量（避开轴角在 ±π 的不稳定区）。
- **场景查询**：`raycast_all`（全命中、按距离升序）、`overlap_sphere`（形状 SDF ≤ r 的精确判定）、`overlap_aabb`（宽相级）；传感器事件升级为 begin/end 双事件流 `EventInfo`（end 只带刚体对），接触保持判定去除位置校正过冲导致的单帧抖动 spam。
- **快照序列化**：`World::snapshot() -> Vec<u8>` / `restore(&data) -> bool`，编码全部刚体（含自定义参数位级状态）、距离/刚性/弹簧关节、世界参数、热启动接触缓存与 SAP 有序索引；restore 校验魔数与格式、失败不破坏现有世界，恢复后与源世界逐位一致地继续模拟（网络回滚与回放的确定性基石）。
- **性能与鲁棒性**：宽相改为时间相干增量 SAP（插入排序 + 逆序回退），热启动匹配按刚体对排序后二分查找（O(M²) → O(log M)），CCD 增加扫掠 AABB 预筛，牛顿引力/库仑力支持 `field_cutoff` 距离截断；`dt` 钳制通过 `last_step_dt_clamped / last_step_dt` 显式暴露；通用非有限速度守卫与 setter 防御（NaN/Inf 注入被拦截）；FFI 关键入口 `catch_unwind` 守卫、`rime_abi_version()`，C ABI 版本承诺 `0.9.x = 9`。

## 4. 性能与内存（实测）

环境：x86_64 Linux 容器，单线程，`rustc 1.99.1`，`opt-level=3`、`lto=true`、`codegen-units=1`。场景：球 + 随机朝向盒子自由落体到地面，`dt = 1/60 s`，取 600 / 300 / 120 步平均。运行 `make bench` 可复现（单次运行存在 ±10% 波动，下表取典型值）。

| 动态刚体数 | 接触数 | 平均耗时 / 步 | 实时倍率 | 内存占用 |
| --- | --- | --- | --- | --- |
| 60（40 球 + 20 盒） | 21 | 0.229 ms | ≈ 73× | 67 KB |
| 300（200 球 + 100 盒） | 268 | 1.173 ms | ≈ 14× | 360 KB |
| 800（600 球 + 200 盒） | 837 | 1.854 ms | ≈ 9× | 743 KB |

内存为 `rime_world_memory_usage()` 返回值：世界本身约 3.3 KB（含 2 个刚体时），随实体增长约 **0.85 KB / 刚体**（容量按倍增策略增长，`world` / `bodies` / `joints` / `pairs` / `manifolds` / `events` 缓冲全算在内）。CCD / 滚动阻力 / 静摩擦 / 关节默认关闭，未启用时仅在原循环上增加一次布尔判断。

回归测试（`cargo test --release`，**92 项**，约 0.5 s）：

- 自由落体速度 / 位移与解析解误差 < 0.02
- 恢复系数 0.9 的下落反弹顶点高度与理论值偏差 < 0.2 m
- `e = 1` 多次弹跳保持能量（各次顶点高度误差 < 8%）
- 滑动球在库仑摩擦下进入纯滚动：`v → 5/7 v₀`，`ω_z = −v/r`（误差 < 0.35 m/s）
- 三层盒子堆叠稳定，3 秒后无倒塌 / 漂移
- 30° 无摩擦斜面滑块加速度 `≈ g sin30°`，法向速度分量 < 0.15 m/s
- 25° 斜面静摩擦（μ = 0.9）下盒子 2 秒位移 < 0.06 m
- 休眠 / 唤醒、句柄销毁与槽位复用、60 体随机堆叠压力测试无 NaN / 无穿地
- 热启动稳定性：8 层盒堆叠 5 s 后保持直立（关闭热启动会坍塌），且 `warm_start_enabled = false` 可正常关闭热启动
- 密度校验：动态刚体 `density ≤ 0` 或非有限时 `add_sphere` / `add_box` 返回 0 拒绝创建
- 新算法 7 项（`tests/algorithms.rs`）：高速 CCD 防薄壁隧穿（含旋转盒体）、滚动阻力耗散、静摩擦锁止低速滑动、刚性 / 柔度距离关节与删除失效、C ABI 休眠 / 热启动开关往返与版本字符串一致、以及 180 步组合场景逐位确定性
- 运行时开关 2 项：关闭休眠立即唤醒已休眠刚体并保持唤醒；通过 `set_warm_start_enabled(false)` 关闭热启动后 8 层盒堆叠坍塌
- 物理定律 6 项（`tests/laws.rs`）：万有引力平方反比与牛顿第三定律（总动量守恒）、库仑力同斥异吸、洛伦兹力 `q v × B`、二次空气阻力、阿基米德浮力（全浸 / 半浸球体与中性浮力）
- 查询与过滤 13 项（`tests/features.rs`，0.6.0）：`step()` 后 AABB 立即刷新、删除刚体清空旧接触记录（槽位复用后重新触发 begin-contact）、传感器刚体穿透不阻挡且恰触发一次事件、碰撞过滤穿透与恢复、raycast 命中球 / 旋转盒 / 最大距离 / 未命中 / 体内起点 / 非单位方向、点查询最近体与体内负距离、CCD 薄壁回归、CCD + 关节全程无 NaN、新字段默认值
- 真实世界物理 10 项（`tests/realism.rs`，0.7.0）：马格努斯效应弧线、风场与空气粘滞、指数大气高度衰减、流体流动/粘滞/附加质量、塑性恢复阈值与高速衰减、Stribeck 低速阻力、弹簧振荡/阻尼/断裂、12 种材料预设、旋转参考系科里奥利偏转、固定子步稳定高刚度弹簧
- 动作优化与新增定律 10 项（`tests/optimization.rs`，0.8.0）：欧拉角动量守恒与自由进动、伯努利压差升力、理想气体温度修正空气密度与阻力、牛顿冷却指数衰减、斯特藩-玻尔兹曼 `T⁴` 辐射、CFL 自适应子步、终端速度不过冲、高速防隧穿、非有限值与速度上限守卫、组合场景稳定性
- 多语言示例回归（`make test` + `make lua`）：Rust 92 项 + C（含 `capsule_demo`）/ C++ / Python / Java(JNI) / Lua 五套示例全部通过，各语言输出中 `version=0.9.0` 且真实物理字段（风场、马格努斯、固定子步、网球材料、弹簧力、动作优化、欧拉旋转、伯努利、理想气体、冷却与辐射）一致，并逐一验证 0.9.0 新能力（胶囊体、固定/球窝关节、多命中射线、重叠查询、快照恢复、ABI 版本）

---

## 5. 构建

依赖：Rust（stable，edition 2021）。各语言绑定额外需要对应的编译器 / 运行时。

```bash
cargo build --release          # 生成 target/release/librime.{so,dylib,dll,a}
make core                      # 并把动态库复制到 build/lib/
make test-rust                 # cargo test --release
make c cpp                     # 编译 C / C++ 示例到 build/bin/
make python                    # 运行 Python 示例
make java                      # 编译 JNI 并运行 Java 示例
make lua LUA_INC=/usr/include/lua5.4 LUA_BIN=lua
make bench                     # 性能基准
```

> 单文件绑定与示例均通过 `../build/lib` 相对 rpath 找到引擎库；`make core` 会把 `librime.so` 放到 `build/lib/`。

### 5.1 Android 交叉编译

需要 Android NDK r26（Linux 主机，API 24+）。Rust 侧先安装目标：

```bash
rustup target add aarch64-linux-android x86_64-linux-android
export ANDROID_NDK_HOME=/path/to/android-ndk
make android
# 产物：build/android/arm64-v8a/librime_jni.so
#       build/android/x86_64/librime_jni.so
```

`Makefile` 中会使用 `$ANDROID_NDK_HOME/toolchains/llvm/prebuilt/linux-x86_64/bin/*-clang(++)`（API 24），将 Rust 静态库与 `bindings/java/native/rime_jni.cpp` 静态链接为单个 JNI 动态库，并以 `-static-libstdc++` 静态链接 libc++。产物只依赖系统库 `libc.so / libm.so / libdl.so / liblog.so`，**不需要**额外打包 `libc++_shared.so`。也可直接使用 Rust 产出的 `librime.so`（约 400 KB）作为 Android 的 `lib/arm64-v8a/librime.so`，独立部署。

---

## 6. 使用方法

### 6.1 C

```c
#include "rime.h"
#include <stdio.h>

int main(void) {
    RimeWorld* w = rime_world_create();
    rime_world_set_sleep_enabled(w, 0);

    uint32_t floor = rime_world_add_box(w, 50, 0.5f, 50, 1000,
                                        0, -0.5f, 0, 1, 0, 0, 0, RIME_STATIC);
    rime_body_set_restitution(w, floor, 0.0f);

    uint32_t ball = rime_world_add_sphere(w, 0.5f, 1000, 0, 4, 0, RIME_DYNAMIC);
    rime_body_set_restitution(w, ball, 0.9f);
    rime_body_set_linear_damping(w, ball, 0.0f);
    rime_body_set_angular_damping(w, ball, 0.0f);

    for (int i = 0; i < 600; i++) {
        rime_world_step(w, 1.0f / 240.0f);
        for (uint32_t e = 0; e < rime_world_event_count(w); e++) {
            RimeContact c;
            rime_world_get_event(w, e, &c);
            printf("impact: a=%u b=%u jn=%.3f at (%.2f, %.2f, %.2f)\n",
                   c.body_a, c.body_b, c.normal_impulse, c.px, c.py, c.pz);
        }
    }

    float p[3], v[3];
    rime_body_get_position(w, ball, p);
    rime_body_get_velocity(w, ball, v);
    printf("ball y=%.3f vy=%.3f\n", p[1], v[1]);

    rime_world_destroy(w);
    return 0;
}
```

编译（Linux）：

```bash
gcc -O2 -Iinclude bounce.c -Lbuild/lib -lrime -lm -Wl,-rpath,'$ORIGIN/../lib' -o bounce
```

完整示例见 `examples/c/bounce.c`，性能测试见 `examples/c/bench.c`。

### 6.2 C++

`include/rime.hpp` 提供 header-only 的 `rime::World` RAII 封装（不可拷贝、可移动）：

```cpp
#include "rime.hpp"
#include <cstdio>

int main() {
    rime::World w({0.0f, -9.81f, 0.0f});
    uint32_t floor = w.add_box({50, 0.5f, 50}, 1000, {0, -0.5f, 0}, RIME_STATIC);
    w.set_friction(floor, 0.6f);
    uint32_t ball = w.add_sphere(0.25f, 1000, {0, 0.25f, 0});
    w.set_friction(ball, 0.6f);
    w.set_velocity(ball, {5, 0, 0});
    for (int i = 0; i < 360; ++i) w.step(1.0f / 120.0f);
    rime::Vec3 v = w.velocity(ball);
    printf("vx=%.3f mass=%.3f memory=%zu bytes\n", v.x, w.mass(ball), w.memory_usage());
}
```

`rime::World` 的方法与 C API 一一对应：`set_gravity / gravity / set_solver / set_sleep_enabled / set_warm_start_enabled / set_newtonian_gravity_enabled / set_electromagnetic_enabled / set_magnetic_field / set_fluid / set_air_density / step / add_sphere / add_box / remove_body / exists / body_count / memory_usage / set_position / position / set_rotation / rotation / set_velocity / velocity / set_angular_velocity / angular_velocity / set_friction / friction / set_static_friction / static_friction / set_rolling_friction / rolling_friction / set_ccd_enabled / ccd_enabled / set_restitution / restitution / set_linear_damping / set_angular_damping / set_gravity_scale / set_charge / charge / set_drag / drag_coefficient / drag_area / apply_impulse / apply_force / set_user_data / user_data / mass / is_sleeping / wake / add_distance_joint / remove_distance_joint / joint_count / joints / events / contacts`；0.7.0 新增 `set_wind / wind / set_air_viscosity / air_viscosity / set_magnus_enabled / magnus_enabled / set_magnus_coefficient / magnus_coefficient / set_atmosphere_enabled / atmosphere_enabled / set_fluid_viscosity / fluid_viscosity / set_fluid_flow / fluid_flow / set_added_mass_enabled / added_mass_enabled / set_frame_omega / frame_omega / set_frame_origin / frame_origin / set_fixed_substeps / fixed_substeps / set_material / material / set_restitution_threshold / restitution_threshold / set_restitution_decay / restitution_decay / set_stribeck_velocity / stribeck_velocity / set_magnus_factor / magnus_factor / add_spring_joint / remove_spring_joint / spring_count / springs`；0.8.0 新增 `set_motion_optimization_enabled / motion_optimization_enabled / set_max_speed / max_speed / set_gyroscopic_enabled / gyroscopic_enabled / set_bernoulli_enabled / bernoulli_enabled / set_flow_gradient / flow_gradient / set_gas_temperature / gas_temperature / set_thermal_enabled / thermal_enabled / set_ambient_temperature / ambient_temperature / set_radiation_enabled / radiation_enabled / set_temperature / temperature / set_heat_capacity / heat_capacity / set_heat_transfer / heat_transfer / set_emissivity / emissivity / kinetic_energy`。

### 6.3 Python

`bindings/python/rime.py` 是纯 `ctypes` 封装，无第三方依赖。库查找顺序：环境变量 `RIME_LIB` → 同目录 → `target/release/` → `build/lib/` → 系统搜索路径。

```python
import rime

print(rime.version())
w = rime.World()                       # 默认重力 (0, -9.81, 0)
floor = w.add_box(50, 0.5, 50, 1000, 0, -0.5, 0, kind=rime.RIME_STATIC)
ball = w.add_sphere(0.5, 1000, 0, 4, 0)
w.set_restitution(ball, 0.9)
w.set_user_data(ball, 42)

for _ in range(480):
    w.step(1 / 240)
    for ev in w.events():
        print("hit", ev)

print(w.position(ball), w.velocity(ball), w.angular_velocity(ball))
print(w.contacts(), w.event_count(), w.contact_count(), w.memory_usage())
```

`World` API（snake_case）：`set_gravity / gravity / set_solver / set_sleep_enabled / sleep_enabled / set_warm_start_enabled / warm_start_enabled / set_newtonian_gravity_enabled / newtonian_gravity_enabled / set_electromagnetic_enabled / electromagnetic_enabled / set_magnetic_field / magnetic_field / set_fluid / fluid_density / fluid_level / set_air_density / air_density / step / add_sphere(radius, density, x, y, z, kind=...) / add_box(hx, hy, hz, density, x, y, z, quaternion=(w,x,y,z), kind=...) / remove_body / exists / body_count / memory_usage / event_count / get_event(i) / events() / contact_count / get_contact(i) / contacts() / position / set_position / rotation / set_rotation / velocity / set_velocity / angular_velocity / set_angular_velocity / set_friction / friction / set_static_friction / static_friction / set_rolling_friction / rolling_friction / set_ccd_enabled / ccd_enabled / set_restitution / restitution / set_linear_damping / set_angular_damping / set_gravity_scale / set_charge / charge / set_drag / drag_coefficient / drag_area / apply_impulse(id, ix, iy, iz, px, py, pz) / apply_force(...) / set_user_data / user_data / mass / is_sleeping / wake / add_distance_joint(a, b, length, local_a=(0,0,0), local_b=(0,0,0), compliance=0, damping=0) / remove_distance_joint / joint_count / get_joint_info(i) / joints()`；0.7.0 新增 `set_wind / wind / set_air_viscosity / air_viscosity / set_magnus_enabled / magnus_enabled / set_magnus_coefficient / magnus_coefficient / set_atmosphere_enabled / atmosphere_enabled / set_fluid_viscosity / fluid_viscosity / set_fluid_flow / fluid_flow / set_added_mass_enabled / added_mass_enabled / set_frame_omega / frame_omega / set_frame_origin / frame_origin / set_fixed_substeps / fixed_substeps / set_material / material / set_restitution_threshold / restitution_threshold / set_restitution_decay / restitution_decay / set_stribeck_velocity / stribeck_velocity / set_magnus_factor / magnus_factor / add_spring_joint / remove_spring_joint / spring_count / get_spring_info(i) / springs()`，以及 `RIME_MATERIAL_*` 常量与 `RimeSpringInfo` 结构；0.8.0 新增 `set_motion_optimization_enabled / motion_optimization_enabled / set_max_speed / max_speed / set_gyroscopic_enabled / gyroscopic_enabled / set_bernoulli_enabled / bernoulli_enabled / set_flow_gradient / flow_gradient / set_gas_temperature / gas_temperature / set_thermal_enabled / thermal_enabled / set_ambient_temperature / ambient_temperature / set_radiation_enabled / radiation_enabled / set_temperature / temperature / set_heat_capacity / heat_capacity / set_heat_transfer / heat_transfer / set_emissivity / emissivity / kinetic_energy`。事件与接触以 `dict` 返回（`body_a, body_b, normal, point, penetration, normal_impulse, tangent_impulse`），关节信息以 `RimeJointInfo` 结构或 `dict` 返回（`body_a, body_b, length, distance`）。`World` 支持 `with` 上下文管理。

### 6.4 Java / JVM（JNI）

包名 `com.rime.physics`：

- `RimeWorld`：唯一公开入口，实现 `AutoCloseable`
- `RimeContact`：事件与接触的统一数据类（字段 `bodyA, bodyB, nx, ny, nz, px, py, pz, penetration, normalImpulse, tangentImpulse`；事件对象的 `penetration = 0`）
- `RimeJoint`：关节快照数据类（字段 `bodyA, bodyB, length, distance`）
- `RimeSpringInfo`（0.7.0）：弹簧关节快照数据类（字段 `bodyA, bodyB, length, distance, force`）
- `RimeNative`：`package-private` 的 JNI 声明

```java
import com.rime.physics.RimeWorld;
import com.rime.physics.RimeContact;

public class Demo {
    public static void main(String[] args) {
        try (RimeWorld w = new RimeWorld(0f, -9.81f, 0f)) {
            int floor = w.addBox(50f, 0.5f, 50f, 1000f, 0f, -0.5f, 0f, RimeWorld.STATIC);
            w.setFriction(floor, 0.6f);
            int ball = w.addSphere(0.25f, 1000f, 0f, 0.25f, 0f);
            w.setFriction(ball, 0.6f);
            w.setVelocity(ball, 5f, 0f, 0f);
            for (int i = 0; i < 360; i++) {
                w.step(1f / 120f);
                for (int e = 0; e < w.eventCount(); e++) {
                    RimeContact c = w.getEvent(e);
                    if (c != null) System.out.println(c);
                }
            }
            float[] v = w.getVelocity(ball);
            System.out.println("vx=" + v[0] + " mass=" + w.getMass(ball) + " mem=" + w.memoryUsage());
        }
    }
}
```

`RimeWorld` 方法：`version()`（静态）、`setGravity / getGravity / setSolver / setSleepEnabled / isSleepEnabled / setWarmStartEnabled / isWarmStartEnabled / setNewtonianGravityEnabled / isNewtonianGravityEnabled / setElectromagneticEnabled / isElectromagneticEnabled / setMagneticField / getMagneticField / setFluid / getFluidDensity / getFluidLevel / setAirDensity / getAirDensity / step / addSphere(r, density, x, y, z[, kind]) / addBox(hx, hy, hz, density, x, y, z[, qw, qx, qy, qz], kind) / removeBody / exists / bodyCount / memoryUsage / setPosition / getPosition / setRotation / getRotation / setVelocity / getVelocity / setAngularVelocity / getAngularVelocity / setFriction / getFriction / setStaticFriction / getStaticFriction / setRollingFriction / getRollingFriction / setCcdEnabled / getCcdEnabled / setRestitution / getRestitution / setLinearDamping / setAngularDamping / setGravityScale / setCharge / getCharge / setDrag / getDragCoefficient / getDragArea / applyImpulse / applyForce / setUserData / getUserData / getMass / isSleeping / wake / addDistanceJoint(a, b, length[, lax, lay, laz, lbx, lby, lbz, compliance, damping]) / removeDistanceJoint / jointCount / getJointInfo(i) / eventCount / getEvent(i) / contactCount / getContact(i) / close`；0.7.0 新增 `setWind / getWind / setAirViscosity / getAirViscosity / setMagnusEnabled / isMagnusEnabled / setMagnusCoefficient / getMagnusCoefficient / setAtmosphereEnabled / isAtmosphereEnabled / setFluidViscosity / getFluidViscosity / setFluidFlow / getFluidFlow / setAddedMassEnabled / isAddedMassEnabled / setFrameOmega / getFrameOmega / setFrameOrigin / getFrameOrigin / setFixedSubsteps / getFixedSubsteps / setMaterial / getMaterial / setRestitutionThreshold / getRestitutionThreshold / setRestitutionDecay / getRestitutionDecay / setStribeckVelocity / getStribeckVelocity / setMagnusFactor / getMagnusFactor / addSpringJoint / removeSpringJoint / springCount / getSpringInfo(i)`。静态工厂 `RimeWorld.wrap(long ptr)` 可包装外部拥有的 `World` 指针（`close()` 不销毁底层世界）；直接 `new RimeWorld()` 创建的世界由 Java 自身持有并在 `close()` 时释放。常量：`DYNAMIC = 0`、`STATIC = 1`、`KINEMATIC = 2`，以及 `MATERIAL_CUSTOM = 0`、`MATERIAL_STEEL = 1` … `MATERIAL_CORK = 12`；0.8.0 新增 `setMotionOptimizationEnabled / isMotionOptimizationEnabled / setMaxSpeed / getMaxSpeed / setGyroscopicEnabled / isGyroscopicEnabled / setBernoulliEnabled / isBernoulliEnabled / setFlowGradient / getFlowGradient / setGasTemperature / getGasTemperature / setThermalEnabled / isThermalEnabled / setAmbientTemperature / getAmbientTemperature / setRadiationEnabled / isRadiationEnabled / setTemperature / getTemperature / setHeatCapacity / getHeatCapacity / setHeatTransfer / getHeatTransfer / setEmissivity / getEmissivity / getKineticEnergy`。

运行桌面 JNI 示例：

```bash
make java
# 等价于：
# g++ -O2 -fPIC -shared -std=c++17 -I$JAVA_HOME/include -I$JAVA_HOME/include/linux -Iinclude \
#     bindings/java/native/rime_jni.cpp -Wl,--whole-archive target/release/librime.a \
#     -Wl,--no-whole-archive -lpthread -ldl -lm -o build/lib/librime_jni.so
# javac -d build/java-classes $(find bindings/java/src -name '*.java') bindings/java/test/RimeDemo.java
# java -Djava.library.path=build/lib -cp build/java-classes RimeDemo
```

Android：将 `bindings/java/src/com/rime/physics/*.java` 加入工程，将 `build/android/<abi>/librime_jni.so` 放入 `jniLibs/<abi>/`（或使用 `make android` 产物）。

### 6.5 Lua 5.4

`bindings/lua/rime_lua.c` 编译为 `rime.so`，`require("rime")` 加载。

```lua
local rime = require("rime")
local w = rime.new_world()
w:set_sleep_enabled(false)
local floor = w:add_box(50, 0.5, 50, 1000, 0, -0.5, 0, 1, 0, 0, 0, 1)  -- 最后一个参数为 kind
w:set_friction(floor, 0.6)
local ball = w:add_sphere(0.25, 1000, 0, 0.25, 0)
w:set_restitution(ball, 0.85)
for i = 1, 240 do
    w:step(1 / 240)
    for e = 0, w:event_count() - 1 do
        local ev = w:get_event(e)
        if ev then print(ev.a, ev.b, ev.normal_impulse) end
    end
end
local x, y, z = w:get_position(ball)
print(rime.version(), x, y, z, w:memory_usage())
```

编译：

```bash
make lua LUA_INC=/usr/include/lua5.4 LUA_BIN=lua
```

`world` 方法：`set_gravity / get_gravity / set_solver / set_sleep_enabled / get_sleep_enabled / set_warm_start_enabled / get_warm_start_enabled / set_newtonian_gravity_enabled / get_newtonian_gravity_enabled / set_electromagnetic_enabled / get_electromagnetic_enabled / set_magnetic_field / get_magnetic_field / set_fluid / get_fluid_density / get_fluid_level / set_air_density / get_air_density / step / add_sphere(r, density, x, y, z[, kind]) / add_box(hx, hy, hz, density, x, y, z[, qw, qx, qy, qz[, kind]]) / remove_body / exists / body_count / memory_usage / event_count / get_event(i) / contact_count / get_contact(i) / set_position / get_position / set_rotation / get_rotation / set_velocity / get_velocity / set_angular_velocity / get_angular_velocity / set_friction / get_friction / set_static_friction / get_static_friction / set_rolling_friction / get_rolling_friction / set_ccd_enabled / get_ccd_enabled / set_restitution / get_restitution / set_linear_damping / set_angular_damping / set_gravity_scale / set_charge / charge / set_drag / drag_coefficient / drag_area / apply_impulse / apply_force / set_user_data / get_user_data / get_mass / is_sleeping / wake / add_distance_joint(a, b, length[, lax, lay, laz, lbx, lby, lbz, compliance, damping]) / remove_distance_joint / joint_count / get_joint_info(i)`；0.7.0 新增 `set_wind / get_wind / set_air_viscosity / get_air_viscosity / set_magnus_enabled / get_magnus_enabled / set_magnus_coefficient / get_magnus_coefficient / set_atmosphere_enabled / get_atmosphere_enabled / set_fluid_viscosity / get_fluid_viscosity / set_fluid_flow / get_fluid_flow / set_added_mass_enabled / get_added_mass_enabled / set_frame_omega / get_frame_omega / set_frame_origin / get_frame_origin / set_fixed_substeps / get_fixed_substeps / set_material / get_material / set_restitution_threshold / get_restitution_threshold / set_restitution_decay / get_restitution_decay / set_stribeck_velocity / get_stribeck_velocity / set_magnus_factor / get_magnus_factor / add_spring_joint / remove_spring_joint / spring_count / get_spring_info(i)`。模块函数：`rime.version()`、`rime.new_world()`，以及 `DYNAMIC / STATIC / KINEMATIC`、`MATERIAL_CUSTOM` … `MATERIAL_CORK` 常量。事件 / 接触以表返回：`{a, b, nx, ny, nz, px, py, pz, penetration, normal_impulse, tangent_impulse}`；关节信息以表返回：`{a, b, length, distance}`；弹簧信息以表返回：`{a, b, length, distance, force}`；0.8.0 新增 `set_motion_optimization_enabled / get_motion_optimization_enabled / set_max_speed / get_max_speed / set_gyroscopic_enabled / get_gyroscopic_enabled / set_bernoulli_enabled / get_bernoulli_enabled / set_flow_gradient / get_flow_gradient / set_gas_temperature / get_gas_temperature / set_thermal_enabled / get_thermal_enabled / set_ambient_temperature / get_ambient_temperature / set_radiation_enabled / get_radiation_enabled / set_temperature / get_temperature / set_heat_capacity / get_heat_capacity / set_heat_transfer / get_heat_transfer / set_emissivity / get_emissivity / get_kinetic_energy`。

---

## 7. C ABI 参考（`include/rime.h`）

### 7.1 类型

```c
typedef enum RimeBodyKind {
    RIME_DYNAMIC = 0, RIME_STATIC = 1, RIME_KINEMATIC = 2
} RimeBodyKind;

typedef struct RimeContact {
    uint32_t body_a, body_b;
    float nx, ny, nz;          // 法线，由 body_a 指向 body_b
    float px, py, pz;          // 加权接触点（世界坐标）
    float penetration;         // 接触快照最大穿透深度，事件为 0
    float normal_impulse;      // 本步累计法向冲量 (N·s)
    float tangent_impulse;     // 本步切向冲量模长之和 (N·s)
} RimeContact;

typedef struct RimeJointInfo {
    uint32_t body_a, body_b;
    float length;              // 关节目标距离 (m)
    float distance;            // 当前锚点距离 (m)
} RimeJointInfo;

/* 0.7.0: 真实材料预设 */
typedef enum RimeMaterial {
    RIME_MATERIAL_CUSTOM = 0, RIME_MATERIAL_STEEL = 1, RIME_MATERIAL_ALUMINUM = 2,
    RIME_MATERIAL_RUBBER = 3, RIME_MATERIAL_WOOD = 4, RIME_MATERIAL_GLASS = 5,
    RIME_MATERIAL_ICE = 6, RIME_MATERIAL_CONCRETE = 7, RIME_MATERIAL_PLASTIC = 8,
    RIME_MATERIAL_LEATHER = 9, RIME_MATERIAL_TENNIS_BALL = 10,
    RIME_MATERIAL_BOWLING_BALL = 11, RIME_MATERIAL_CORK = 12
} RimeMaterial;

typedef struct RimeSpringInfo {
    uint32_t body_a, body_b;
    float length;              // 弹簧原长 (m)
    float distance;            // 当前锚点距离 (m)
    float force;               // 当前弹簧力 (N)
} RimeSpringInfo;
```

`RimeWorld` 为不透明句柄。刚体句柄 `uint32_t` 高 16 位为代数、低 16 位为槽位号 + 1；`0` 与已销毁句柄均无效，同一世界最多 65534 个刚体。

### 7.2 世界

| 函数 | 说明 |
| --- | --- |
| `rime_version()` | `"0.9.0"` 静态字符串（与 `RIME_VERSION_MAJOR/MINOR/PATCH` 一致） |
| `rime_world_create()` / `rime_world_destroy(w)` | 创建 / 销毁（默认重力 `(0, -9.81, 0)`，速度迭代 10、位置迭代 4、休眠开启） |
| `rime_world_set_gravity(w, x, y, z)` / `rime_world_get_gravity(w, out3)` | 重力加速度 (m/s²) |
| `rime_world_set_solver(w, vel_iters, pos_iters)` | 速度迭代钳制在 `[1, 64]`，位置迭代 `[0, 32]` |
| `rime_world_set_sleep_enabled(w, enabled)` | 0 关闭休眠并立即唤醒全部休眠中的动态刚体；1 恢复休眠 |
| `rime_world_get_sleep_enabled(w)` | 1 开启 / 0 关闭 |
| `rime_world_set_warm_start_enabled(w, enabled)` | 0 关闭热启动 / 1 开启（默认开启） |
| `rime_world_get_warm_start_enabled(w)` | 1 开启 / 0 关闭 |
| `rime_world_set_newtonian_gravity_enabled(w, enabled)` / `rime_world_get_newtonian_gravity_enabled(w)` | 开启 / 查询 N 体万有引力（默认关闭） |
| `rime_world_set_electromagnetic_enabled(w, enabled)` / `rime_world_get_electromagnetic_enabled(w)` | 开启 / 查询库仑力与洛伦兹力（默认关闭） |
| `rime_world_set_magnetic_field(w, x, y, z)` / `rime_world_get_magnetic_field(w, out3)` | 均匀磁场 B (T) |
| `rime_world_set_fluid(w, density, level)` / `rime_world_get_fluid_density(w)` / `rime_world_get_fluid_level(w)` | 流体密度 (kg/m³) 与液面高度 y (m)；密度 0 关闭浮力 |
| `rime_world_set_air_density(w, density)` / `rime_world_get_air_density(w)` | 空气密度 (kg/m³)，默认 1.225 |
| `rime_world_step(w, dt)` | 推进仿真；`dt ≤ 0` 或非有限值直接返回；`dt` 上限 0.5 s；内部按 `1/120 s` 切分子步 |
| `rime_world_add_sphere(w, r, density, px, py, pz, kind)` | 返回句柄，非法参数返回 0 |
| `rime_world_add_box(w, hx, hy, hz, density, px, py, pz, qw, qx, qy, qz, kind)` | 同上；四元数任意非零模长均可，内部归一化 |
| `rime_world_remove_body(w, id)` | 1 成功 / 0 失败 |
| `rime_world_body_count(w)` | 存活刚体数 |
| `rime_world_memory_usage(w)` | 世界自有的估算堆内存（字节） |
| `rime_world_event_count(w)` / `rime_world_get_event(w, i, out)` | 本次 `step` 内累积的新接触事件；`get` 返回 1/0 |
| `rime_world_contact_count(w)` / `rime_world_get_contact(w, i, out)` | 步末接触快照；`get` 返回 1/0 |
| `rime_world_add_distance_joint(w, a, b, lax, lay, laz, lbx, lby, lbz, length, compliance, damping)` | 创建距离关节，返回句柄（失败为 0） |
| `rime_world_remove_distance_joint(w, handle)` | 移除关节，1 成功 / 0 失败 |
| `rime_world_joint_count(w)` / `rime_world_get_joint_info(w, i, out)` | 存活关节数 / 关节快照（句柄编码同刚体） |
| `rime_world_set_wind(w, x, y, z)` / `rime_world_get_wind(w, out3)` | 世界风场 (m/s)，默认 0 |
| `rime_world_set_air_viscosity(w, viscosity)` / `rime_world_get_air_viscosity(w)` | 空气动力粘滞系数 η (Pa·s)，默认 0 |
| `rime_world_set_magnus_enabled(w, enabled)` / `rime_world_get_magnus_enabled(w)` | 马格努斯升力开关（默认关闭） |
| `rime_world_set_magnus_coefficient(w, coefficient)` / `rime_world_get_magnus_coefficient(w)` | 马格努斯系数 `C_M`（默认 0） |
| `rime_world_set_atmosphere_enabled(w, enabled)` / `rime_world_get_atmosphere_enabled(w)` | 指数大气密度开关（默认关闭） |
| `rime_world_set_fluid_viscosity(w, viscosity)` / `rime_world_get_fluid_viscosity(w)` | 流体动力粘滞系数 (Pa·s)，默认 0 |
| `rime_world_set_fluid_flow(w, x, y, z)` / `rime_world_get_fluid_flow(w, out3)` | 流体流速 (m/s)，默认 0 |
| `rime_world_set_added_mass_enabled(w, enabled)` / `rime_world_get_added_mass_enabled(w)` | 流体附加质量开关（默认关闭） |
| `rime_world_set_frame_omega(w, x, y, z)` / `rime_world_get_frame_omega(w, out3)` | 旋转参考系角速度 ω (rad/s)，默认 0 |
| `rime_world_set_frame_origin(w, x, y, z)` / `rime_world_get_frame_origin(w, out3)` | 旋转参考系原点 (m)，默认 (0,0,0) |
| `rime_world_set_fixed_substeps(w, substeps)` / `rime_world_get_fixed_substeps(w)` | 每步最少子步数（默认 0，按 `max_substep_dt` 自动切分） |

### 7.3 刚体

| 函数 | 说明 |
| --- | --- |
| `rime_body_exists(w, id)` | 1/0 |
| `rime_body_set_position / get_position` | 位置；写入同时清零伪速度并唤醒 |
| `rime_body_set_rotation / get_rotation` | 四元数 `(w, x, y, z)`；写入同时重算惯量与 AABB |
| `rime_body_set_velocity / get_velocity` | 线速度；写入唤醒刚体 |
| `rime_body_set_angular_velocity / get_angular_velocity` | 角速度；写入唤醒刚体 |
| `rime_body_set_friction / get_friction` | 动摩擦系数（≥ 0） |
| `rime_body_set_static_friction / get_static_friction` | 静摩擦系数（≥ 0，默认 0 退化为动摩擦） |
| `rime_body_set_rolling_friction / get_rolling_friction` | 滚动阻力系数 Crr（≥ 0，钳制到 1，默认 0） |
| `rime_body_set_ccd_enabled / get_ccd_enabled` | 连续碰撞检测开关（默认关闭，仅动态球体生效） |
| `rime_body_set_restitution / get_restitution` | 恢复系数（≥ 0） |
| `rime_body_set_linear_damping / angular_damping` | 阻尼系数 (1/s)，每子步隐式积分 `1/(1 + c·Δt)` |
| `rime_body_set_gravity_scale` | 重力缩放（1 为正常，0 为失重） |
| `rime_body_set_charge / get_charge` | 电荷量 q (C)，默认 0 |
| `rime_body_set_drag / get_drag_coefficient / get_drag_area` | 空气阻力系数 Cd 与迎风面积 A (m²)，默认 0 |
| `rime_body_apply_impulse(w, id, ix, iy, iz, px, py, pz)` | 世界坐标点上的瞬时冲量 (N·s)，同时改变线速度与角速度 |
| `rime_body_apply_force(w, id, fx, fy, fz, px, py, pz)` | 世界坐标点上的持续力 (N)，持续到下一次 `step` 结束 |
| `rime_body_set_user_data / get_user_data` | 64 位用户数据（常用作游戏层索引） |
| `rime_body_get_mass` | 质量 (kg)；静态 / 运动学为 0 |
| `rime_body_is_sleeping` / `rime_body_wake` | 休眠状态 / 强制唤醒 |
| `rime_body_set_material(w, id, preset)` / `rime_body_get_material(w, id)` | 套用 `RimeMaterial` 预设（返回 1/0）；读取当前预设编号 |
| `rime_body_set_restitution_threshold / get_restitution_threshold` | 塑性冲击速度阈值 (m/s)，低于该速度不反弹（默认 0） |
| `rime_body_set_restitution_decay / get_restitution_decay` | 高速冲击恢复衰减系数，默认 0 |
| `rime_body_set_stribeck_velocity / get_stribeck_velocity` | Stribeck 特征速度 (m/s)，默认 0（退化为库仑摩擦） |
| `rime_body_set_magnus_factor / get_magnus_factor` | 逐刚体马格努斯因子，默认 0；材料预设可自动设置 |

所有 `get_*` 在句柄无效时输出 0（四元数输出单位四元数），不会崩溃；所有 setter 对非有限输入直接忽略。

### 7.4 弹簧-阻尼关节（0.7.0）

| 函数 | 说明 |
| --- | --- |
| `rime_world_add_spring_joint(w, a, b, lax, lay, laz, lbx, lby, lbz, length, stiffness, damping, hardening, break_distance)` | 创建弹簧关节，返回句柄（失败为 0）；`stiffness` 为胡克刚度 k (N/m)，`damping` 为粘性阻尼 c (N·s/m)，`hardening` 为三次非线性硬化系数，`break_distance` ≤ 0 表示不断裂 |
| `rime_world_remove_spring_joint(w, handle)` | 移除弹簧关节，1 成功 / 0 失败 |
| `rime_world_spring_count(w)` | 存活弹簧关节数 |
| `rime_world_get_spring_info(w, index, out)` | 写入 `RimeSpringInfo`（两端句柄、原长、当前距离、当前弹簧力 N），返回 1/0 |

### 7.5 胶囊体、刚性关节、扩展查询与快照（0.9.0）

| 函数 | 说明 |
| --- | --- |
| `rime_abi_version()` | C ABI 版本（`0.9.x = 9`），`RIME_ABI_VERSION` 宏一致 |
| `rime_world_add_capsule(w, r, hh, density, p, q, kind)` | 胶囊刚体 |
| `rime_world_add_fixed_joint / add_ball_socket_joint / remove_rigid_joint / rigid_joint_count / rigid_joint_info` | 刚性关节（`RimeRigidJointInfo`） |
| `rime_world_raycast_all(w, origin, dir, max_t, out, cap)` | 多命中射线，按距离升序 |
| `rime_world_overlap_sphere / overlap_aabb(w, ..., out, cap)` | 重叠查询 |
| `rime_world_event_info_count / event_info(w, i, out)` | begin/end 事件流（`RimeEventInfo`，kind 0/1） |
| `rime_world_snapshot_size / snapshot(w, buf, cap) / restore(w, buf, len)` | 世界快照与恢复 |
| `rime_world_set_field_cutoff / get_field_cutoff` | 牛顿引力/库仑力距离截断 |
| `rime_world_last_step_dt_clamped / last_step_dt(w, out)` | dt 钳制诊断 |

### 7.6 动作优化、物理定律与热学（0.8.0）

| 函数 | 说明 |
| --- | --- |
| `rime_world_set/get_motion_optimization_enabled(w[, enabled])` | 开启 / 查询 CFL 自适应子步、解析粘性积分与动能感知休眠（默认关闭） |
| `rime_world_set/get_max_speed(w[, speed])` | 线速度上限 (m/s)，`≤ 0` 表示不限速（默认 0） |
| `rime_world_set/get_gyroscopic_enabled(w[, enabled])` | 欧拉刚体旋转方程与角动量守恒（默认关闭） |
| `rime_world_set/get_bernoulli_enabled(w[, enabled])` | 伯努利压差升力开关（默认关闭） |
| `rime_world_set/get_flow_gradient(w, x, y, z / out3)` | 速度平方梯度 `∇|v_rel|²`，仅在伯努利开启时施力（默认 0） |
| `rime_world_set/get_gas_temperature(w[, kelvin])` | 理想气体温度 (K)，`≤ 0` 表示关闭空气密度温度修正（默认 0） |
| `rime_world_set/get_thermal_enabled(w[, enabled])` | 牛顿冷却定律开关（默认关闭） |
| `rime_world_set/get_ambient_temperature(w[, kelvin])` | 环境温度 (K)，默认 293.15 |
| `rime_world_set/get_radiation_enabled(w[, enabled])` | 斯特藩-玻尔兹曼热辐射开关（默认关闭） |
| `rime_body_set/get_temperature(w, id[, kelvin])` | 刚体温度 (K)，默认 293.15，钳制 `[1, 6000]` |
| `rime_body_set/get_heat_capacity(w, id[, capacity])` | 比热容 (J·kg⁻¹·K⁻¹)，默认 0（不参与热演化） |
| `rime_body_set/get_heat_transfer(w, id[, coeff])` | 对流换热系数 h (W·m⁻²·K⁻¹)，默认 0 |
| `rime_body_set/get_emissivity(w, id[, eps])` | 发射率 ε，钳制 `[0, 1]`，默认 0 |
| `rime_body_kinetic_energy(w, id)` | 刚体动能 (J)：`½m|v|² + ½ωᵀI_wω` |

### 7.6 语义约定

- **运动学刚体**：`1/m = 0`，不受重力与冲量影响，但按自身线 / 角速度积分位置，可带动动态刚体并产生摩擦。适合玩家挡板、移动平台、电梯等。每帧 `set_velocity` 即可驱动。
- **静态刚体**：`1/m = 0`，位置不变，仍可被 `set_position` / `set_rotation` 手动移动（用于传送静态物体，需自行处理重叠）。
- **质量来源**：`density × volume`；需要精确质量时按 `density = m / volume` 换算。
- **能量**：`e = 1` 且无摩擦 / 无阻尼时法向碰撞近似守恒能量；位置修正使用分裂冲量，不会因穿透修正而“弹飞”。
- **确定性**：单线程、固定遍历顺序（SAP 按 `aabb_min.x` 排序后顺序扫描）、无时间随机源；相同输入序列在相同平台 / 同一二进制下结果逐位可复现。
- **线程安全**：`RimeWorld` 非线程安全，请由单个线程驱动（游戏渲染线程即可）。

---

## 8. 已知限制

如实说明当前定位（教学/玩具级单线程刚体内核）与路线图（roadmap）：

- **碰撞形状**：球、盒、胶囊三种。三角网格、高度场、凸包与复合形状尚未支持，任意关卡几何仍无法直接导入（roadmap：凸包 + 复合形状优先）。
- **关节**：距离、弹簧、固定、球窝四种。铰链、滑动、6DOF、马达尚未支持，布娃娃 / 载具悬挂需要后续约束类型（roadmap：铰链 + 马达）。
- **求解器**：单线程、无岛屿分解（互不接触的接触簇仍共享迭代）、无 SIMD 与 SoA 数据布局（`Vec<Body>` AoS，约 0.85 KB/刚体）；`contact cache` 为时间相干启发式匹配（无 feature id 持久流形）；接触点上限 4（面积缩减取最深 + 最远 + 两侧支持点）。堆叠稳定性实测 ≤ 10 层盒子。
- **场力**：万有引力 / 库仑力为 O(N²) 双重循环，提供 `field_cutoff` 距离截断缓解大世界开销；Barnes-Hut 多极展开未实现。
- **CCD**：扫掠源仅支持球体；盒 / 胶囊作为源体的扫掠未实现（目标端三种形状均支持）。递归深度上限 4。
- **确定性**：同平台、同二进制逐位确定（含快照恢复后逐位回放）；跨平台确定性模式未提供。
- **CCD 精度**：first-TOI 检测把目标体按当前子步静止处理（与 PhysX 简化策略一致），两个高速相对运动体的相对扫掠精度有限；盒-胶囊扫掠为 SDF 采样 + 二分近似（32 样本 + 18 次二分），极端掠射薄壁存在漏检可能。
- **尺度**：f32 与固定 slop（0.002 m）/ 恢复阈值（-1 m/s）/ 质量下限（1e-4 kg）面向米级尺度；毫米级或公里级场景需要重新标定。
- **规模**：刚体上限 65,534（16 位槽位 + 16 位 generation）。
- **上层产品线**：无角色控制器、载具、破坏、布料、软体与流体求解；物理定律力场（万有引力 / 库仑 / 伯努利等）默认关闭，与游戏玩法对接由上层（如 Rime Breakout 3D）自行调度。
- **生态**：提供 C / C++ / Python / Java(JNI) / Lua 五套绑定；Unity / Unreal / Godot 插件、iOS / WASM 构建产物与可视化调试器尚未提供。CI 覆盖 Ubuntu / macOS / Windows 的 Rust 矩阵与 Ubuntu 上的五语言 + ASan 冒烟。

## 9. 应用案例

**Rime Breakout 3D**：一个使用本引擎（Android JNI 绑定）的 3D 打砖块游戏 —— 球体在真实重力下沿桌面滚动，与静态砖块、运动学挡板及侧壁发生库仑摩擦与恢复碰撞，砖块有多层耐久（1–3 HP），关卡与球速逐级提升，支持 OpenGL ES 3.0 与 Vulkan 1.0 双渲染后端。游戏本体已完整开源至独立仓库：[WHTZwsh/rime-breakout-3d](https://github.com/WHTZwsh/rime-breakout-3d)。

---

## 9.1 更新记录

### 0.9.0

- **新增胶囊体**：`Shape::Capsule { radius, half_height }`（沿局部 Y 轴），精确体积/惯量解析、全对窄相（球/盒/胶囊互碰）、射线 / 点查询 / 浸没体积 / 迎风面积 / 表面积与 CCD 扫掠目标端全链路支持；11 项专项测试（几何、碰撞对、射线、点查询、堆叠、落地滚动、防隧穿）。
- **新增固定关节与球窝关节**：`add_fixed_joint`（三点锚点 + 连续四元数误差角修正，锁定相对位姿）与 `add_ball_socket_joint`（锚点对齐自由旋转），顺序冲量 + Baumgarte 稳定，位置/旋转校正限幅每子步 0.2 m / 0.15 rad；6 项关节测试（锚点保持、姿态锁定、抗扭扰动、三节链、参数校验与移除、胶囊+配重落地）。
- **场景查询扩展**：`raycast_all` 多命中（升序）、`overlap_sphere` 精确重叠（SDF ≤ r）、`overlap_aabb` 宽相重叠；传感器升级 begin/end 双事件流 `EventInfo`，接触保持判定消除位置校正过冲导致的单帧抖动 spam；5 项查询测试。
- **性能优化**：宽相改为时间相干增量 SAP（插入排序 + 逆序回退全排序），热启动按刚体对排序二分匹配（O(M²) → O(log M)），CCD 增加扫掠 AABB 预筛；基准 800 体 2.257 → 1.854 ms/step（-18%）、300 体 -13%、60 体 -7%（相同场景 `make bench` 复现）。
- **数值可靠性**：世界快照 `snapshot/restore`（含热启动缓存与 SAP 顺序，恢复后逐位继续模拟，4 项测试含黄金回放逐位一致）；`dt` 钳制显式暴露（`last_step_dt_clamped / last_step_dt`）；通用非有限速度守卫与刚体 setter 防御（NaN/Inf 注入被拦截且模拟保持稳定）；压力测试 40 体混合形状 20 秒长跑 + 120 体密堆场景（2 项）。
- **工程与生态**：release 移除 `panic = "abort"`，FFI 关键入口 `catch_unwind` 守卫（panic 不再终止宿主进程）；新增 `rime_abi_version()` 与 ABI 版本承诺（`0.9.x = 9`）；新增 GitHub Actions 多平台 CI（Ubuntu / macOS / Windows Rust 矩阵 + 原生五语言 + ASan 冒烟）；Python 绑定补 `RimeJointInfo.to_dict`；C 新增 `capsule_demo` 示例并入 `make test`。
- **修复文档与实现不一致**：`sweep_sphere_box` 采样段数注释统一为实际值 32；接触点缩减由「保留最深的 4 个」升级为面积缩减（最深点 + 最远点 + 两侧支持点），长接触面流形分布更均匀。

### 0.8.0

- 新增**移动实体动作优化器**（`src/optimizer.rs`）：依据牛顿第二定律、动量-冲量定理、CFL 稳定性条件与能量守恒，对运动刚体做自适应求解调整 —— CFL 自适应子步、`dv/dt = a − k v` 解析粘性积分、二次阻力隐式稳定因子、动能感知休眠、非有限速度归零与 `max_speed` 动量方向限速；全部默认关闭，旧场景结果逐位不变。
- 新增 **5 个物理定律**：
  1. **欧拉刚体旋转方程与角动量守恒**（`gyroscopic_enabled`）：按 `L(t+h) = L + τh` 积分角动量，RK4 推进姿态并由 `ω = I_w⁻¹ L` 反解角速度，非对称惯量体自由进动且 `|L|` 守恒。
  2. **伯努利原理**（`bernoulli_enabled` + `flow_gradient`）：`F = ½ρ_eff·V·∇|v_rel|²`，产生压差升力。
  3. **理想气体状态方程**（`gas_temperature`）：等压温度修正 `ρ(T) = ρ_ref·T_ref/T`，联动空气阻力、马格努斯升力与大气密度。
  4. **牛顿冷却定律**（`thermal_enabled`）：`Q̇_conv = hA(T − T_env)`，解析指数衰减。
  5. **斯特藩-玻尔兹曼热辐射定律**（`radiation_enabled`）：`P_rad = εσA(T⁴ − T_env⁴)`，与牛顿冷却共用热容 `m·c` 求解温度演化。
- 新增 `src/thermal.rs` 与 `Quat::integrate_midpoint()`；C ABI 升级至 `0.8.0`：新增 27 个函数（总导出 140 个符号）；**同步全部语言绑定**：Rust API、C（`rime.h`）、C++（`rime.hpp`）、Python（`rime.py`）、Java/JNI（`RimeNative` / `RimeWorld` / `rime_jni.cpp`）、Lua 5.4（`rime_lua.c`），并更新全部 5 套语言示例。
- 新增 10 项专项回归（`tests/optimization.rs`），测试总数 53 → 63；`make test`、`make lua`、`make android`（arm64-v8a / x86_64）全部通过；各语言输出中 `version=0.8.0`。

### 0.7.1

- 修复 Java/JNI 绑定：`RimeWorld.wrap(long)` 在 0.7.0 重构时遗漏，导致外部（如 Rust 游戏核心）持有的 `World` 指针无法安全包装；恢复 `wrap(long)` 并引入 `ownsHandle` 所有权标记，`close()` 仅销毁由 Java 自己创建的底层世界，避免双重释放。
- 同步 C ABI 版本宏与 Rust / Python / Lua / Java 示例版本输出至 `0.7.1`；物理核心与 0.7.0 完全一致，二进制行为不变。

### 0.7.0

- 新增**真实世界物理套件**，让仿真摆脱"理想刚体"的塑料感：
  - `src/material.rs`：12 种真实材料预设（钢 / 铝 / 橡胶 / 木 / 玻璃 / 冰 / 混凝土 / 塑料 / 皮革 / 网球 / 保龄球 / 软木），一键套用密度、惯量、摩擦、恢复、迎风面积、马格努斯因子等全套参数。
  - **塑性冲击与恢复衰减**：`restitution_threshold` 使低速撞击不反弹，`restitution_decay` 使高速撞击恢复系数衰减。
  - **Stribeck 摩擦曲线**：`stribeck_velocity` 控制低速粘滑与高速更滑的过渡。
  - **风场、空气粘滞与指数大气**：`wind`、`air_viscosity`、Stokes 线性阻力与自旋阻尼、`atmosphere_enabled` 高度衰减。
  - **马格努斯效应**：`magnus_enabled` / `magnus_coefficient` / `magnus_factor`，旋转体在气流中产生横向升力。
  - **流体真实化**：`fluid_flow`、`fluid_viscosity`、可选 `added_mass_enabled` 附加质量（默认关闭以兼容旧浮力定律）。
  - **旋转参考系**：`frame_omega` / `frame_origin` 提供科里奥利力与离心力。
  - `src/spring.rs`：**弹簧-阻尼关节**（胡克 + 三次硬化 + 粘性阻尼 + 断裂距离）与 `set_fixed_substeps` 固定子步。
- 全部新参数默认关闭 / 为 0，0.6.0 场景行为与测试结果完全兼容。
- C ABI 升级至 `0.7.0`：新增 `RimeMaterial`、`RimeSpringInfo` 与 36 个函数（总导出 113 个符号）；**同步全部语言绑定**：Rust API、C（`rime.h`）、C++（`rime.hpp`）、Python（`rime.py`）、Java/JNI（`RimeNative` / `RimeWorld` / `RimeSpringInfo` / `rime_jni.cpp`）、Lua 5.4（`rime_lua.c`），并更新全部 5 套语言示例。
- 新增 10 项真实世界物理回归（`tests/realism.rs`），测试总数 43 → 53；`make test` 覆盖 Rust / C / C++ / Python / Java，`make lua` 覆盖 Lua 5.4，全部通过。

### 0.6.0

- 新增**射线投射与点查询**：`World::raycast`（球体解析求交 + 盒体 slab，dir 任意长度、`t` 为真实距离，起点在体内返回 t=0 且法线朝外）与 `World::point_query`（有符号距离，外部为正、内部为负）；C ABI 新增 `RimeRayHit` / `RimePointHit` 与 `rime_world_raycast` / `rime_world_point_query`，同步 C++ / Python / Java / Lua。
- 新增**传感器刚体**：`Body::sensor`（默认关闭），传感器只产生接触事件、不产生碰撞响应与位置修正；`rime_body_set_sensor` / `rime_body_is_sensor`。
- 新增**碰撞过滤**：`Body::filter_group` / `filter_mask`（16 位双向掩码，默认 `1` / `0xFFFF` 全通过），宽相与 CCD TOI 同步过滤；`rime_body_set_filter` / `rime_body_get_filter_group` / `rime_body_get_filter_mask`。
- 新增 `rime_body_get_aabb`：`step()` 返回后 AABB 立即反映最新位置（修复此前滞后一个子步的缺陷）。
- 修复：`remove_body` 清除旧接触记录，槽位复用后新物体对能重新触发 begin-contact 事件；TOI 恰好等于整步时不再执行 h=0 空子步（避免距离关节柔度除零产生 NaN）；距离关节热启动现在跟随 `warm_start_enabled` 开关（此前始终生效，与接触热启动行为不一致）。
- 优化：`record_events` 由线性查重改为有序对 + 二分查找（大量接触时每子步 O(n²) → O(n log n)）；CCD 盒体粗扫样本 12 → 32，薄壁掠射更鲁棒。
- `Quat::from_axis_angle` 新增（轴角构造四元数）；新增 13 项查询与过滤特性测试（`tests/features.rs`），测试总数 30 → 43；`make test` 覆盖 Rust / C / C++ / Python / Java，`make lua` 覆盖 Lua 5.4，`make android` 产出 arm64-v8a / x86_64。

### 0.5.0

- 新增**经典物理定律套件**：牛顿万有引力（N 体平方反比）、库仑定律、洛伦兹力、牛顿二次空气阻力、阿基米德浮力；全部默认关闭，不影响旧场景。
- C ABI 新增 11 个世界函数（万有引力 / 电磁 / 磁场 / 流体 / 空气密度）与 5 个刚体函数（电荷 / 阻力系数 / 迎风面积），同步 C++、Python、Java、Lua 绑定与 README 物理模型说明。
- 新增 6 项物理定律测试（`tests/laws.rs`），测试总数 24 → 30；`make test` 覆盖 Rust / C / C++ / Python / Java，`make lua` 覆盖 Lua 5.4。

### 0.4.0

- C ABI 新增 `rime_world_set_warm_start_enabled` / `rime_world_get_warm_start_enabled`：热启动（Warm Starting）原仅 Rust 侧可通过 `World::warm_start_enabled` 关闭，现可在运行时从 C / C++ / Python / Java / Lua 开关；默认开启，关闭后堆叠稳定性下降但低频场景可降低求解开销。
- C ABI 新增 `rime_world_get_sleep_enabled`；`rime_world_set_sleep_enabled(w, 0)` 关闭休眠时立即唤醒全部处于休眠状态的动态刚体，修复关闭休眠后已休眠物体永久静止、不再积分重力与外力的缺陷。
- 同步 C++、Python、Java（`RimeNative` / `RimeWorld`）、Lua 全语言绑定与 README C ABI 参考。
- 新增 3 项回归测试（关闭休眠即时唤醒、热启动运行时开关控制 8 层堆叠稳定性、C ABI 开关往返与 `rime_version()` 与包版本一致），测试总数 21 → 24；`make test` 覆盖 Rust / C / C++ / Python / Java，`make lua` 覆盖 Lua 5.4。

### 0.3.0

- 新增**连续碰撞检测（CCD）**：`src/ccd.rs` 实现扫掠球对球体（解析解）与旋转盒体（局部 SDF + 膨胀 AABB slab + 定次粗扫与二分），`World` 按首次 TOI 递归切分子步；通过 `rime_body_set_ccd_enabled` 开启，默认关闭。200 m/s 小球不穿透 0.2 m 薄壁并正常反弹、发出接触事件。
- 新增**静 / 动摩擦分离与滚动阻力**：`Body` 新增 `static_friction`、`rolling_friction`；接触求解按静摩擦上限锁住低速滑移、超限时降级为动摩擦；滚动阻力按法向力前移 `c = Crr·r` 施加角冲量并按当前角速度限幅。两者默认 0，旧场景行为不变。
- 新增**距离关节约束**：`src/joint.rs` 与 `World::add_distance_joint / remove_distance_joint / joint_count / joint_info`，支持局部锚点、刚性或柔度 + 阻尼、warm starting 与 Baumgarte 稳定；删除刚体自动失效相关关节。
- 版本升至 `0.3.0`，C ABI 新增 `RimeJointInfo` 与 10 个函数；同步 C++、Python、Java（新增 `RimeJoint`）、Lua 全语言绑定与示例。
- 新增 6 项算法测试（含组合场景逐位确定性），测试总数 15 → 21；`make test` 覆盖 Rust / C / C++ / Python / Java，`make lua` 覆盖 Lua 5.4。

### 0.2.0

- 新增**热启动（Warm Starting）**：参照 Erin Catto《Fast and Simple Physics using Sequential Impulses》(GDC 2006) 与 Box2D 的累积冲量方法，在子步间缓存接触法向 / 切向冲量并在下一子步预施加；对法线方向、接触质心与接触点做匹配，高速撞入时丢弃缓存。8 层盒堆叠稳定性显著提升（5 s 后顶点高度 7.48 m / 横向漂移 0.28 m；关闭时坍塌至 0.50 m / 漂移 6.85 m）。可通过 `World::warm_start_enabled`（Rust）开关。
- 修复 `add_sphere` / `add_box` 接受 `density ≤ 0` 或非有限密度创建动态刚体的问题：此前负密度被静默当作 0 并夹到 `10⁻⁴ kg` 的“幽灵刚体”（`1/m = 10000`），现返回 0 拒绝创建；静态 / 运动学刚体不受影响。
- 新增 4 项回归测试（热启动堆叠对比、热启动关闭、密度校验），测试总数 11 → 15。

---

## 10. 许可证

MIT，详见 [LICENSE](LICENSE)。
