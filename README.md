# Rime Physics Engine

**Rime** 是一个从零实现的跨平台 3D 刚体物理引擎。核心用 Rust 编写、无任何第三方依赖，对外暴露稳定的 C ABI，并提供 C、C++、Python、Java（JNI，含 Android）与 Lua 绑定。全部计算使用国际单位制（米 / 千克 / 秒 / 牛顿），以真实刚体动力学与库仑接触力学为基础，单线程确定性运行。

- 版本：`0.2.0`
- 许可证：MIT
- 核心动态库体积：约 **392 KB**（Linux x86_64，`-O3 + LTO + strip`）；Android arm64-v8a 的 JNI 库约 **1.14 MB**
- Rust 核心 0 个第三方 crate，`cargo build --release` 约 1 秒；15 项物理回归测试全部通过

---

## 1. 特性

| 模块 | 实现 |
| --- | --- |
| 刚体 | 球体 `Sphere`、长方体 `Box`；动态 / 静态 / 运动学（Kinematic）三类刚体 |
| 动力学 | 半隐式（辛）欧拉积分、重力、外力 / 力矩、线 / 角阻尼、世界空间惯量张量 |
| 碰撞检测 | 球-球；球-盒（面区域与 Voronoi 区域最近点）；盒-盒（15 轴 SAT + 参考面/入射面 Sutherland–Hodgman 裁剪 + 棱-棱最近点） |
| 宽相 | 沿 X 轴的 Sweep-and-Prune（按 AABB 最小 x 排序后扫描，确定性顺序），O(n log n + k) |
| 约束求解 | 顺序冲量（Sequential Impulses）求解法向与双切向库仑摩擦；恢复系数偏置；分裂冲量（Split Impulse）位置修正；热启动（Warm Starting，按法线 + 接触质心匹配上一子步冲量） |
| 休眠 | 速度阈值 + 时间阈值自动休眠，动态 / 运动学刚体接触唤醒 |
| 事件 | 每个子步记录“新接触对”事件（法向 / 切向冲量、接触点、法线）；步末提供接触快照 |
| 材质 | 逐刚体 `friction`、`restitution`、`linear/angular damping`、`gravity_scale` |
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
│   ├── body.rs       刚体状态与变换
│   ├── collide.rs    窄相：球-球 / 球-盒 / 盒-盒 SAT + 裁剪
│   ├── world.rs      世界、宽相、求解器、休眠、事件
│   ├── ffi.rs        C ABI 导出
│   └── lib.rs
├── include/
│   ├── rime.h        C 头文件（唯一 ABI 契约）
│   └── rime.hpp      C++ RAII 封装（header-only）
├── bindings/
│   ├── python/rime.py, example_bounce.py
│   ├── java/src/com/rime/physics/{RimeNative,RimeWorld,RimeContact}.java
│   ├── java/native/rime_jni.cpp
│   ├── java/test/RimeDemo.java
│   └── lua/rime_lua.c, example_bounce.lua
├── examples/
│   ├── c/bounce.c, bench.c
│   └── cpp/demo.cpp
└── tests/physics.rs
```

---

## 3. 物理模型

所有公式均在 `src/` 中实现，代码不含注释，此处为唯一说明。

### 3.1 积分器

时间步被自动切分为不超过 `1/120 s` 的子步（`World::max_substeps = 8`，`max_substep_dt = 1/120`）。每个子步依次执行：外力积分 → 宽相 → 窄相 → 约束准备 → 热启动 → 速度求解 → 位置求解 → 事件记录 → 缓存写入 → 位置积分 → 休眠更新。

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
- 热启动：每子步结束缓存每个流形的法线方向、法线冲量与双切向冲量；下一子步按刚体对（body index）与法线方向（`n_prev·n > 0.9`）、接触点质心与尺度匹配旧流形，并逐个接触点按 `ra` 就近匹配，将上一子步冲量预施加到刚体作为求解初值；接近速度 `< −1 m/s` 时丢弃旧冲量（避免首次撞入被旧冲量放大）。可通过 `World::warm_start_enabled` 关闭。8 层盒堆叠在 5 s 后顶点高度 7.48（关闭热启动会坍塌至 0.50 并漂移 6.85）
- 休眠：线速度 `< 0.05 m/s` 且角速度 `< 0.1 rad/s` 持续 `0.5 s` 后休眠；被清醒的动态刚体或运动的运动学刚体接触时唤醒；`rime_body_set_velocity` / `apply_impulse` 等写入操作也会唤醒
- 步内无堆分配：所有接触流形、事件、接触快照使用复用的 `Vec` 缓冲

### 3.3 事件与接触快照

- `events`：某子步内产生 **正法向冲量且上一子步不存在** 的刚体对记为一次 `begin` 事件，包含该子步累计的法向冲量、切向冲量模长、法线与加权接触点。一次 `world_step` 内多个子步的事件会累积在 `events` 中。
- `contacts`：`world_step` 结束后最后子步的仍接触流形，包含最大穿透深度、累计冲量与加权接触点。
- 事件 / 快照中的 `body_a`、`body_b` 为稳定句柄；法线方向为 **由 A 指向 B**。

### 3.4 坐标与单位

右手坐标系，Y 轴向上，SI 单位。四元数按 `(w, x, y, z)` 顺序传递，内部自动归一化。角度单位为弧度。

---

## 4. 性能与内存（实测）

环境：x86_64 Linux 容器，单线程，`rustc 1.99.1`，`opt-level=3`、`lto=true`、`codegen-units=1`。场景：球 + 随机朝向盒子自由落体到地面，`dt = 1/60 s`，取 600 / 300 / 120 步平均。运行 `make bench` 可复现。

| 动态刚体数 | 接触数 | 平均耗时 / 步 | 实时倍率 | 内存占用 |
| --- | --- | --- | --- | --- |
| 60（40 球 + 20 盒） | 22 | 0.232 ms | ≈ 72× | 63 KB |
| 300（200 球 + 100 盒） | 281 | 1.149 ms | ≈ 15× | 332 KB |
| 800（600 球 + 200 盒） | 846 | 1.808 ms | ≈ 9× | 673 KB |

内存为 `rime_world_memory_usage()` 返回值：世界本身约 2.9 KB（含 2 个刚体时），随实体增长约 **0.8 KB / 刚体**（容量按倍增策略增长，`world` / `bodies` / `pairs` / `manifolds` / `events` 缓冲全算在内）。

回归测试（`cargo test --release`，15 项，约 0.2 s）：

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

`Makefile` 中会使用 `$ANDROID_NDK_HOME/toolchains/llvm/prebuilt/linux-x86_64/bin/*-clang(++)`（API 24），将 Rust 静态库与 `bindings/java/native/rime_jni.cpp` 静态链接为单个 JNI 动态库，并以 `-static-libstdc++` 静态链接 libc++。产物只依赖系统库 `libc.so / libm.so / libdl.so / liblog.so`，**不需要**额外打包 `libc++_shared.so`。也可直接使用 Rust 产出的 `librime.so`（约 373 KB）作为 Android 的 `lib/arm64-v8a/librime.so`，独立部署。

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

`rime::World` 的方法与 C API 一一对应：`set_gravity / gravity / set_solver / set_sleep_enabled / step / add_sphere / add_box / remove_body / exists / body_count / memory_usage / set_position / position / set_rotation / rotation / set_velocity / velocity / set_angular_velocity / angular_velocity / set_friction / friction / set_restitution / restitution / set_linear_damping / set_angular_damping / set_gravity_scale / apply_impulse / apply_force / set_user_data / user_data / mass / is_sleeping / wake / events / contacts`。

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

`World` API（snake_case）：`set_gravity / gravity / set_solver / set_sleep_enabled / step / add_sphere(radius, density, x, y, z, kind=...) / add_box(hx, hy, hz, density, x, y, z, quaternion=(w,x,y,z), kind=...) / remove_body / exists / body_count / memory_usage / event_count / get_event(i) / events() / contact_count / get_contact(i) / contacts() / position / set_position / rotation / set_rotation / velocity / set_velocity / angular_velocity / set_angular_velocity / set_friction / friction / set_restitution / restitution / set_linear_damping / set_angular_damping / set_gravity_scale / apply_impulse(id, ix, iy, iz, px, py, pz) / apply_force(...) / set_user_data / user_data / mass / is_sleeping / wake`。事件与接触以 `dict` 返回（`body_a, body_b, normal, point, penetration, normal_impulse, tangent_impulse`）。`World` 支持 `with` 上下文管理。

### 6.4 Java / JVM（JNI）

包名 `com.rime.physics`：

- `RimeWorld`：唯一公开入口，实现 `AutoCloseable`
- `RimeContact`：事件与接触的统一数据类（字段 `bodyA, bodyB, nx, ny, nz, px, py, pz, penetration, normalImpulse, tangentImpulse`；事件对象的 `penetration = 0`）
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

`RimeWorld` 方法：`version()`（静态）、`setGravity / getGravity / setSolver / setSleepEnabled / step / addSphere(r, density, x, y, z[, kind]) / addBox(hx, hy, hz, density, x, y, z[, qw, qx, qy, qz], kind) / removeBody / exists / bodyCount / memoryUsage / setPosition / getPosition / setRotation / getRotation / setVelocity / getVelocity / setAngularVelocity / getAngularVelocity / setFriction / getFriction / setRestitution / getRestitution / setLinearDamping / setAngularDamping / setGravityScale / applyImpulse / applyForce / setUserData / getUserData / getMass / isSleeping / wake / eventCount / getEvent(i) / contactCount / getContact(i) / close`。常量：`DYNAMIC = 0`、`STATIC = 1`、`KINEMATIC = 2`。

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

`world` 方法：`set_gravity / get_gravity / set_solver / set_sleep_enabled / step / add_sphere(r, density, x, y, z[, kind]) / add_box(hx, hy, hz, density, x, y, z[, qw, qx, qy, qz[, kind]]) / remove_body / exists / body_count / memory_usage / event_count / get_event(i) / contact_count / get_contact(i) / set_position / get_position / set_rotation / get_rotation / set_velocity / get_velocity / set_angular_velocity / get_angular_velocity / set_friction / get_friction / set_restitution / get_restitution / set_linear_damping / set_angular_damping / set_gravity_scale / apply_impulse / apply_force / set_user_data / get_user_data / get_mass / is_sleeping / wake`。模块函数：`rime.version()`、`rime.new_world()`。事件 / 接触以表返回：`{a, b, nx, ny, nz, px, py, pz, penetration, normal_impulse, tangent_impulse}`。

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
```

`RimeWorld` 为不透明句柄。刚体句柄 `uint32_t` 高 16 位为代数、低 16 位为槽位号 + 1；`0` 与已销毁句柄均无效，同一世界最多 65534 个刚体。

### 7.2 世界

| 函数 | 说明 |
| --- | --- |
| `rime_version()` | `"0.2.0"` 静态字符串 |
| `rime_world_create()` / `rime_world_destroy(w)` | 创建 / 销毁（默认重力 `(0, -9.81, 0)`，速度迭代 10、位置迭代 4、休眠开启） |
| `rime_world_set_gravity(w, x, y, z)` / `rime_world_get_gravity(w, out3)` | 重力加速度 (m/s²) |
| `rime_world_set_solver(w, vel_iters, pos_iters)` | 速度迭代钳制在 `[1, 64]`，位置迭代 `[0, 32]` |
| `rime_world_set_sleep_enabled(w, enabled)` | 0 关闭休眠 |
| `rime_world_step(w, dt)` | 推进仿真；`dt ≤ 0` 或非有限值直接返回；`dt` 上限 0.5 s；内部按 `1/120 s` 切分子步 |
| `rime_world_add_sphere(w, r, density, px, py, pz, kind)` | 返回句柄，非法参数返回 0 |
| `rime_world_add_box(w, hx, hy, hz, density, px, py, pz, qw, qx, qy, qz, kind)` | 同上；四元数任意非零模长均可，内部归一化 |
| `rime_world_remove_body(w, id)` | 1 成功 / 0 失败 |
| `rime_world_body_count(w)` | 存活刚体数 |
| `rime_world_memory_usage(w)` | 世界自有的估算堆内存（字节） |
| `rime_world_event_count(w)` / `rime_world_get_event(w, i, out)` | 本次 `step` 内累积的新接触事件；`get` 返回 1/0 |
| `rime_world_contact_count(w)` / `rime_world_get_contact(w, i, out)` | 步末接触快照；`get` 返回 1/0 |

### 7.3 刚体

| 函数 | 说明 |
| --- | --- |
| `rime_body_exists(w, id)` | 1/0 |
| `rime_body_set_position / get_position` | 位置；写入同时清零伪速度并唤醒 |
| `rime_body_set_rotation / get_rotation` | 四元数 `(w, x, y, z)`；写入同时重算惯量与 AABB |
| `rime_body_set_velocity / get_velocity` | 线速度；写入唤醒刚体 |
| `rime_body_set_angular_velocity / get_angular_velocity` | 角速度；写入唤醒刚体 |
| `rime_body_set_friction / get_friction` | 摩擦系数（≥ 0） |
| `rime_body_set_restitution / get_restitution` | 恢复系数（≥ 0） |
| `rime_body_set_linear_damping / angular_damping` | 阻尼系数 (1/s)，每子步隐式积分 `1/(1 + c·Δt)` |
| `rime_body_set_gravity_scale` | 重力缩放（1 为正常，0 为失重） |
| `rime_body_apply_impulse(w, id, ix, iy, iz, px, py, pz)` | 世界坐标点上的瞬时冲量 (N·s)，同时改变线速度与角速度 |
| `rime_body_apply_force(w, id, fx, fy, fz, px, py, pz)` | 世界坐标点上的持续力 (N)，持续到下一次 `step` 结束 |
| `rime_body_set_user_data / get_user_data` | 64 位用户数据（常用作游戏层索引） |
| `rime_body_get_mass` | 质量 (kg)；静态 / 运动学为 0 |
| `rime_body_is_sleeping` / `rime_body_wake` | 休眠状态 / 强制唤醒 |

所有 `get_*` 在句柄无效时输出 0（四元数输出单位四元数），不会崩溃；所有 setter 对非有限输入直接忽略。

### 7.4 语义约定

- **运动学刚体**：`1/m = 0`，不受重力与冲量影响，但按自身线 / 角速度积分位置，可带动动态刚体并产生摩擦。适合玩家挡板、移动平台、电梯等。每帧 `set_velocity` 即可驱动。
- **静态刚体**：`1/m = 0`，位置不变，仍可被 `set_position` / `set_rotation` 手动移动（用于传送静态物体，需自行处理重叠）。
- **质量来源**：`density × volume`；需要精确质量时按 `density = m / volume` 换算。
- **能量**：`e = 1` 且无摩擦 / 无阻尼时法向碰撞近似守恒能量；位置修正使用分裂冲量，不会因穿透修正而“弹飞”。
- **确定性**：单线程、固定遍历顺序（SAP 按 `aabb_min.x` 排序后顺序扫描）、无时间随机源；相同输入序列在相同平台 / 同一二进制下结果逐位可复现。
- **线程安全**：`RimeWorld` 非线程安全，请由单个线程驱动（游戏渲染线程即可）。

---

## 8. 已知限制

- 形状仅支持球与长方体（无凸包 / 网格 / 胶囊 / 圆柱 / 复合形状）。
- 无连续碰撞检测（CCD）：高速小物体在极大 `dt` 下可能穿透薄壁，建议 `dt ≤ 1/60` 并保证最小厚度大于单步位移。
- 无关节、弹簧、软体、流体、布料。
- 无滚动阻力（球在平面上会一直滚动 / 滑动到被摩擦耗尽）；无静态摩擦模型（静摩擦由速度求解器的库仑约束近似）。
- 接触求解采用逐接触顺序冲量；热启动按上一子步缓存（无持久接触流形与 feature id），高层堆叠在极端压力下仍可能有轻微抖动，对 `≤ 10` 层堆叠实测稳定。
- 盒-盒窄相未实现持久接触流形缓存（无 feature id 匹配），高频接触下略增加 CPU 开销。
- Android 绑定只提供 Java JNI；核心与 C ABI 不依赖 Android。

---

## 9. 应用案例

**Rime Breakout 3D**：一个使用本引擎（Android JNI 绑定）的 3D 打砖块游戏 —— 球体在真实重力下沿桌面滚动，与静态砖块、运动学挡板及侧壁发生库仑摩擦与恢复碰撞，砖块有多层耐久（1–3 HP），关卡与球速逐级提升，支持 OpenGL ES 2.0 与 Vulkan 1.0 双渲染后端。游戏本体已完整开源至独立仓库：[WHTZwsh/rime-breakout-3d](https://github.com/WHTZwsh/rime-breakout-3d)。

---

## 9.1 更新记录

### 0.2.0

- 新增**热启动（Warm Starting）**：参照 Erin Catto《Fast and Simple Physics using Sequential Impulses》(GDC 2006) 与 Box2D 的累积冲量方法，在子步间缓存接触法向 / 切向冲量并在下一子步预施加；对法线方向、接触质心与接触点做匹配，高速撞入时丢弃缓存。8 层盒堆叠稳定性显著提升（5 s 后顶点高度 7.48 m / 横向漂移 0.28 m；关闭时坍塌至 0.50 m / 漂移 6.85 m）。可通过 `World::warm_start_enabled`（Rust）开关。
- 修复 `add_sphere` / `add_box` 接受 `density ≤ 0` 或非有限密度创建动态刚体的问题：此前负密度被静默当作 0 并夹到 `10⁻⁴ kg` 的“幽灵刚体”（`1/m = 10000`），现返回 0 拒绝创建；静态 / 运动学刚体不受影响。
- 新增 4 项回归测试（热启动堆叠对比、热启动关闭、密度校验），测试总数 11 → 15。

---

## 10. 许可证

MIT，详见 [LICENSE](LICENSE)。
