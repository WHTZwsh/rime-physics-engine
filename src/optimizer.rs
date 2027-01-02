//! 移动实体动作优化（Motion Optimizer）：依据牛顿第二定律、动量-冲量定理、
//! CFL 稳定性条件与能量守恒，对运动中刚体的积分与求解做自适应调整。
//!
//! 全部策略默认关闭，开启后仅改变数值求解精度与稳定性，不引入非物理的"假动画"。

use crate::body::{Body, BodyKind};
use crate::material;
use crate::math::{Mat3, Quat, Vec3};
use crate::shape::Shape;

/// CFL 位移上限：单次子步位移不超过等效半径的 35%，避免穿透与接触抖动。
const CFL_DISPLACEMENT: f32 = 0.35;
/// CFL 转动上限：单次子步转角不超过 0.25 rad，保证四元数积分与法向跟随精度。
const CFL_ANGLE: f32 = 0.25;

/// 按运动状态估算安全子步数；静止场景不增加任何额外开销。
pub fn safe_substeps(
    bodies: &[Body],
    dt: f32,
    max_substep_dt: f32,
    max_substeps: u32,
    fixed_substeps: u32,
    enabled: bool,
) -> u32 {
    let base = ((dt / max_substep_dt).ceil() as u32).clamp(1, max_substeps);
    let mut n = base.max(fixed_substeps).max(1);
    if !enabled {
        return n;
    }
    let mut demand = 1.0f32;
    for b in bodies {
        if !b.alive || b.kind != BodyKind::Dynamic || b.sleeping {
            continue;
        }
        let radius = characteristic_radius(b);
        if radius <= 1e-6 {
            continue;
        }
        let v = b.vel.len();
        let w = b.ang_vel.len();
        let linear = v * dt / (CFL_DISPLACEMENT * radius);
        let angular = w * dt / CFL_ANGLE;
        demand = demand.max(linear).max(angular);
    }
    if !demand.is_finite() {
        return n;
    }
    let cap = max_substeps.max(fixed_substeps).max(32).min(128);
    n = n.max((demand.ceil() as u32).clamp(1, cap));
    n
}

#[inline]
pub fn characteristic_radius(b: &Body) -> f32 {
    match b.shape {
        Shape::Sphere { radius } => radius.abs(),
        Shape::Box { half } => half.abs().len(),
        Shape::Capsule { radius, half_height } => (radius.abs() + half_height.abs()).max(radius.abs()),
        Shape::Cylinder { radius, half_height } => radius.abs().max(half_height.abs()),
        Shape::ConvexHull { half, .. } | Shape::TriangleMesh { half, .. } | Shape::Compound { half, .. } => half.abs().len(),
    }
}

/// 线性 + 常加速度的解析积分：`dv/dt = a - k v` 的精确解
/// `v(t+h) = a/k + (v - a/k)·e^{-k h}`，对任意 dt 都不会越过终端速度。
#[inline]
pub fn integrate_viscous(vel: Vec3, acc: Vec3, h: f32, k: f32) -> Vec3 {
    if !k.is_finite() || k <= 1e-8 {
        return vel + acc * h;
    }
    let decay = (-k * h).exp();
    let term = acc * (1.0 - decay) / k;
    vel * decay + term
}

/// 二次阻力隐式稳定因子 `1 / (1 + h·k·|v|)`，防止大 dt 显式过冲与反向。
#[inline]
pub fn quadratic_damp(vel: Vec3, h: f32, k: f32) -> Vec3 {
    if !k.is_finite() || k <= 0.0 {
        return vel;
    }
    let speed = vel.len();
    if speed <= 1e-9 {
        return vel;
    }
    let factor = 1.0 / (1.0 + h * k * speed);
    vel * factor
}

/// 欧拉刚体旋转方程的陀螺项：`α_gyro = -I⁻¹(ω × (Iω))`（欧拉进动加速度）。
pub fn gyroscopic_accel(b: &Body) -> Vec3 {
    let inv = b.inv_inertia_local;
    if inv.x <= 0.0 || inv.y <= 0.0 || inv.z <= 0.0 {
        return Vec3::ZERO;
    }
    let diag = Vec3::new(1.0 / inv.x, 1.0 / inv.y, 1.0 / inv.z);
    // 球对称转动惯量下 ω × (Iω) ≡ 0，跳过矩阵构造。
    if (diag.x - diag.y).abs() < 1e-6 && (diag.y - diag.z).abs() < 1e-6 {
        return Vec3::ZERO;
    }
    let r = b.rot.to_mat3();
    let i_world = Mat3::from_rot_diag(&r, diag);
    let inv_i_world = Mat3::from_rot_diag(&r, inv);
    let l = i_world.mul_vec(b.ang_vel);
    inv_i_world.mul_vec(b.ang_vel.cross(l)) * -1.0
}

/// 按角动量定理精确积分：`L(t+h) = L(t) + τ·h`，`ω(t+h) = I_world⁻¹ L(t+h)`。
/// 直接积分角动量等价于欧拉旋转方程 `Iα + ω × (Iω) = τ`，且无外力矩时
/// 严格保持 `|L|` 守恒，非对称刚体自然产生真实进动，无显式陀螺数值漂移。
pub fn integrate_angular_momentum(b: &Body, h: f32) -> Vec3 {
    let inv = b.inv_inertia_local;
    if inv.x <= 0.0 || inv.y <= 0.0 || inv.z <= 0.0 {
        return b.ang_vel + b.inv_inertia_world.mul_vec(b.torque) * h;
    }
    let r = b.rot.to_mat3();
    let diag = Vec3::new(1.0 / inv.x, 1.0 / inv.y, 1.0 / inv.z);
    let i_world = Mat3::from_rot_diag(&r, diag);
    let inv_i_world = Mat3::from_rot_diag(&r, inv);
    let l = i_world.mul_vec(b.ang_vel) + b.torque * h;
    inv_i_world.mul_vec(l)
}

#[inline]
pub fn world_angular_momentum(b: &Body) -> Vec3 {
    let inv = b.inv_inertia_local;
    if inv.x <= 0.0 || inv.y <= 0.0 || inv.z <= 0.0 {
        return Vec3::ZERO;
    }
    let diag = Vec3::new(1.0 / inv.x, 1.0 / inv.y, 1.0 / inv.z);
    Mat3::from_rot_diag(&b.rot.to_mat3(), diag).mul_vec(b.ang_vel)
}

#[inline]
pub fn omega_from_angular_momentum(rot: &Quat, l: Vec3, inv_inertia_local: Vec3) -> Vec3 {
    let inv = inv_inertia_local;
    if inv.x <= 0.0 || inv.y <= 0.0 || inv.z <= 0.0 {
        return Vec3::ZERO;
    }
    Mat3::from_rot_diag(&rot.to_mat3(), inv).mul_vec(l)
}

#[inline]
fn quat_axpy(q: Quat, d: Quat, s: f32) -> Quat {
    Quat {
        w: q.w + d.w * s,
        x: q.x + d.x * s,
        y: q.y + d.y * s,
        z: q.z + d.z * s,
    }
    .normalize()
}

/// 固定角动量 L 下的四阶 Runge-Kutta 姿态积分：`dq/dt = ½ I_world(q)⁻¹L ⊗ q`。
/// 配合 `omega_from_angular_momentum` 使用可在自由进动中严格保持角动量方向与大小。
pub fn integrate_orientation_rk4(b: &Body, l: Vec3, h: f32) -> Quat {
    let inv = b.inv_inertia_local;
    let q0 = b.rot;
    let deriv = |q: Quat| {
        let w = omega_from_angular_momentum(&q, l, inv);
        Quat::new(0.0, w.x, w.y, w.z).mul(q)
    };
    let k1 = deriv(q0);
    let q2 = quat_axpy(q0, k1, 0.25 * h);
    let k2 = deriv(q2);
    let q3 = quat_axpy(q0, k2, 0.25 * h);
    let k3 = deriv(q3);
    let q4 = quat_axpy(q0, k3, 0.5 * h);
    let k4 = deriv(q4);
    Quat {
        w: q0.w + (k1.w + 2.0 * k2.w + 2.0 * k3.w + k4.w) * (h / 6.0),
        x: q0.x + (k1.x + 2.0 * k2.x + 2.0 * k3.x + k4.x) * (h / 6.0),
        y: q0.y + (k1.y + 2.0 * k2.y + 2.0 * k3.y + k4.y) * (h / 6.0),
        z: q0.z + (k1.z + 2.0 * k2.z + 2.0 * k3.z + k4.z) * (h / 6.0),
    }
    .normalize()
}

/// 刚体动能 `½ m |v|² + ½ ω·Iω`（焦耳），用于能量感知休眠与数值健康诊断。
pub fn kinetic_energy(b: &Body) -> f32 {
    if !b.alive || b.kind != BodyKind::Dynamic || b.inv_mass <= 0.0 {
        return 0.0;
    }
    let inv = b.inv_inertia_local;
    if inv.x <= 0.0 || inv.y <= 0.0 || inv.z <= 0.0 {
        return 0.5 * b.mass * b.vel.len_sq();
    }
    let diag = Vec3::new(1.0 / inv.x, 1.0 / inv.y, 1.0 / inv.z);
    let i_world = Mat3::from_rot_diag(&b.rot.to_mat3(), diag);
    let w = b.ang_vel;
    let rot_energy = w.dot(i_world.mul_vec(w)).max(0.0);
    0.5 * (b.mass * b.vel.len_sq() + rot_energy)
}

/// 移动状态数值守卫：非有限速度归零、超过上限时按动量方向等比缩放。
/// 返回是否发生过校正。
pub fn sanitize_motion(b: &mut Body, max_speed: f32) -> bool {
    if !b.alive || b.kind != BodyKind::Dynamic || b.sleeping {
        return false;
    }
    let mut fixed = false;
    if !crate::world::World::finite_vec(b.vel) {
        b.vel = Vec3::ZERO;
        fixed = true;
    }
    if !crate::world::World::finite_vec(b.ang_vel) {
        b.ang_vel = Vec3::ZERO;
        fixed = true;
    }
    if fixed {
        b.wake();
    }
    if max_speed > 0.0 && max_speed.is_finite() {
        let s = b.vel.len();
        if s > max_speed && s.is_finite() {
            b.vel = b.vel * (max_speed / s);
            fixed = true;
        }
        let w = b.ang_vel.len();
        let max_w = max_speed / characteristic_radius(b).max(0.05);
        if w > max_w && w.is_finite() && max_w.is_finite() {
            b.ang_vel = b.ang_vel * (max_w / w);
            fixed = true;
        }
    }
    fixed
}

/// 运动实体的统一阻力系数 `(k_linear, k_quadratic, k_angular)`，
/// 分别对应 Stokes 粘滞、Newton 二次阻力与自旋粘滞阻尼（已按有效质量归一化）。
pub fn drag_rates(
    b: &Body,
    inv_mass_eff: f32,
    rho_air: f32,
    mu_air: f32,
    fluid_density: f32,
    fluid_level: f32,
    mu_fluid: f32,
) -> (f32, f32, f32) {
    let frac = if fluid_density > 0.0 {
        (crate::world::submerged_volume(b, fluid_level) / b.shape.volume().max(1e-9)).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mu = mu_air + mu_fluid * frac;
    let r_eq = material::equivalent_radius(b.shape);
    let k_lin = b.linear_damping.max(0.0) + 6.0 * std::f32::consts::PI * mu * r_eq * inv_mass_eff;
    let k_quad = if b.drag_coefficient > 0.0 && b.drag_area > 0.0 {
        0.5 * (rho_air + fluid_density * frac) * b.drag_coefficient * b.drag_area * inv_mass_eff
    } else {
        0.0
    };
    let inv_i = b.inv_inertia_local;
    let inv_i_avg = if inv_i.x > 0.0 && inv_i.y > 0.0 && inv_i.z > 0.0 {
        (inv_i.x + inv_i.y + inv_i.z) / 3.0
    } else {
        0.0
    };
    let k_ang = b.angular_damping.max(0.0)
        + 8.0 * std::f32::consts::PI * mu * r_eq * r_eq * r_eq * inv_i_avg;
    (k_lin.max(0.0), k_quad.max(0.0), k_ang.max(0.0))
}
