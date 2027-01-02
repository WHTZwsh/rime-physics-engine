//! 热力学定律：牛顿冷却定律（傅里叶热传导）与斯特藩-玻尔兹曼热辐射定律。
//! 刚体温度通过比热容与质量联立，可与理想气体状态方程联动影响空气密度。

use crate::body::{Body, BodyKind};
use crate::shape::Shape;

/// 斯特藩-玻尔兹曼常数 σ（W·m⁻²·K⁻⁴，CODATA 2018）。
pub const STEFAN_BOLTZMANN: f32 = 5.670374419e-8;
/// 标准海平面参考温度（K，ISA 标准大气）。
pub const REFERENCE_TEMPERATURE: f32 = 288.15;
/// 干空气比气体常数 R_s（J·kg⁻¹·K⁻¹）。
pub const AIR_GAS_CONSTANT: f32 = 287.05;
/// 标准海平面气压（Pa）。
pub const STANDARD_PRESSURE: f32 = 101325.0;

/// 刚体表面积（m²）：球体 4πr²，盒体 2(ab+bc+ca)。
pub fn surface_area(shape: Shape) -> f32 {
    match shape {
        Shape::Sphere { radius } => 4.0 * std::f32::consts::PI * radius.abs() * radius.abs(),
        Shape::Box { half } => {
            let h = half.abs();
            8.0 * (h.x * h.y + h.y * h.z + h.z * h.x)
        }
        // 胶囊：圆柱侧面 + 两半球帽表面积（精确公式）。
        Shape::Capsule { radius, half_height } => {
            let r = radius.abs();
            let h = half_height.abs();
            2.0 * std::f32::consts::PI * r * (2.0 * h) + 4.0 * std::f32::consts::PI * r * r
        }
        // 圆柱：两底 + 侧面（h 为全高）。
        Shape::Cylinder { radius, half_height } => {
            let r = radius.abs();
            2.0 * std::f32::consts::PI * r * r + 2.0 * std::f32::consts::PI * r * (2.0 * half_height.abs())
        }
        Shape::ConvexHull { half, .. } | Shape::TriangleMesh { half, .. } | Shape::Compound { half, .. } => {
            let h = half.abs();
            8.0 * (h.x * h.y + h.y * h.z + h.z * h.x)
        }
    }
}

/// 按理想气体状态方程 `p = ρ R_s T` 计算温度修正后的空气密度。
/// `gas_temperature <= 0` 表示关闭修正，返回基准密度 `rho_ref`。
pub fn ideal_gas_density(rho_ref: f32, gas_temperature: f32) -> f32 {
    if !(gas_temperature > 0.0) || !gas_temperature.is_finite() || !(rho_ref >= 0.0) {
        return rho_ref.max(0.0);
    }
    // 在固定参考气压下 ρ(T) = p₀/(R_s T)，以 ρ_ref 对应 T₀ 定标。
    let t = gas_temperature.max(1.0);
    rho_ref * (REFERENCE_TEMPERATURE / t)
}

/// 更新所有动态刚体温度：
/// - 牛顿冷却：`Q̇_conv = h A (T − T_env)`，解析解 `T = T_env + ΔT·e^{−hA·dt/(m c)}`
/// - 热辐射：`P_rad = ε σ A (T⁴ − T_env⁴)`，半隐式限幅避免大步长过冲
pub fn apply_thermal(
    bodies: &mut [Body],
    h: f32,
    ambient: f32,
    cooling: bool,
    radiation: bool,
) {
    let env = if ambient.is_finite() && ambient > 0.0 { ambient } else { 293.15 };
    for b in bodies.iter_mut() {
        if !b.alive || b.kind != BodyKind::Dynamic || b.sleeping {
            continue;
        }
        if b.heat_capacity <= 0.0 || b.mass <= 0.0 {
            continue;
        }
        if !cooling && !radiation {
            continue;
        }
        if !b.temperature.is_finite() || b.temperature <= 0.0 {
            b.temperature = env;
        }
        let area = surface_area(b.shape);
        let capacity = b.mass * b.heat_capacity;
        if !(capacity > 1e-9) || !(area > 0.0) {
            continue;
        }
        let mut t = b.temperature;
        if cooling && b.heat_transfer > 0.0 {
            let rate = b.heat_transfer * area / capacity;
            t = env + (t - env) * (-rate * h).exp();
        }
        if radiation && b.emissivity > 0.0 {
            let t4 = t * t * t * t;
            let e4 = env * env * env * env;
            let power = b.emissivity.clamp(0.0, 1.0) * STEFAN_BOLTZMANN * area * (t4 - e4);
            let dt_temp = -power * h / capacity;
            // 辐射解析解在大温差下可能过冲，限制单步不超过到环境温差的一半以上。
            let max_step = (t - env).abs().max(0.0) + 1e-6;
            let dt_temp = dt_temp.clamp(-max_step, max_step);
            t += dt_temp;
        }
        b.temperature = if t.is_finite() { t.clamp(1.0, 6000.0) } else { env };
    }
}

/// 由温度求材料的辐射功率（W），供外部诊断与测试使用。
pub fn radiated_power(b: &Body, ambient: f32) -> f32 {
    if b.emissivity <= 0.0 || !b.temperature.is_finite() {
        return 0.0;
    }
    let env = if ambient.is_finite() && ambient > 0.0 { ambient } else { 293.15 };
    let t = b.temperature;
    b.emissivity.clamp(0.0, 1.0)
        * STEFAN_BOLTZMANN
        * surface_area(b.shape)
        * (t * t * t * t - env * env * env * env)
}
