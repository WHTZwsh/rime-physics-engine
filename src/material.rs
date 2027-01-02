//! 真实材料参数库：依据常见工程材料的密度、库仑/静摩擦、滚动阻力、
//! 恢复系数（含塑性阈值与高速衰减）、Stribeck 速度与空气动力系数预设刚体。

use crate::body::{Body, BodyKind};
use crate::math::Vec3;
use crate::shape::Shape;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MaterialPreset {
    Custom = 0,
    Steel = 1,
    Aluminum = 2,
    Rubber = 3,
    Wood = 4,
    Glass = 5,
    Ice = 6,
    Concrete = 7,
    Plastic = 8,
    Leather = 9,
    TennisBall = 10,
    BowlingBall = 11,
    Cork = 12,
}

impl MaterialPreset {
    pub fn from_u32(v: u32) -> MaterialPreset {
        match v {
            1 => MaterialPreset::Steel,
            2 => MaterialPreset::Aluminum,
            3 => MaterialPreset::Rubber,
            4 => MaterialPreset::Wood,
            5 => MaterialPreset::Glass,
            6 => MaterialPreset::Ice,
            7 => MaterialPreset::Concrete,
            8 => MaterialPreset::Plastic,
            9 => MaterialPreset::Leather,
            10 => MaterialPreset::TennisBall,
            11 => MaterialPreset::BowlingBall,
            12 => MaterialPreset::Cork,
            _ => MaterialPreset::Custom,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct MaterialProps {
    pub density: f32,
    pub friction: f32,
    pub static_friction: f32,
    pub rolling_friction: f32,
    pub restitution: f32,
    pub restitution_threshold: f32,
    pub restitution_decay: f32,
    pub stribeck_velocity: f32,
    pub drag_coefficient: f32,
    pub magnus_factor: f32,
}

pub const fn props(p: MaterialPreset) -> Option<MaterialProps> {
    match p {
        MaterialPreset::Steel => Some(MaterialProps { density: 7850.0, friction: 0.42, static_friction: 0.74, rolling_friction: 0.001, restitution: 0.55, restitution_threshold: 0.35, restitution_decay: 0.02, stribeck_velocity: 0.08, drag_coefficient: 0.47, magnus_factor: 0.0 }),
        MaterialPreset::Aluminum => Some(MaterialProps { density: 2700.0, friction: 0.35, static_friction: 0.61, rolling_friction: 0.002, restitution: 0.45, restitution_threshold: 0.30, restitution_decay: 0.03, stribeck_velocity: 0.08, drag_coefficient: 0.47, magnus_factor: 0.0 }),
        MaterialPreset::Rubber => Some(MaterialProps { density: 1150.0, friction: 0.75, static_friction: 1.10, rolling_friction: 0.015, restitution: 0.78, restitution_threshold: 0.12, restitution_decay: 0.01, stribeck_velocity: 0.20, drag_coefficient: 0.50, magnus_factor: 0.0 }),
        MaterialPreset::Wood => Some(MaterialProps { density: 650.0, friction: 0.35, static_friction: 0.50, rolling_friction: 0.008, restitution: 0.42, restitution_threshold: 0.45, restitution_decay: 0.04, stribeck_velocity: 0.12, drag_coefficient: 0.50, magnus_factor: 0.0 }),
        MaterialPreset::Glass => Some(MaterialProps { density: 2500.0, friction: 0.25, static_friction: 0.40, rolling_friction: 0.002, restitution: 0.62, restitution_threshold: 0.55, restitution_decay: 0.05, stribeck_velocity: 0.05, drag_coefficient: 0.47, magnus_factor: 0.0 }),
        MaterialPreset::Ice => Some(MaterialProps { density: 917.0, friction: 0.03, static_friction: 0.10, rolling_friction: 0.005, restitution: 0.35, restitution_threshold: 0.60, restitution_decay: 0.05, stribeck_velocity: 0.15, drag_coefficient: 0.45, magnus_factor: 0.0 }),
        MaterialPreset::Concrete => Some(MaterialProps { density: 2400.0, friction: 0.60, static_friction: 0.85, rolling_friction: 0.010, restitution: 0.25, restitution_threshold: 1.80, restitution_decay: 0.08, stribeck_velocity: 0.12, drag_coefficient: 0.50, magnus_factor: 0.0 }),
        MaterialPreset::Plastic => Some(MaterialProps { density: 950.0, friction: 0.28, static_friction: 0.40, rolling_friction: 0.008, restitution: 0.55, restitution_threshold: 0.35, restitution_decay: 0.03, stribeck_velocity: 0.10, drag_coefficient: 0.47, magnus_factor: 0.0 }),
        MaterialPreset::Leather => Some(MaterialProps { density: 860.0, friction: 0.45, static_friction: 0.65, rolling_friction: 0.018, restitution: 0.32, restitution_threshold: 0.80, restitution_decay: 0.06, stribeck_velocity: 0.25, drag_coefficient: 0.50, magnus_factor: 0.0 }),
        MaterialPreset::TennisBall => Some(MaterialProps { density: 362.0, friction: 0.65, static_friction: 0.85, rolling_friction: 0.025, restitution: 0.75, restitution_threshold: 0.15, restitution_decay: 0.01, stribeck_velocity: 0.20, drag_coefficient: 0.55, magnus_factor: 0.55 }),
        MaterialPreset::BowlingBall => Some(MaterialProps { density: 1290.0, friction: 0.18, static_friction: 0.32, rolling_friction: 0.003, restitution: 0.45, restitution_threshold: 0.25, restitution_decay: 0.02, stribeck_velocity: 0.08, drag_coefficient: 0.47, magnus_factor: 0.05 }),
        MaterialPreset::Cork => Some(MaterialProps { density: 240.0, friction: 0.45, static_friction: 0.65, rolling_friction: 0.020, restitution: 0.60, restitution_threshold: 0.20, restitution_decay: 0.02, stribeck_velocity: 0.18, drag_coefficient: 0.50, magnus_factor: 0.25 }),
        MaterialPreset::Custom => None,
    }
}

/// 投影迎风面积（m²）：球体最大截面，盒体取三轴主投影均值。
pub fn projected_area(shape: Shape) -> f32 {
    match shape {
        Shape::Sphere { radius } => {
            let r = radius.abs();
            std::f32::consts::PI * r * r
        }
        Shape::Box { half } => {
            let h = half.abs();
            (h.x * h.y + h.y * h.z + h.z * h.x) * (4.0 / 3.0)
        }
        // 胶囊：以圆柱段最大截面 + 两帽截面近似（沿轴向投影最大值）。
        Shape::Capsule { radius, half_height } => {
            let r = radius.abs();
            std::f32::consts::PI * r * r * (1.0 + 4.0 * half_height.abs().max(0.0) / (3.0 * r.max(1e-6)))
        }
        // 圆柱：轴向投影 πr² 与侧向投影 2r·h 的平均。
        Shape::Cylinder { radius, half_height } => {
            let r = radius.abs();
            let h = 2.0 * half_height.abs();
            0.5 * (std::f32::consts::PI * r * r + 2.0 * r * h)
        }
        Shape::ConvexHull { half, .. } | Shape::TriangleMesh { half, .. } | Shape::Compound { half, .. } => {
            let h = half.abs();
            (h.x * h.y + h.y * h.z + h.z * h.x) * (4.0 / 3.0)
        }
    }
}

/// 等效球半径（用于 Stokes 粘滞阻力与附加质量近似）。
pub fn equivalent_radius(shape: Shape) -> f32 {
    let v = shape.volume().max(1e-9);
    (3.0 * v / (4.0 * std::f32::consts::PI)).cbrt()
}

pub fn apply_to_body(b: &mut Body, preset: MaterialPreset) -> bool {
    let p = match props(preset) {
        Some(p) => p,
        None => return false,
    };
    b.material = preset;
    b.friction = p.friction;
    b.static_friction = p.static_friction;
    b.rolling_friction = p.rolling_friction;
    b.restitution = p.restitution;
    b.restitution_threshold = p.restitution_threshold;
    b.restitution_decay = p.restitution_decay;
    b.stribeck_velocity = p.stribeck_velocity;
    b.drag_coefficient = p.drag_coefficient;
    b.drag_area = projected_area(b.shape);
    b.magnus_factor = p.magnus_factor;
    if b.kind == BodyKind::Dynamic {
        let m = (p.density.max(0.0) * b.shape.volume()).max(1e-4);
        b.mass = m;
        b.inv_mass = 1.0 / m;
        let i = b.shape.inertia_diag(m);
        b.inv_inertia_local = Vec3::new(
            if i.x > 1e-12 { 1.0 / i.x } else { 0.0 },
            if i.y > 1e-12 { 1.0 / i.y } else { 0.0 },
            if i.z > 1e-12 { 1.0 / i.z } else { 0.0 },
        );
        b.update_inertia();
    }
    b.wake();
    true
}
