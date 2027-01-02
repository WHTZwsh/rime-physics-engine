use crate::math::Vec3;

/// 碰撞形状。Capsule / Cylinder 沿刚体局部 Y 轴。
/// ConvexHull / TriangleMesh / Compound 是资产引用（数据存于 `World.assets`），
/// Shape 本身保持 Copy：附带局部 AABB 半界用于宽相与近似质量属性。
#[derive(Clone, Copy, Debug)]
pub enum Shape {
    Sphere { radius: f32 },
    Box { half: Vec3 },
    Capsule { radius: f32, half_height: f32 },
    /// 圆柱：半径 radius、半高 half_height（全解析支撑函数）
    Cylinder { radius: f32, half_height: f32 },
    /// 任意凸包（点集）：id 指向 World.assets.hulls（1 基）；half 为局部对称 AABB 半界
    ConvexHull { id: u32, half: Vec3 },
    /// 静态三角网格：id 指向 World.assets.meshes（1 基）；仅允许静态 / 运动学刚体
    TriangleMesh { id: u32, half: Vec3 },
    /// 复合形状：id 指向 World.assets.compounds（1 基）
    Compound { id: u32, half: Vec3 },
}

impl Shape {
    pub fn volume(&self) -> f32 {
        match *self {
            Shape::Sphere { radius } => {
                let r = radius.max(0.0);
                4.0 / 3.0 * core::f32::consts::PI * r * r * r
            }
            Shape::Box { half } => 8.0 * half.x.max(0.0) * half.y.max(0.0) * half.z.max(0.0),
            Shape::Capsule { radius, half_height } => {
                let r = radius.max(0.0);
                let h = half_height.max(0.0);
                core::f32::consts::PI * r * r * (2.0 * h) + 4.0 / 3.0 * core::f32::consts::PI * r * r * r
            }
            Shape::Cylinder { radius, half_height } => {
                let r = radius.max(0.0);
                let h = half_height.max(0.0);
                core::f32::consts::PI * r * r * (2.0 * h)
            }
            // 凸包 / 复合体：按局部 AABB 内切椭球近似（0.52 ≈ 球/AABB 典型填充）。
            Shape::ConvexHull { half, .. } | Shape::Compound { half, .. } => {
                8.0 * half.x.abs() * half.y.abs() * half.z.abs() * 0.52
            }
            // 网格是无质量的静态几何。
            Shape::TriangleMesh { .. } => 0.0,
        }
    }

    pub fn inertia_diag(&self, mass: f32) -> Vec3 {
        match *self {
            Shape::Sphere { radius } => {
                let r = radius.max(0.0);
                Vec3::splat(0.4 * mass * r * r)
            }
            Shape::Box { half } => box_inertia(half, mass),
            Shape::Capsule { radius, half_height } => {
                let r = radius.max(0.0);
                let h = half_height.max(0.0);
                let density = {
                    let v = self.volume();
                    if v > 1e-12 { mass / v } else { 0.0 }
                };
                let mc = core::f32::consts::PI * r * r * (2.0 * h) * density;
                let ms = 2.0 / 3.0 * core::f32::consts::PI * r * r * r * density;
                let d = 3.0 * r / 8.0;
                let cyl_y = 0.5 * mc * r * r;
                let cyl_x = mc * (3.0 * r * r + 4.0 * h * h) / 12.0;
                let half_y = 0.4 * ms * r * r;
                let half_x = 83.0 / 320.0 * ms * r * r;
                let iy = cyl_y + 2.0 * (half_y + ms * d * d);
                let ix = cyl_x + 2.0 * (half_x + ms * (h + d) * (h + d));
                Vec3::new(ix, iy, ix)
            }
            Shape::Cylinder { radius, half_height } => {
                // 实心圆柱：绕纵轴 ½mr²；横轴 m(3r² + h²)/12（h 为全高 2·half_height）
                let r = radius.max(0.0);
                let hh = half_height.max(0.0);
                let h = 2.0 * hh;
                let iy = 0.5 * mass * r * r;
                let ix = mass * (3.0 * r * r + h * h) / 12.0;
                Vec3::new(ix, iy, ix)
            }
            Shape::ConvexHull { half, .. } | Shape::Compound { half, .. } => box_inertia(half, mass),
            Shape::TriangleMesh { .. } => Vec3::ZERO,
        }
    }

    /// 胶囊几何参数（radius, half_height），非胶囊返回 None。
    pub fn capsule_params(&self) -> Option<(f32, f32)> {
        match *self {
            Shape::Capsule { radius, half_height } => Some((radius.max(0.0), half_height.max(0.0))),
            _ => None,
        }
    }

    /// 是否是资产引用形状（窄相需访问 World.assets）。
    pub fn is_asset_shape(&self) -> bool {
        matches!(self, Shape::ConvexHull { .. } | Shape::TriangleMesh { .. } | Shape::Compound { .. })
    }

    pub fn is_mesh(&self) -> bool {
        matches!(self, Shape::TriangleMesh { .. })
    }
}

#[inline]
fn box_inertia(half: Vec3, mass: f32) -> Vec3 {
    let hx = half.x.abs();
    let hy = half.y.abs();
    let hz = half.z.abs();
    let k = mass / 3.0;
    Vec3::new(k * (hy * hy + hz * hz), k * (hx * hx + hz * hz), k * (hx * hx + hy * hy))
}
