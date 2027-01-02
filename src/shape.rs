use crate::math::Vec3;

/// 碰撞形状。Capsule 沿刚体局部 Y 轴：两个半径 radius 的半球帽 +
/// 长度 2*half_height 的圆柱段，是角色与平滑滚动物体的常用形状。
#[derive(Clone, Copy, Debug)]
pub enum Shape {
    Sphere { radius: f32 },
    Box { half: Vec3 },
    Capsule { radius: f32, half_height: f32 },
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
                // 圆柱段 + 两个半球帽 = 圆柱 + 完整球
                core::f32::consts::PI * r * r * (2.0 * h) + 4.0 / 3.0 * core::f32::consts::PI * r * r * r
            }
        }
    }

    pub fn inertia_diag(&self, mass: f32) -> Vec3 {
        match *self {
            Shape::Sphere { radius } => {
                let r = radius.max(0.0);
                Vec3::splat(0.4 * mass * r * r)
            }
            Shape::Box { half } => {
                let hx = half.x.max(0.0);
                let hy = half.y.max(0.0);
                let hz = half.z.max(0.0);
                let k = mass / 3.0;
                Vec3::new(k * (hy * hy + hz * hz), k * (hx * hx + hz * hz), k * (hx * hx + hy * hy))
            }
            Shape::Capsule { radius, half_height } => {
                // 精确并联：圆柱段 + 两个半球帽，各绕自身质心求惯量后用移轴定理合成。
                // 半球体积 2/3 π r³，质心距帽心 3r/8；
                // 半球绕对称轴 I = 2/5 m r²，绕过质心的横轴 I = 83/320 m r²。
                let r = radius.max(0.0);
                let h = half_height.max(0.0);
                let density = {
                    let v = self.volume();
                    if v > 1e-12 { mass / v } else { 0.0 }
                };
                let mc = core::f32::consts::PI * r * r * (2.0 * h) * density; // 圆柱段质量
                let ms = 2.0 / 3.0 * core::f32::consts::PI * r * r * r * density; // 单个半球质量
                let d = 3.0 * r / 8.0; // 半球质心到帽心的距离
                // 圆柱段：绕纵轴 I = 1/2 m r²；绕过质心的横轴 I = m (3r² + 4h²)/12
                let cyl_y = 0.5 * mc * r * r;
                let cyl_x = mc * (3.0 * r * r + 4.0 * h * h) / 12.0;
                // 半球：绕对称轴 2/5 m r²；横轴 83/320 m r²
                let half_y = 0.4 * ms * r * r;
                let half_x = 83.0 / 320.0 * ms * r * r;
                // 每个半球帽心位于 ±(h)，其质心距总质心 (h + d)
                let iy = cyl_y + 2.0 * (half_y + ms * d * d);
                let ix = cyl_x + 2.0 * (half_x + ms * (h + d) * (h + d));
                Vec3::new(ix, iy, ix)
            }
        }
    }

    /// 胶囊几何参数（radius, half_height），非胶囊返回 None。
    pub fn capsule_params(&self) -> Option<(f32, f32)> {
        match *self {
            Shape::Capsule { radius, half_height } => Some((radius.max(0.0), half_height.max(0.0))),
            _ => None,
        }
    }
}
