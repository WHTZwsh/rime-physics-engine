use crate::math::Vec3;

#[derive(Clone, Copy, Debug)]
pub enum Shape {
    Sphere { radius: f32 },
    Box { half: Vec3 },
}

impl Shape {
    pub fn volume(&self) -> f32 {
        match *self {
            Shape::Sphere { radius } => {
                let r = radius.max(0.0);
                4.0 / 3.0 * core::f32::consts::PI * r * r * r
            }
            Shape::Box { half } => 8.0 * half.x.max(0.0) * half.y.max(0.0) * half.z.max(0.0),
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
        }
    }
}
