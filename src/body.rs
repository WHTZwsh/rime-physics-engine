use crate::material::MaterialPreset;
use crate::math::{Mat3, Quat, Vec3};
use crate::shape::Shape;

/// 旋转后的 AABB 半界（局部对称盒 half 经旋转投影）。
#[inline]
fn rot_extent(rot: Quat, h: Vec3) -> Vec3 {
    let r = rot.to_mat3().abs();
    Vec3::new(
        r.m[0][0] * h.x + r.m[0][1] * h.y + r.m[0][2] * h.z,
        r.m[1][0] * h.x + r.m[1][1] * h.y + r.m[1][2] * h.z,
        r.m[2][0] * h.x + r.m[2][1] * h.y + r.m[2][2] * h.z,
    )
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyKind {
    Dynamic = 0,
    Static = 1,
    Kinematic = 2,
}

impl BodyKind {
    pub fn from_u32(v: u32) -> BodyKind {
        match v {
            1 => BodyKind::Static,
            2 => BodyKind::Kinematic,
            _ => BodyKind::Dynamic,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Body {
    pub handle: u32,
    pub gen: u32,
    pub alive: bool,
    pub kind: BodyKind,
    pub shape: Shape,
    pub pos: Vec3,
    pub rot: Quat,
    pub vel: Vec3,
    pub ang_vel: Vec3,
    pub force: Vec3,
    pub torque: Vec3,
    pub pseudo_vel: Vec3,
    pub pseudo_ang_vel: Vec3,
    pub mass: f32,
    pub inv_mass: f32,
    pub inv_inertia_local: Vec3,
    pub inv_inertia_world: Mat3,
    pub friction: f32,
    pub static_friction: f32,
    pub rolling_friction: f32,
    pub ccd_enabled: bool,
    pub sensor: bool,
    pub filter_group: u32,
    pub filter_mask: u32,
    pub restitution: f32,
    pub linear_damping: f32,
    pub angular_damping: f32,
    pub gravity_scale: f32,
    pub charge: f32,
    pub drag_coefficient: f32,
    pub drag_area: f32,
    pub restitution_threshold: f32,
    pub restitution_decay: f32,
    pub stribeck_velocity: f32,
    pub magnus_factor: f32,
    pub material: MaterialPreset,
    pub temperature: f32,
    pub heat_capacity: f32,
    pub heat_transfer: f32,
    pub emissivity: f32,
    pub aabb_min: Vec3,
    pub aabb_max: Vec3,
    pub sleeping: bool,
    pub sleep_time: f32,
    pub user_data: u64,
}

impl Body {
    pub fn new(shape: Shape, density: f32, pos: Vec3, rot: Quat, kind: BodyKind, handle: u32, gen: u32) -> Body {
        let rot = rot.normalize();
        let (mass, inv_mass) = match kind {
            BodyKind::Dynamic => {
                let m = (density.max(0.0) * shape.volume()).max(1e-4);
                (m, 1.0 / m)
            }
            _ => (0.0, 0.0),
        };
        let inv_inertia_local = match kind {
            BodyKind::Dynamic => {
                let i = shape.inertia_diag(mass);
                Vec3::new(
                    if i.x > 1e-12 { 1.0 / i.x } else { 0.0 },
                    if i.y > 1e-12 { 1.0 / i.y } else { 0.0 },
                    if i.z > 1e-12 { 1.0 / i.z } else { 0.0 },
                )
            }
            _ => Vec3::ZERO,
        };
        let mut b = Body {
            handle,
            gen,
            alive: true,
            kind,
            shape,
            pos,
            rot,
            vel: Vec3::ZERO,
            ang_vel: Vec3::ZERO,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
            pseudo_vel: Vec3::ZERO,
            pseudo_ang_vel: Vec3::ZERO,
            mass,
            inv_mass,
            inv_inertia_local,
            inv_inertia_world: Mat3::ZERO,
            friction: 0.5,
            static_friction: 0.0,
            rolling_friction: 0.0,
            ccd_enabled: false,
            sensor: false,
            filter_group: 1,
            filter_mask: 0xFFFF,
            restitution: 0.2,
            linear_damping: 0.01,
            angular_damping: 0.02,
            gravity_scale: 1.0,
            charge: 0.0,
            drag_coefficient: 0.0,
            drag_area: 0.0,
            restitution_threshold: 0.0,
            restitution_decay: 0.0,
            stribeck_velocity: 0.0,
            magnus_factor: 0.0,
            material: MaterialPreset::Custom,
            temperature: 293.15,
            heat_capacity: 0.0,
            heat_transfer: 0.0,
            emissivity: 0.0,
            aabb_min: pos,
            aabb_max: pos,
            sleeping: false,
            sleep_time: 0.0,
            user_data: 0,
        };
        b.update_inertia();
        b.update_aabb();
        b
    }

    #[inline]
    pub fn update_inertia(&mut self) {
        if self.kind == BodyKind::Dynamic && self.inv_mass > 0.0 {
            let r = self.rot.to_mat3();
            self.inv_inertia_world = Mat3::from_rot_diag(&r, self.inv_inertia_local);
        } else {
            self.inv_inertia_world = Mat3::ZERO;
        }
    }

    #[inline]
    pub fn update_aabb(&mut self) {
        let ext = match self.shape {
            Shape::Sphere { radius } => Vec3::splat(radius.abs()),
            Shape::Box { half } => rot_extent(self.rot, half.abs()),
            Shape::Capsule { radius, half_height } => {
                // 胶囊沿局部 Y 轴：任意方向 i 上的投影上界为 half_height*|axisY_i| + radius。
                let col_y = self.rot.to_mat3().col(1);
                let rr = radius.abs();
                let h = half_height.abs();
                Vec3::new(col_y.x.abs() * h + rr, col_y.y.abs() * h + rr, col_y.z.abs() * h + rr)
            }
            Shape::Cylinder { radius, half_height } => {
                rot_extent(self.rot, Vec3::new(radius.abs(), half_height.abs(), radius.abs()))
            }
            Shape::ConvexHull { half, .. } | Shape::TriangleMesh { half, .. } | Shape::Compound { half, .. } => {
                rot_extent(self.rot, half.abs() + Vec3::splat(1e-4))
            }
        };
        self.aabb_min = self.pos - ext;
        self.aabb_max = self.pos + ext;
    }

    #[inline]
    pub(crate) fn finite3(v: Vec3) -> bool {
        v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
    }

    #[inline]
    pub fn wake(&mut self) {
        self.sleeping = false;
        self.sleep_time = 0.0;
    }

    #[inline]
    pub fn apply_impulse_at(&mut self, impulse: Vec3, point: Vec3) {
        if !Self::finite3(impulse) || !Self::finite3(point) {
            return;
        }
        if self.inv_mass > 0.0 {
            self.vel += impulse * self.inv_mass;
            let r = point - self.pos;
            self.ang_vel += self.inv_inertia_world.mul_vec(r.cross(impulse));
        }
        self.wake();
    }

    #[inline]
    pub fn apply_force_at(&mut self, force: Vec3, point: Vec3) {
        if !Self::finite3(force) || !Self::finite3(point) {
            return;
        }
        if self.inv_mass > 0.0 {
            self.force += force;
            let r = point - self.pos;
            self.torque += r.cross(force);
        }
        self.wake();
    }

    #[inline]
    pub fn set_position(&mut self, pos: Vec3) {
        if !Self::finite3(pos) {
            return;
        }
        self.pos = pos;
        self.pseudo_vel = Vec3::ZERO;
        self.pseudo_ang_vel = Vec3::ZERO;
        self.update_aabb();
        self.wake();
    }

    #[inline]
    pub fn set_rotation(&mut self, rot: Quat) {
        if !rot.w.is_finite() || !rot.x.is_finite() || !rot.y.is_finite() || !rot.z.is_finite() {
            return;
        }
        self.rot = rot.normalize();
        self.update_inertia();
        self.update_aabb();
        self.wake();
    }

    #[inline]
    pub fn set_velocity(&mut self, vel: Vec3) {
        if !Self::finite3(vel) {
            return;
        }
        self.vel = vel;
        self.wake();
    }

    #[inline]
    pub fn set_angular_velocity(&mut self, w: Vec3) {
        if !Self::finite3(w) {
            return;
        }
        self.ang_vel = w;
        self.wake();
    }
}
