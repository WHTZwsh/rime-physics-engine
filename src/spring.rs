//! 真实弹簧-阻尼关节：胡克定律 + 非线性硬化 + 粘性阻尼 + 断裂距离。
//! 以力（而非位置投影）施加，支持拉伸/压缩、能量耗散与材料断裂。

use crate::body::Body;
use crate::math::Vec3;

#[derive(Clone, Copy, Debug)]
pub struct SpringJoint {
    pub handle: u32,
    pub gen: u32,
    pub body_a: u32,
    pub body_b: u32,
    pub local_a: Vec3,
    pub local_b: Vec3,
    pub length: f32,
    pub stiffness: f32,
    pub damping: f32,
    pub hardening: f32,
    pub break_distance: f32,
    pub force: f32,
    pub alive: bool,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct SpringInfo {
    pub body_a: u32,
    pub body_b: u32,
    pub length: f32,
    pub distance: f32,
    pub force: f32,
}

#[inline]
fn body_index(bodies: &[Body], handle: u32) -> Option<usize> {
    bodies.iter().position(|b| b.handle == handle)
}

/// 在每个子步的速度积分前调用，把弹簧力累加到两刚体的 force / torque。
pub fn apply_springs(bodies: &mut [Body], springs: &mut [SpringJoint], free: &mut Vec<u32>) {
    for (idx, j) in springs.iter_mut().enumerate() {
        if !j.alive {
            continue;
        }
        j.force = 0.0;
        let (ai, bi) = match (body_index(bodies, j.body_a), body_index(bodies, j.body_b)) {
            (Some(a), Some(b)) => (a, b),
            _ => continue,
        };
        let (a, b) = (&bodies[ai], &bodies[bi]);
        let pa = a.pos + a.rot.rotate(j.local_a);
        let pb = b.pos + b.rot.rotate(j.local_b);
        let delta = pb - pa;
        let dist = delta.len();
        if dist <= 1e-6 {
            continue;
        }
        if j.break_distance > 0.0 && dist > j.break_distance {
            j.alive = false;
            j.gen = j.gen.wrapping_add(1);
            free.push(idx as u32);
            bodies[ai].wake();
            bodies[bi].wake();
            continue;
        }
        let n = delta * (1.0 / dist);
        let ra = pa - a.pos;
        let rb = pb - b.pos;
        let va = a.vel + a.ang_vel.cross(ra);
        let vb = b.vel + b.ang_vel.cross(rb);
        let vn = (vb - va).dot(n);
        let ext = dist - j.length;
        let mut f = j.stiffness * ext + j.hardening * ext * ext * ext + j.damping * vn;
        if !f.is_finite() {
            continue;
        }
        f = f.clamp(-1e7, 1e7);
        j.force = f;
        if f.abs() < 1e-7 {
            continue;
        }
        let force = n * f;
        // n 由 a 指向 b：拉伸时把两端互相拉近，压缩时互相推开。
        bodies[ai].apply_force_at(force, pa);
        bodies[bi].apply_force_at(force * -1.0, pb);
    }
}
