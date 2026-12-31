use crate::body::Body;
use crate::math::Vec3;
use crate::world::apply_pair;

/// 距离关节：把两个刚体上的局部锚点约束在固定距离（刚性或带柔度）。
/// 使用顺序冲量 + Baumgarte 位置稳定，单线程确定性。
#[derive(Clone, Copy, Debug)]
pub struct DistanceJoint {
    pub handle: u32,
    pub gen: u32,
    pub body_a: u32,
    pub body_b: u32,
    pub local_a: Vec3,
    pub local_b: Vec3,
    pub length: f32,
    pub compliance: f32,
    pub damping: f32,
    pub impulse: f32,
    pub alive: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct JointSolverData {
    pub ai: usize,
    pub bi: usize,
    pub ra: Vec3,
    pub rb: Vec3,
    pub n: Vec3,
    pub mass: f32,
    pub soft: f32,
    pub bias: f32,
    pub joint_index: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct JointInfo {
    pub body_a: u32,
    pub body_b: u32,
    pub length: f32,
    pub distance: f32,
}

#[inline]
fn joint_rel_vel(bodies: &[Body], ai: usize, bi: usize, ra: Vec3, rb: Vec3) -> Vec3 {
    let a = &bodies[ai];
    let b = &bodies[bi];
    (b.vel + b.ang_vel.cross(rb)) - (a.vel + a.ang_vel.cross(ra))
}

pub fn prepare_joint(
    bodies: &mut [Body],
    ai: usize,
    bi: usize,
    j: &mut DistanceJoint,
    joint_index: usize,
    h: f32,
    warm_start: bool,
) -> Option<JointSolverData> {
    let (a, b) = (&bodies[ai], &bodies[bi]);
    if a.inv_mass == 0.0 && b.inv_mass == 0.0 {
        return None;
    }
    let ra = a.rot.rotate(j.local_a);
    let rb = b.rot.rotate(j.local_b);
    let pa = a.pos + ra;
    let pb = b.pos + rb;
    let delta = pb - pa;
    let dist = delta.len();
    if dist <= 1e-6 {
        return None;
    }
    let n = delta * (1.0 / dist);
    let rna = ra.cross(n);
    let rnb = rb.cross(n);
    let k = a.inv_mass + b.inv_mass
        + rna.dot(a.inv_inertia_world.mul_vec(rna))
        + rnb.dot(b.inv_inertia_world.mul_vec(rnb));
    let soft = j.compliance.max(0.0) / (h * h);
    let mass = if k + soft > 1e-9 { 1.0 / (k + soft) } else { 0.0 };
    let vn = joint_rel_vel(bodies, ai, bi, ra, rb).dot(n);
    const BETA: f32 = 0.2;
    let bias = (-(BETA / h) * (dist - j.length) - j.damping.clamp(0.0, 1.0) * vn)
        .clamp(-2.0 / h, 2.0 / h);
    let data = JointSolverData { ai, bi, ra, rb, n, mass, soft, bias, joint_index };
    if warm_start && j.impulse != 0.0 {
        apply_pair(bodies, ai, bi, n * j.impulse, ra, rb);
    }
    Some(data)
}

#[inline]
pub fn solve_joint(bodies: &mut [Body], data: &JointSolverData, impulse: &mut f32) {
    let vn = joint_rel_vel(bodies, data.ai, data.bi, data.ra, data.rb).dot(data.n);
    // 柔度以累计冲量松弛速度约束（C = dist - length 与力成正比），刚性时 soft=0 退化为 Baumgarte。
    let dj = (data.bias - vn - data.soft * *impulse) * data.mass;
    *impulse += dj;
    apply_pair(bodies, data.ai, data.bi, data.n * dj, data.ra, data.rb);
}
