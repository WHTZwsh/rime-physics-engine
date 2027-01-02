use crate::body::Body;
use crate::math::{Quat, Vec3};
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


/// 刚性关节类型：Fixed 保持两体相对位姿（6 自由度），BallSocket 只对齐锚点（3 自由度）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RigidKind {
    Fixed = 0,
    BallSocket = 1,
}

impl RigidKind {
    pub fn from_u32(v: u32) -> RigidKind {
        if v == 1 { RigidKind::BallSocket } else { RigidKind::Fixed }
    }
}

/// 固定 / 球窝关节：锚点对齐 + （Fixed）相对旋转锁定。
/// 顺序冲量求解（线速度 + 角速度分离），Baumgarte 位置稳定，确定性。
#[derive(Clone, Copy, Debug)]
pub struct RigidJoint {
    pub handle: u32,
    pub gen: u32,
    pub body_a: u32,
    pub body_b: u32,
    pub kind: RigidKind,
    pub local_a: Vec3,
    pub local_b: Vec3,
    /// Fixed：创建时的相对旋转 qa⁻¹·qb，运行期把相对旋转拉回该值。
    pub ref_rel: Quat,
    /// BallSocket 3 值；Fixed 3 点 × 3 轴共 9 值。
    pub impulse_lin: [f32; 9],
    pub alive: bool,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct RigidJointInfo {
    pub body_a: u32,
    pub body_b: u32,
    /// 0 = Fixed，1 = BallSocket
    pub kind: u32,
    /// 当前锚点误差（米）
    pub position_error: f32,
    /// 当前相对旋转误差（弧度，Fixed 专用，BallSocket 为 0）
    pub rotation_error: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct RigidSolverData {
    pub joint_index: usize,
    pub ai: usize,
    pub bi: usize,
    /// BallSocket 1 组锚点；Fixed 3 组锚点（构成姿态锁定）。
    pub points: [RigidPointData; 3],
    pub point_count: usize,
    /// Fixed 的角误差向量（世界系），用于附加的角速度修正；BallSocket 不使用。
    pub ang_bias: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct RigidPointData {
    pub ra: Vec3,
    pub rb: Vec3,
    pub bias: [f32; 3],
    pub k: [f32; 3],
}

const RIGID_BETA: f32 = 0.45;
/// 每子步允许修正的最大位移（米）：位置 bias 速度上限 = 该值/h，
/// 防止初始锚点误差过大时单步瞬移引发振荡爆炸（Box2D maxLinearCorrection 同款策略）。
const RIGID_MAX_LIN_CORRECTION: f32 = 0.2;
/// 每子步允许修正的最大旋转（弧度）：角 bias 速度上限 = 该值/h。
const RIGID_MAX_ROT_CORRECTION: f32 = 0.15;

pub fn prepare_rigid_joint(
    bodies: &mut [Body],
    ai: usize,
    bi: usize,
    j: &mut RigidJoint,
    joint_index: usize,
    h: f32,
    warm_start: bool,
) -> Option<RigidSolverData> {
    let (a, b) = (&bodies[ai], &bodies[bi]);
    if a.inv_mass == 0.0 && b.inv_mass == 0.0 {
        return None;
    }
    let ra = a.rot.rotate(j.local_a);
    let rb = b.rot.rotate(j.local_b);
    let inv_h = 1.0 / h;

    let mut points = [RigidPointData {
        ra: Vec3::ZERO,
        rb: Vec3::ZERO,
        bias: [0.0f32; 3],
        k: [0.0f32; 3],
    }; 3];
    let mut point_count = 1usize;

    if j.kind == RigidKind::Fixed {
        // Fixed 用 3 组点对约束锁定姿态：b 侧锚点 = local_b + ref_rel⁻¹·off_k，
        // a 侧锚点 = local_a + off_k，创建时三点对齐（无初始应力）。
        let offs = [
            Vec3::new(0.22, 0.0, 0.0),
            Vec3::new(0.0, 0.22, 0.0),
            Vec3::new(0.0, 0.0, 0.22),
        ];
        let inv_ref = j.ref_rel.conjugate();
        point_count = 3;
        for (k, off) in offs.iter().enumerate() {
            let la = j.local_a + *off;
            let lb = j.local_b + inv_ref.rotate(*off);
            let ra_k = a.rot.rotate(la);
            let rb_k = b.rot.rotate(lb);
            let delta = (b.pos + rb_k) - (a.pos + ra_k);
            for ax in 0..3 {
                let n = Vec3::axis(ax);
                let rna = ra_k.cross(n);
                let rnb = rb_k.cross(n);
                let kk = a.inv_mass
                    + b.inv_mass
                    + rna.dot(a.inv_inertia_world.mul_vec(rna))
                    + rnb.dot(b.inv_inertia_world.mul_vec(rnb));
                points[k].k[ax] = if kk > 1e-9 { 1.0 / kk } else { 0.0 };
                let max_lin = RIGID_MAX_LIN_CORRECTION * inv_h;
                points[k].bias[ax] = (-(RIGID_BETA * inv_h) * delta.component(ax))
                    .clamp(-max_lin, max_lin);
            }
            points[k].ra = ra_k;
            points[k].rb = rb_k;
        }
        // 附加的连续四元数误差角速度修正（世界系），辅助三点约束快速归位。
        let rel = a.rot.conjugate().mul(b.rot);
        let err = j.ref_rel.conjugate().mul(rel);
        let sgn = if err.w >= 0.0 { 1.0f32 } else { -1.0f32 };
        let e = Vec3::new(err.x * sgn, err.y * sgn, err.z * sgn) * 2.0;
        let max_rot = RIGID_MAX_ROT_CORRECTION * inv_h;
        let ang_bias = Vec3::new(
            (-(RIGID_BETA * inv_h) * e.x).clamp(-max_rot, max_rot),
            (-(RIGID_BETA * inv_h) * e.y).clamp(-max_rot, max_rot),
            (-(RIGID_BETA * inv_h) * e.z).clamp(-max_rot, max_rot),
        );
        let data = RigidSolverData { joint_index, ai, bi, points, point_count, ang_bias };
        if warm_start {
            for k in 0..3 {
                apply_pair(bodies, ai, bi, Vec3::axis(0) * j.impulse_lin[k * 3]
                    + Vec3::axis(1) * j.impulse_lin[k * 3 + 1]
                    + Vec3::axis(2) * j.impulse_lin[k * 3 + 2],
                    points[k].ra, points[k].rb);
            }
        }
        return Some(data);
    }

    // BallSocket：单锚点对齐
    let delta = (b.pos + rb) - (a.pos + ra);
    for ax in 0..3 {
        let n = Vec3::axis(ax);
        let rna = ra.cross(n);
        let rnb = rb.cross(n);
        let kk = a.inv_mass
            + b.inv_mass
            + rna.dot(a.inv_inertia_world.mul_vec(rna))
            + rnb.dot(b.inv_inertia_world.mul_vec(rnb));
        points[0].k[ax] = if kk > 1e-9 { 1.0 / kk } else { 0.0 };
        let max_lin = RIGID_MAX_LIN_CORRECTION * inv_h;
        points[0].bias[ax] = (-(RIGID_BETA * inv_h) * delta.component(ax)).clamp(-max_lin, max_lin);
    }
    points[0].ra = ra;
    points[0].rb = rb;
    let data = RigidSolverData {
        joint_index,
        ai,
        bi,
        points,
        point_count,
        ang_bias: Vec3::ZERO,
    };
    if warm_start {
        apply_pair(
            bodies,
            ai,
            bi,
            Vec3::axis(0) * j.impulse_lin[0]
                + Vec3::axis(1) * j.impulse_lin[1]
                + Vec3::axis(2) * j.impulse_lin[2],
            ra,
            rb,
        );
    }
    Some(data)
}

#[inline]
fn apply_angular_impulse(bodies: &mut [Body], ai: usize, bi: usize, impulse: Vec3) {
    {
        let a = &mut bodies[ai];
        if a.inv_mass > 0.0 {
            a.ang_vel -= a.inv_inertia_world.mul_vec(impulse);
        }
    }
    {
        let b = &mut bodies[bi];
        if b.inv_mass > 0.0 {
            b.ang_vel += b.inv_inertia_world.mul_vec(impulse);
        }
    }
}

pub fn solve_rigid_joint(bodies: &mut [Body], d: &RigidSolverData, j: &mut RigidJoint) {
    for pi in 0..d.point_count {
        let p = &d.points[pi];
        for ax in 0..3 {
            let n = Vec3::axis(ax);
            let vn = joint_rel_vel(bodies, d.ai, d.bi, p.ra, p.rb).dot(n);
            let dj = (p.bias[ax] - vn) * p.k[ax];
            j.impulse_lin[pi * 3 + ax] += dj;
            apply_pair(bodies, d.ai, d.bi, n * dj, p.ra, p.rb);
        }
    }
    if d.point_count == 3 && d.ang_bias.len_sq() > 1e-12 {
        // 角速度误差修正：直接把相对角速度拉向目标（与位置锚点协同收敛）。
        let wrel = bodies[d.bi].ang_vel - bodies[d.ai].ang_vel;
        let target = d.ang_bias;
        let k = {
            let a = &bodies[d.ai];
            let b = &bodies[d.bi];
            (a.inv_inertia_world.m[0][0] + b.inv_inertia_world.m[0][0]
                + a.inv_inertia_world.m[1][1] + b.inv_inertia_world.m[1][1]
                + a.inv_inertia_world.m[2][2] + b.inv_inertia_world.m[2][2])
                * (1.0 / 3.0)
        };
        if k > 1e-9 {
            let delta = (target - wrel) * (1.0 / (3.0 * k));
            apply_angular_impulse(bodies, d.ai, d.bi, delta);
        }
    }
}
